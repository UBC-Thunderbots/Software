#include "software/embedded/motor_controller/stspin_motor_controller.h"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <linux/sockios.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <sstream>
#include <thread>

#include "proto/message_translation/tbots_protobuf.h"
#include "software/embedded/gpio/gpio_char_dev.h"
#include "software/embedded/motor_controller/stspin_types.h"
#include "software/logger/logger.h"

StSpinMotorController::StSpinMotorController(
    const robot_constants::RobotConstants& robot_constants)
    : robot_constants_(robot_constants),
      reset_gpio_(std::make_unique<GpioCharDev>(RESET_GPIO_PIN, GpioDirection::OUTPUT,
                                                GpioState::HIGH))
{
    openCanSocket();
}

void StSpinMotorController::setup()
{
    reset();

    for (const MotorIndex motor : reflective_enum::values<MotorIndex>())
    {
        motor_status_[motor]         = MotorStatus();
        motor_status_[motor].enabled = true;
    }

    for (const MotorIndex motor : driveMotors())
    {
        sendAndReceiveMessage(motor,
                              SetPidSpeedKpKiMessage{.kp = SPEED_PID_PROPORTIONAL_GAIN,
                                                     .ki = SPEED_PID_INTEGRAL_GAIN});
        sendAndReceiveMessage(motor,
                              SetPidTorqueKpKiMessage{.kp = TORQUE_PID_PROPORTIONAL_GAIN,
                                                      .ki = TORQUE_PID_INTEGRAL_GAIN});
    }

    waitUntilAlignedAndRunning();

    for (const MotorIndex motor : driveMotors())
    {
        sendAndReceiveMessage(
            motor, SetResponseTypeMessage{StSpinResponseType::SPEED_AND_FAULTS});
    }
}

void StSpinMotorController::reset()
{
    reset_gpio_->setValue(GpioState::LOW);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    reset_gpio_->setValue(GpioState::HIGH);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

const MotorFaultIndicator& StSpinMotorController::checkFaults(const MotorIndex motor)
{
    return motor_status_.at(motor).faults;
}

void StSpinMotorController::updateFaults(const MotorIndex motor,
                                         const uint16_t fault_flags)
{
    MotorStatus& motor_status = motor_status_.at(motor);

    if (motor_status.fault_flags == fault_flags)
    {
        // No change in faults
        return;
    }

    motor_status.fault_flags          = fault_flags;
    MotorFaultIndicator& motor_faults = motor_status.faults;
    motor_faults.drive_enabled        = true;
    motor_faults.faults.clear();

    if (fault_flags == 0)
    {
        // No faults
        return;
    }

    // TODO #3748 Use a helper, stop regenerating the stream object.
    std::ostringstream oss;
    oss << "======= Faults For Motor " << motor << "=======\n";

    if (fault_flags & static_cast<uint16_t>(StSpinFaultCode::DURATION))
    {
        oss << "DURATION: FOC rate too high\n";
        motor_faults.faults.insert(TbotsProto::MotorFault::DURATION);
        motor_faults.drive_enabled = false;
    }

    if (fault_flags & static_cast<uint16_t>(StSpinFaultCode::OVER_VOLT))
    {
        oss << "OVER_VOLT: Over voltage\n";
        motor_faults.faults.insert(TbotsProto::MotorFault::OVER_VOLT);
        motor_faults.drive_enabled = false;
    }

    if (fault_flags & static_cast<uint16_t>(StSpinFaultCode::UNDER_VOLT))
    {
        oss << "UNDER_VOLT: Under voltage\n";
        motor_faults.faults.insert(TbotsProto::MotorFault::UNDER_VOLT);
        motor_faults.drive_enabled = false;
    }

    if (fault_flags & static_cast<uint16_t>(StSpinFaultCode::OVER_TEMP))
    {
        oss << "OVER_TEMP: Over temperature\n";
        motor_faults.faults.insert(TbotsProto::MotorFault::OVER_TEMP);
        motor_faults.drive_enabled = false;
    }

    if (fault_flags & static_cast<uint16_t>(StSpinFaultCode::START_UP))
    {
        oss << "START_UP: Start up failed\n";
        motor_faults.faults.insert(TbotsProto::MotorFault::START_UP);
        motor_faults.drive_enabled = false;
    }

    if (fault_flags & static_cast<uint16_t>(StSpinFaultCode::SPEED_FDBK))
    {
        oss << "SPEED_FDBK: Speed feedback fault\n";
        motor_faults.faults.insert(TbotsProto::MotorFault::SPEED_FDBK);
        motor_faults.drive_enabled = false;
    }

    if (fault_flags & static_cast<uint16_t>(StSpinFaultCode::OVER_CURR))
    {
        oss << "OVER_CURR: Over current\n";
        motor_faults.faults.insert(TbotsProto::MotorFault::OVER_CURR);
        motor_faults.drive_enabled = false;
    }

    if (fault_flags & static_cast<uint16_t>(StSpinFaultCode::SW_ERROR))
    {
        oss << "SW_ERROR: Software error\n";
        motor_faults.faults.insert(TbotsProto::MotorFault::SW_ERROR);
        motor_faults.drive_enabled = false;
    }

    if (fault_flags & static_cast<uint16_t>(StSpinFaultCode::SAMPLE_FAULT))
    {
        oss << "SAMPLE_FAULT: Sample fault for testing purposes\n";
        motor_faults.faults.insert(TbotsProto::MotorFault::SAMPLE_FAULT);
    }

    if (fault_flags & static_cast<uint16_t>(StSpinFaultCode::OVERCURR_SW))
    {
        oss << "OVERCURR_SW: Software over current\n";
        motor_faults.faults.insert(TbotsProto::MotorFault::OVERCURR_SW);
        motor_faults.drive_enabled = false;
    }

    if (fault_flags & static_cast<uint16_t>(StSpinFaultCode::DP_FAULT))
    {
        oss << "DP_FAULT: Driver protection fault\n";
        motor_faults.faults.insert(TbotsProto::MotorFault::DP_FAULT);
        motor_faults.drive_enabled = false;
    }

    LOG(WARNING) << oss.str();
}

int StSpinMotorController::readThenWriteVelocity(const MotorIndex motor,
                                                 const int target_velocity)
{
    if (motor == MotorIndex::DRIBBLER)
    {
        return 0;
    }

    const auto outgoing_message = SetTargetSpeedMessage{
        .motor_enabled          = motor_status_.at(motor).enabled,
        .motor_target_speed_rpm = static_cast<int16_t>(target_velocity),
    };

    sendAndReceiveMessage(motor, outgoing_message);

    return motor_status_.at(motor).speed;
}

void StSpinMotorController::immediatelyDisable()
{
    for (const MotorIndex motor : reflective_enum::values<MotorIndex>())
    {
        motor_status_[motor].enabled = false;
        readThenWriteVelocity(motor, 0);
    }
}

void StSpinMotorController::openCanSocket()
{
    can_socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    CHECK(can_socket_fd_ >= 0) << "can't open CAN socket: " << strerror(errno);

    ifreq ifr = {};
    std::strcpy(ifr.ifr_name, CAN_INTERFACE);
    CHECK(ioctl(can_socket_fd_, SIOCGIFINDEX, &ifr) == 0)
        << "Can't find CAN interface " << CAN_INTERFACE << ": " << strerror(errno);

    sockaddr_can addr = {
        .can_family  = AF_CAN,
        .can_ifindex = ifr.ifr_ifindex,
    };

    CHECK(bind(can_socket_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0)
        << "Can't bind CAN socket to " << CAN_INTERFACE << ": " << strerror(errno);

    // Enable CAN FD frames
    constexpr int enable_canfd = 1;
    CHECK(setsockopt(can_socket_fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_canfd,
                     sizeof(enable_canfd)) == 0)
        << "Can't enable CAN FD frames: " << strerror(errno);

    // Set a receive timeout so we don't block indefinitely waiting for a response
    constexpr timeval timeout = {
        .tv_sec  = 0,
        .tv_usec = 1000,
    };
    CHECK(setsockopt(can_socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout,
                     sizeof(timeout)) == 0)
        << "can't set CAN socket receive timeout: " << strerror(errno);
}

void StSpinMotorController::sendAndReceiveMessage(const MotorIndex motor,
                                                  const OutgoingMessage& outgoing_message)
{
    std::array<uint8_t, MESSAGE_SIZE> tx{};
    populateTx(outgoing_message, tx);

    canfd_frame tx_frame = {
        .can_id = CAN_COMMAND_IDS.at(motor),
        .len    = static_cast<uint8_t>(MESSAGE_SIZE),
    };
    std::copy(tx.begin(), tx.end(), tx_frame.data);

    const ssize_t bytes_written = write(can_socket_fd_, &tx_frame, sizeof(tx_frame));
    CHECK(bytes_written == static_cast<ssize_t>(sizeof(tx_frame)))
        << "failed to send CAN FD frame to motor " << motor << ": " << strerror(errno);

    const uint32_t response_id = CAN_RESPONSE_IDS.at(motor);
    for (unsigned int attempt = 0; attempt < MAX_RECEIVE_ATTEMPTS; ++attempt)
    {
        canfd_frame rx_frame     = {};
        const ssize_t bytes_read = read(can_socket_fd_, &rx_frame, sizeof(rx_frame));
        if (bytes_read < 0)
        {
            if (errno == EAGAIN || errno == EWOULDBLOCK)
            {
                // No frame received within the receive timeout, try again
                continue;
            }
            LOG(FATAL) << "Failed to read CAN FD frame: " << strerror(errno);
        }

        if (rx_frame.can_id != response_id)
        {
            // Response for a different motor; ignore it and keep waiting
            continue;
        }

        std::array<uint8_t, MESSAGE_SIZE> message{};
        std::copy_n(rx_frame.data, MESSAGE_SIZE, message.begin());
        processRx(motor, message);
        return;
    }

    LOG(WARNING) << "Motor " << motor << " did not respond after " << MAX_RECEIVE_ATTEMPTS
                 << " receive attempts; giving up";
}

void StSpinMotorController::populateTx(const OutgoingMessage& outgoing_message,
                                       std::array<uint8_t, MESSAGE_SIZE>& tx)
{
    std::visit(
        [&]<typename TMessage>(TMessage&& message)
        {
            using T = std::decay_t<TMessage>;
            if constexpr (std::is_same_v<T, NoOpMessage>)
            {
                tx[0] = static_cast<uint8_t>(StSpinOpcode::NO_OP);
            }
            else if constexpr (std::is_same_v<T, SetTargetSpeedMessage>)
            {
                tx[0] = static_cast<uint8_t>(StSpinOpcode::SET_TARGET_SPEED);
                tx[1] = static_cast<uint8_t>(message.motor_enabled);
                tx[2] =
                    static_cast<uint8_t>(0xFF & (message.motor_target_speed_rpm >> 8));
                tx[3] = static_cast<uint8_t>(0xFF & message.motor_target_speed_rpm);
            }
            else if constexpr (std::is_same_v<T, SetTargetTorqueMessage>)
            {
                tx[0] = static_cast<uint8_t>(StSpinOpcode::SET_TARGET_TORQUE);
                tx[1] = static_cast<uint8_t>(message.motor_enabled);
                tx[2] = static_cast<uint8_t>(0xFF & (message.motor_target_torque >> 8));
                tx[3] = static_cast<uint8_t>(0xFF & message.motor_target_torque);
            }
            else if constexpr (std::is_same_v<T, SetResponseTypeMessage>)
            {
                tx[0] = static_cast<uint8_t>(StSpinOpcode::SET_RESPONSE_TYPE);
                tx[1] = static_cast<uint8_t>(message.response_type);
            }
            else if constexpr (std::is_same_v<T, SetPidTorqueKpKiMessage>)
            {
                tx[0] = static_cast<uint8_t>(StSpinOpcode::SET_PID_TORQUE_KP_KI);
                tx[1] = static_cast<uint8_t>(0xFF & (message.kp >> 8));
                tx[2] = static_cast<uint8_t>(0xFF & message.kp);
                tx[3] = static_cast<uint8_t>(0xFF & (message.ki >> 8));
                tx[4] = static_cast<uint8_t>(0xFF & message.ki);
            }
            else if constexpr (std::is_same_v<T, SetPidFluxKpKiMessage>)
            {
                tx[0] = static_cast<uint8_t>(StSpinOpcode::SET_PID_FLUX_KP_KI);
                tx[1] = static_cast<uint8_t>(0xFF & (message.kp >> 8));
                tx[2] = static_cast<uint8_t>(0xFF & message.kp);
                tx[3] = static_cast<uint8_t>(0xFF & (message.ki >> 8));
                tx[4] = static_cast<uint8_t>(0xFF & message.ki);
            }
            else if constexpr (std::is_same_v<T, SetPidSpeedKpKiMessage>)
            {
                tx[0] = static_cast<uint8_t>(StSpinOpcode::SET_PID_SPEED_KP_KI);
                tx[1] = static_cast<uint8_t>(0xFF & (message.kp >> 8));
                tx[2] = static_cast<uint8_t>(0xFF & message.kp);
                tx[3] = static_cast<uint8_t>(0xFF & (message.ki >> 8));
                tx[4] = static_cast<uint8_t>(0xFF & message.ki);
            }
            else if constexpr (std::is_same_v<T, SetSpeedFeedForwardKaKvMessage>)
            {
                tx[0] = static_cast<uint8_t>(StSpinOpcode::SET_SPEED_FEED_FORWARD_KA_KV);
                tx[1] = static_cast<uint8_t>(0xFF & (message.ka >> 8));
                tx[2] = static_cast<uint8_t>(0xFF & message.ka);
                tx[3] = static_cast<uint8_t>(0xFF & (message.kv >> 8));
                tx[4] = static_cast<uint8_t>(0xFF & message.kv);
            }
            else if constexpr (std::is_same_v<T, SetSpeedFeedForwardKsMessage>)
            {
                tx[0] = static_cast<uint8_t>(StSpinOpcode::SET_SPEED_FEED_FORWARD_KS);
                tx[1] = static_cast<uint8_t>(0xFF & (message.ks >> 8));
                tx[2] = static_cast<uint8_t>(0xFF & message.ks);
            }
        },
        outgoing_message);
}

void StSpinMotorController::processRx(const MotorIndex motor,
                                      const std::array<uint8_t, MESSAGE_SIZE>& rx)
{
    switch (static_cast<StSpinResponseType>(rx[0]))
    {
        case StSpinResponseType::SPEED_AND_FAULTS:
        {
            motor_status_[motor].speed =
                static_cast<int16_t>((static_cast<uint16_t>(rx[1]) << 8) | rx[2]);
            const uint16_t fault_flags =
                static_cast<uint16_t>((static_cast<uint16_t>(rx[3]) << 8) | rx[4]);
            updateFaults(motor, fault_flags);
            break;
        }
        case StSpinResponseType::IQ_AND_ID:
        {
            motor_status_[motor].iq =
                static_cast<int16_t>((static_cast<uint16_t>(rx[1]) << 8) | rx[2]);
            motor_status_[motor].id =
                static_cast<int16_t>((static_cast<uint16_t>(rx[3]) << 8) | rx[4]);
            break;
        }
        case StSpinResponseType::VQ_AND_VD:
        {
            motor_status_[motor].vq =
                static_cast<int16_t>((static_cast<uint16_t>(rx[1]) << 8) | rx[2]);
            motor_status_[motor].vd =
                static_cast<int16_t>((static_cast<uint16_t>(rx[3]) << 8) | rx[4]);
            break;
        }
        case StSpinResponseType::PHASE_CURRENT_AND_VOLTAGE:
        {
            motor_status_[motor].phase_current =
                static_cast<int16_t>((static_cast<uint16_t>(rx[1]) << 8) | rx[2]);
            motor_status_[motor].phase_voltage =
                static_cast<int16_t>((static_cast<uint16_t>(rx[3]) << 8) | rx[4]);
            break;
        }
        case StSpinResponseType::IQ_AND_IQ_REF:
        {
            motor_status_[motor].iq =
                static_cast<int16_t>((static_cast<uint16_t>(rx[1]) << 8) | rx[2]);
            motor_status_[motor].iq_ref =
                static_cast<int16_t>((static_cast<uint16_t>(rx[3]) << 8) | rx[4]);
            break;
        }
        case StSpinResponseType::ID_AND_ID_REF:
        {
            motor_status_[motor].id =
                static_cast<int16_t>((static_cast<uint16_t>(rx[1]) << 8) | rx[2]);
            motor_status_[motor].id_ref =
                static_cast<int16_t>((static_cast<uint16_t>(rx[3]) << 8) | rx[4]);
            break;
        }
        case StSpinResponseType::SPEED_AND_SPEED_REF:
        {
            motor_status_[motor].speed =
                static_cast<int16_t>((static_cast<uint16_t>(rx[1]) << 8) | rx[2]);
            motor_status_[motor].speed_ref =
                static_cast<int16_t>((static_cast<uint16_t>(rx[3]) << 8) | rx[4]);
            break;
        }
        case StSpinResponseType::MOTOR_STATE:
        {
            motor_status_[motor].state =
                static_cast<StSpinMotorState>(rx[opcode_index + 1]);

            motor_status_[motor].aligned = rx[opcode_index + 2] != 0;

            break;
        }
    }
}

void StSpinMotorController::sendMotorStatusToPlotJuggler(const MotorIndex motor)
{
    for (const StSpinResponseType response_type :
         {StSpinResponseType::SPEED_AND_SPEED_REF, StSpinResponseType::IQ_AND_IQ_REF,
          StSpinResponseType::ID_AND_ID_REF, StSpinResponseType::SPEED_AND_FAULTS})
    {
        sendAndReceiveMessage(motor, SetResponseTypeMessage{response_type});
    }

    const MotorStatus& motor_status = motor_status_.at(motor);

    LOG(PLOTJUGGLER) << *createPlotJugglerValue({
        {motor + "/speed", motor_status.speed},
        {motor + "/speed_ref", motor_status.speed_ref},
        {motor + "/iq", motor_status.iq},
        {motor + "/iq_ref", motor_status.iq_ref},
        {motor + "/id", motor_status.id},
        {motor + "/id_ref", motor_status.id_ref},
    });
}

void StSpinMotorController::waitUntilAlignedAndRunning()
{
    for (const MotorIndex motor : driveMotors())
    {
        sendAndReceiveMessage(motor,
                              SetResponseTypeMessage{StSpinResponseType::MOTOR_STATE});

        sendAndReceiveMessage(motor, SetTargetSpeedMessage{.motor_enabled          = true,
                                                           .motor_target_speed_rpm = 0});
    }

    for (const MotorIndex motor : driveMotors())
    {
        const auto deadline =
            std::chrono::steady_clock::now() + WAIT_ALIGNED_RUNNING_TIMEOUT;
        bool ready = false;

        const MotorStatus& status = motor_status_.at(motor);

        while (std::chrono::steady_clock::now() < deadline)
        {
            sendAndReceiveMessage(motor, NoOpMessage{});

            if (status.state == StSpinMotorState::FAULT_NOW ||
                status.state == StSpinMotorState::FAULT_OVER)
            {
                LOG(WARNING) << "Motor " << motor << " fault on alignment check (state: "
                             << static_cast<int>(status.state) << ")";

                break;
            }

            if (status.aligned && status.state == StSpinMotorState::RUN)
            {
                LOG(INFO) << "motor " << motor << " is aligned and running";
                ready = true;
                break;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        if (!ready)
        {
            LOG(WARNING) << "Motor " << motor << " not aligned and in RUN state "
                         << "within " << WAIT_ALIGNED_RUNNING_TIMEOUT.count() << "ms "
                         << "(aligned: " << status.aligned
                         << ", state: " << static_cast<int>(status.state) << ")";

            motor_status_.at(motor).enabled = false;
        }
    }
}
