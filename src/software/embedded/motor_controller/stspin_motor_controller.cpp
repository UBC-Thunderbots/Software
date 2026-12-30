#include "software/embedded/motor_controller/stspin_motor_controller.h"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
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

namespace
{
constexpr size_t TYPE_INDEX    = 0;
constexpr size_t PAYLOAD_INDEX = 1;

void writeI16(uint8_t* dest, const int16_t value)
{
    const auto bits = static_cast<uint16_t>(value);
    dest[0]         = static_cast<uint8_t>((bits >> 8) & 0xFF);
    dest[1]         = static_cast<uint8_t>(bits & 0xFF);
}

int16_t readI16(const uint8_t* src)
{
    return static_cast<int16_t>((static_cast<uint16_t>(src[0]) << 8) | src[1]);
}

void writeEnabledValue(uint8_t* frame, const StSpinOpcode opcode, const bool enabled,
                       const int16_t value)
{
    frame[TYPE_INDEX]    = static_cast<uint8_t>(opcode);
    frame[PAYLOAD_INDEX] = static_cast<uint8_t>(enabled);
    writeI16(frame + PAYLOAD_INDEX + 1, value);
}

template <typename PidMessage>
void writePid(uint8_t* frame, const StSpinOpcode opcode, const PidMessage& message)
{
    frame[TYPE_INDEX] = static_cast<uint8_t>(opcode);
    writeI16(frame + PAYLOAD_INDEX, message.kp);
    writeI16(frame + PAYLOAD_INDEX + 2, message.ki);
}

void drainCanSocket(const int fd)
{
    can_frame discarded{};
    while (read(fd, &discarded, sizeof(discarded)) > 0)
    {
    }
}
}  // namespace

StSpinMotorController::StSpinMotorController(
    const robot_constants::RobotConstants& robot_constants)
    : robot_constants_(robot_constants),
      reset_gpio_(std::make_unique<GpioCharDev>(RESET_GPIO_PIN, GpioDirection::OUTPUT,
                                                GpioState::HIGH))
{
    openCanSocket();
}

StSpinMotorController::~StSpinMotorController()
{
    if (can_fd_ >= 0)
    {
        close(can_fd_);
    }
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
    can_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    CHECK(can_fd_ >= 0) << "can't open CAN socket: " << strerror(errno);

    const int flags = fcntl(can_fd_, F_GETFL, 0);
    CHECK(flags >= 0) << "can't read CAN socket flags: " << strerror(errno);
    CHECK(fcntl(can_fd_, F_SETFL, flags | O_NONBLOCK) >= 0)
        << "can't set CAN socket non-blocking: " << strerror(errno);

    ifreq ifr{};
    std::strncpy(ifr.ifr_name, CAN_INTERFACE, IFNAMSIZ - 1);
    CHECK(ioctl(can_fd_, SIOCGIFINDEX, &ifr) >= 0)
        << "can't find " << CAN_INTERFACE << ": " << strerror(errno);

    sockaddr_can addr{};
    addr.can_family  = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    CHECK(bind(can_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) >= 0)
        << "can't bind CAN socket: " << strerror(errno);
}

void StSpinMotorController::sendAndReceiveMessage(const MotorIndex motor,
                                                  const OutgoingMessage& outgoing_message)
{
    const uint32_t command_id = CAN_COMMAND_ID_BASE + MOTOR_IDS.at(motor);
    const uint32_t reply_id   = CAN_REPLY_ID_BASE + MOTOR_IDS.at(motor);

    can_filter filter{};
    filter.can_id   = reply_id;
    filter.can_mask = CAN_SFF_MASK;
    if (setsockopt(can_fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0)
    {
        LOG(WARNING) << "Can't set CAN filter for motor " << motor << ": "
                     << strerror(errno);
        return;
    }

    drainCanSocket(can_fd_);

    std::array<uint8_t, MESSAGE_SIZE> payload{};
    populateTx(outgoing_message, payload);

    can_frame tx{};
    tx.can_id  = command_id;
    tx.can_dlc = static_cast<uint8_t>(MESSAGE_SIZE);
    std::copy(payload.begin(), payload.end(), tx.data);
    if (write(can_fd_, &tx, sizeof(tx)) != static_cast<ssize_t>(sizeof(tx)))
    {
        LOG(WARNING) << "CAN write failed for motor " << motor << ": " << strerror(errno);
        return;
    }

    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(CAN_REPLY_TIMEOUT_MS);
    while (std::chrono::steady_clock::now() < deadline)
    {
        const int remaining_ms =
            static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                 deadline - std::chrono::steady_clock::now())
                                 .count());

        pollfd pfd{.fd = can_fd_, .events = POLLIN, .revents = 0};
        const int poll_result = poll(&pfd, 1, std::max(remaining_ms, 0));
        if (poll_result < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            break;
        }
        if (poll_result == 0)
        {
            break;
        }

        can_frame rx{};
        if (read(can_fd_, &rx, sizeof(rx)) != static_cast<ssize_t>(sizeof(rx)))
        {
            if (errno == EAGAIN || errno == EWOULDBLOCK)
            {
                continue;
            }
            break;
        }
        if ((rx.can_id & CAN_SFF_MASK) != reply_id || rx.can_dlc < PAYLOAD_INDEX + 4)
        {
            continue;
        }

        std::array<uint8_t, MESSAGE_SIZE> message{};
        std::copy(rx.data, rx.data + MESSAGE_SIZE, message.begin());
        processRx(motor, message);
        return;
    }

    LOG(WARNING) << "No CAN reply from motor " << motor;
}

void StSpinMotorController::populateTx(const OutgoingMessage& outgoing_message,
                                       std::array<uint8_t, MESSAGE_SIZE>& tx)
{
    tx.fill(0);
    std::visit(
        [&](const auto& message)
        {
            using T = std::decay_t<decltype(message)>;
            if constexpr (std::is_same_v<T, NoOpMessage>)
            {
                tx[TYPE_INDEX] = static_cast<uint8_t>(StSpinOpcode::NO_OP);
            }
            else if constexpr (std::is_same_v<T, SetTargetSpeedMessage>)
            {
                writeEnabledValue(tx.data(), StSpinOpcode::SET_TARGET_SPEED,
                                  message.motor_enabled, message.motor_target_speed_rpm);
            }
            else if constexpr (std::is_same_v<T, SetTargetTorqueMessage>)
            {
                writeEnabledValue(tx.data(), StSpinOpcode::SET_TARGET_TORQUE,
                                  message.motor_enabled, message.motor_target_torque);
            }
            else if constexpr (std::is_same_v<T, SetResponseTypeMessage>)
            {
                tx[TYPE_INDEX]    = static_cast<uint8_t>(StSpinOpcode::SET_RESPONSE_TYPE);
                tx[PAYLOAD_INDEX] = static_cast<uint8_t>(message.response_type);
            }
            else if constexpr (std::is_same_v<T, SetPidTorqueKpKiMessage>)
            {
                writePid(tx.data(), StSpinOpcode::SET_PID_TORQUE_KP_KI, message);
            }
            else if constexpr (std::is_same_v<T, SetPidFluxKpKiMessage>)
            {
                writePid(tx.data(), StSpinOpcode::SET_PID_FLUX_KP_KI, message);
            }
            else if constexpr (std::is_same_v<T, SetPidSpeedKpKiMessage>)
            {
                writePid(tx.data(), StSpinOpcode::SET_PID_SPEED_KP_KI, message);
            }
        },
        outgoing_message);
}

void StSpinMotorController::processRx(const MotorIndex motor,
                                      const std::array<uint8_t, MESSAGE_SIZE>& message)
{
    const int16_t first  = readI16(&message[PAYLOAD_INDEX]);
    const int16_t second = readI16(&message[PAYLOAD_INDEX + 2]);
    MotorStatus& status  = motor_status_.at(motor);

    switch (static_cast<StSpinResponseType>(message[TYPE_INDEX]))
    {
        case StSpinResponseType::SPEED_AND_FAULTS:
            status.speed = first;
            updateFaults(motor, static_cast<uint16_t>(second));
            break;
        case StSpinResponseType::IQ_AND_ID:
            status.iq = first;
            status.id = second;
            break;
        case StSpinResponseType::VQ_AND_VD:
            status.vq = first;
            status.vd = second;
            break;
        case StSpinResponseType::PHASE_CURRENT_AND_VOLTAGE:
            status.phase_current = first;
            status.phase_voltage = second;
            break;
        case StSpinResponseType::IQ_AND_IQ_REF:
            status.iq     = first;
            status.iq_ref = second;
            break;
        case StSpinResponseType::ID_AND_ID_REF:
            status.id     = first;
            status.id_ref = second;
            break;
        case StSpinResponseType::SPEED_AND_SPEED_REF:
            status.speed     = first;
            status.speed_ref = second;
            break;
    }
    case StSpinResponseType::MOTOR_STATE:
    {
        motor_status_[motor].state = static_cast<StSpinMotorState>(rx[opcode_index + 1]);

        motor_status_[motor].aligned = rx[opcode_index + 2] != 0;
        break;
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
