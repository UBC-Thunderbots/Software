#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <variant>

#include "software/embedded/gpio/gpio.h"
#include "software/embedded/motor_controller/motor_controller.h"
#include "software/embedded/motor_controller/motor_fault_indicator.h"
#include "software/embedded/motor_controller/motor_index.h"
#include "software/embedded/motor_controller/stspin_types.h"

/**
 * Motor controller for controlling our 6th generation STSPIN motor drivers.
 *
 * We communicate with our MDv6 boards over CAN using a simple frame-based protocol.
 * This protocol is documented in the MDv6 firmware repo, which can be found at
 * https://github.com/UBC-Thunderbots/MDv6_Firmware
 */
class StSpinMotorController : public MotorController
{
   public:
    explicit StSpinMotorController(
        const robot_constants::RobotConstants& robot_constants);

    void setup() override;

    void reset() override;

    const MotorFaultIndicator& checkFaults(MotorIndex motor) override;

    int readThenWriteVelocity(MotorIndex motor, int target_velocity) override;

    void immediatelyDisable() override;

   private:
    using OutgoingMessage =
        std::variant<NoOpMessage, SetResponseTypeMessage, SetTargetSpeedMessage,
                     SetTargetTorqueMessage, SetPidTorqueKpKiMessage,
                     SetPidFluxKpKiMessage, SetPidSpeedKpKiMessage,
                     SetSpeedFeedForwardKaKvMessage, SetSpeedFeedForwardKsMessage>;

    // Number of data bytes in each CAN frame
    static constexpr unsigned int MESSAGE_SIZE = 8;

    // Name of the SocketCAN interface used to communicate with the MD boards
    static constexpr std::string_view CAN_INTERFACE = "can0";

    // Each MD has two CAN IDs: one for commands sent by the Pi and one for
    // responses sent by the MD.
    // clang-format off
    static const inline std::unordered_map<MotorIndex, uint32_t> CAN_COMMAND_IDS = {
        {MotorIndex::FRONT_LEFT,  0x100},
        {MotorIndex::FRONT_RIGHT, 0x101},
        {MotorIndex::BACK_LEFT,   0x102},
        {MotorIndex::BACK_RIGHT,  0x103},
        {MotorIndex::DRIBBLER,    0x104},
    };
    static const inline std::unordered_map<MotorIndex, uint32_t> CAN_RESPONSE_IDS = {
        {MotorIndex::FRONT_LEFT,  0x200},
        {MotorIndex::FRONT_RIGHT, 0x201},
        {MotorIndex::BACK_LEFT,   0x202},
        {MotorIndex::BACK_RIGHT,  0x203},
        {MotorIndex::DRIBBLER,    0x204},
    };
    // clang-format on

    // Maximum number of receive attempts to wait for a response from a motor
    // before giving up. Prevents an unresponsive MD (e.g. firmware crash) from
    // blocking Thunderloop indefinitely
    static constexpr unsigned int MAX_RECEIVE_ATTEMPTS = 100;

    static constexpr int RESET_GPIO_PIN = 12;

    static constexpr int SPEED_PID_PROPORTIONAL_GAIN  = 439;
    static constexpr int SPEED_PID_INTEGRAL_GAIN      = 535;
    static constexpr int TORQUE_PID_PROPORTIONAL_GAIN = 336;
    static constexpr int TORQUE_PID_INTEGRAL_GAIN     = 170;

    static constexpr std::chrono::milliseconds WAIT_ALIGNED_RUNNING_TIMEOUT{5000};

    robot_constants::RobotConstants robot_constants_;

    int can_socket_fd_ = -1;

    std::unique_ptr<Gpio> reset_gpio_;

    struct MotorStatus
    {
        StSpinMotorState state = StSpinMotorState::IDLE;
        bool enabled;
        bool aligned;
        MotorFaultIndicator faults;
        uint16_t fault_flags;
        int16_t speed;
        int16_t speed_ref;
        int16_t iq;
        int16_t iq_ref;
        int16_t id;
        int16_t id_ref;
        int16_t vq;
        int16_t vd;
        int16_t phase_current;
        int16_t phase_voltage;
    };

    std::unordered_map<MotorIndex, MotorStatus> motor_status_;

    /**
     * Opens and configures the SocketCAN file descriptor for communicating with
     * the MD boards over CAN-FD.
     */
    void openCanSocket();

    /**
     * Transmits a message to the given motor and receives the motor's response
     * back over CAN-FD.
     *
     * @param motor the motor to send the message to
     * @param outgoing_message the outgoing message to send to the motor
     */
    void sendAndReceiveMessage(MotorIndex motor, const OutgoingMessage& outgoing_message);

    /**
     * Populates the CAN-FD data payload with the data from an outgoing message.
     *
     * @param outgoing_message the outgoing message to populate the payload with
     * @param tx the payload buffer to populate with the outgoing message's data
     */
    void populateTx(const OutgoingMessage& outgoing_message,
                    std::array<uint8_t, MESSAGE_SIZE>& tx);

    /**
     * Processes a CAN-FD response received from the given motor, caching any
     * motor status the response provides.
     *
     * @param motor the motor that the received message corresponds to
     * @param message the received message to process
     */
    void processRx(MotorIndex motor, const std::array<uint8_t, MESSAGE_SIZE>& message);

    /**
     * Records that the given faults were raised for a given motor.
     *
     * @param motor the motor to update the faults of
     * @param fault_flags the faults for the motor
     */
    void updateFaults(MotorIndex motor, uint16_t fault_flags);

    /**
     * Sends the target and measured speed and current (Iq and Id) for the
     * specified motor to PlotJuggler.
     *
     * @param motor the motor to plot the status of
     */
    void sendMotorStatusToPlotJuggler(MotorIndex motor);

    /**
     * Polls the state of all motors until encoder alignment is complete
     * and all motors have reached the RUN state.
     */
    void waitUntilAlignedAndRunning();

    friend class StSpinMotorControllerTest;
};
