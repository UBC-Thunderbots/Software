#pragma once

#include <array>
#include <memory>
#include <unordered_map>
#include <variant>

#include "software/embedded/gpio/gpio.h"
#include "software/embedded/motor_controller/motor_controller.h"
#include "software/embedded/motor_controller/motor_fault_indicator.h"
#include "software/embedded/motor_controller/motor_index.h"
#include "software/embedded/motor_controller/stspin_types.h"

/**
 * Talks to the MD 6.5 boards over classic CAN on can0.
 *
 * Each frame is 8 bytes: a type byte and a 4-byte payload. The command ID is
 * 0x100 + motor id and the reply ID is 0x200 + motor id.
 */
class StSpinMotorController : public MotorController
{
   public:
    explicit StSpinMotorController(
        const robot_constants::RobotConstants& robot_constants);

    ~StSpinMotorController() override;

    void setup() override;

    void reset() override;

    const MotorFaultIndicator& checkFaults(MotorIndex motor) override;

    int readThenWriteVelocity(MotorIndex motor, int target_velocity) override;

    void immediatelyDisable() override;

   private:
    using OutgoingMessage =
        std::variant<NoOpMessage, SetResponseTypeMessage, SetTargetSpeedMessage,
                     SetTargetTorqueMessage, SetPidTorqueKpKiMessage,
                     SetPidFluxKpKiMessage, SetPidSpeedKpKiMessage>;

    static constexpr unsigned int MESSAGE_SIZE = 8;

    static constexpr uint32_t CAN_COMMAND_ID_BASE = 0x100;
    static constexpr uint32_t CAN_REPLY_ID_BASE   = 0x200;
    static constexpr int CAN_REPLY_TIMEOUT_MS     = 2;
    static constexpr const char* CAN_INTERFACE    = "can0";

    // Placeholder. Firmware still flashes every board as MD_ID 1.
    // clang-format off
    static const inline std::unordered_map<MotorIndex, uint8_t> MOTOR_IDS = {
        {MotorIndex::FRONT_LEFT, 1},
        {MotorIndex::FRONT_RIGHT, 2},
        {MotorIndex::BACK_LEFT, 3},
        {MotorIndex::BACK_RIGHT, 4},
    };
    // clang-format on

    static constexpr int RESET_GPIO_PIN = 12;

    static constexpr int SPEED_PID_PROPORTIONAL_GAIN  = 439;
    static constexpr int SPEED_PID_INTEGRAL_GAIN      = 535;
    static constexpr int TORQUE_PID_PROPORTIONAL_GAIN = 336;
    static constexpr int TORQUE_PID_INTEGRAL_GAIN     = 170;

    static constexpr std::chrono::milliseconds WAIT_ALIGNED_RUNNING_TIMEOUT{5000};

    robot_constants::RobotConstants robot_constants_;

    int can_fd_ = -1;

    std::unique_ptr<Gpio> reset_gpio_;

    struct MotorStatus
    {
        StSpinMotorState state = StSpinMotorState::IDLE;
        bool enabled           = false;
        bool aligned           = false;
        MotorFaultIndicator faults;
        uint16_t fault_flags  = 0;
        int16_t speed         = 0;
        int16_t speed_ref     = 0;
        int16_t iq            = 0;
        int16_t iq_ref        = 0;
        int16_t id            = 0;
        int16_t id_ref        = 0;
        int16_t vq            = 0;
        int16_t vd            = 0;
        int16_t phase_current = 0;
        int16_t phase_voltage = 0;
    };

    std::unordered_map<MotorIndex, MotorStatus> motor_status_;

    void openCanSocket();

    void sendAndReceiveMessage(MotorIndex motor, const OutgoingMessage& outgoing_message);

    void populateTx(const OutgoingMessage& outgoing_message,
                    std::array<uint8_t, MESSAGE_SIZE>& tx);

    void processRx(MotorIndex motor, const std::array<uint8_t, MESSAGE_SIZE>& message);

    void updateFaults(MotorIndex motor, uint16_t fault_flags);

    void sendMotorStatusToPlotJuggler(MotorIndex motor);

    /**
     * Polls the state of all motors until encoder alignment is complete
     * and all motors have reached the RUN state.
     */
    void waitUntilAlignedAndRunning();

    friend class StSpinMotorControllerTest;
};
