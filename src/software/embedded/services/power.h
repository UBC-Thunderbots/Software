#pragma once

#include <atomic>
#include <fstream>
#include <thread>

#include "proto/power_frame_msg.pb.h"
#include "shared/uart_framing/uart_framing.hpp"
#include "software/uart/boost_uart_communication.h"

/**
 * A service that interfaces with the power board, executing kick/chip/dribbler commands
 * and reporting the power status and any power-related faults.
 */
class PowerService
{
   public:
    /**
     * Constructs a new PowerService and opens the serial connection to the power board.
     *
     * @param kick_coefficient The coefficient used in kick speed to pulse width
     * conversion
     * @param kick_constant The constant used in kick speed to pulse width conversion
     * @param chip_constant The constant used in chip distance to pulse width conversion
     */
    explicit PowerService(double kick_coefficient, int kick_constant, int chip_constant);
    ~PowerService();

    /**
     * Polls the power service to execute the given DirectControlPrimitive and update
     * the current power status.
     *
     * @param primitive DirectControlPrimitive to execute
     * @param robot_status RobotStatus message to modify with the current power status
     */
    void poll(const TbotsProto::DirectControlPrimitive& primitive,
              TbotsProto::RobotStatus& robot_status);

    /**
     * Performs a single read/write cycle with the power board.
     */
    void tick();

   private:
    /**
     * Continuously reads and writes the power board until shutdown.
     */
    void continuousRead();

    /**
     * Reads a power status frame from the power board over UART.
     *
     * @return the power status read from the power board, or nullopt if the
     * read was unsuccessful
     */
    std::optional<TbotsProto_PowerStatus> readPowerStatus() const;

    /**
     * Writes a power frame to the power board over UART.
     *
     * @param frame the power frame to write to the power board
     */
    void writePowerFrame(const TbotsProto_PowerFrame& frame) const;

    /**
     * Updates the power control command to execute with the one in the given
     * DirectControlPrimitive, and updates the given robot status with the latest
     * power status.
     *
     * @param direct_control DirectControlPrimitive to execute
     * @param robot_status RobotStatus message to modify with the current power status
     */
    void updatePowerControlAndStatus(
        const TbotsProto::DirectControlPrimitive& direct_control,
        TbotsProto::RobotStatus& robot_status);

    /**
     * Populates the given robot status with any power-related error codes.
     *
     * @param robot_status RobotStatus message to modify with error codes
     */
    void updateErrorCodes(TbotsProto::RobotStatus& robot_status);

    /**
     * Updates the chicker/kicker status in the given robot status.
     *
     * @param direct_control DirectControlPrimitive to execute
     * @param robot_status RobotStatus message to modify with the current
     *                     chicker/kicker status
     */
    void updateChickerStatus(const TbotsProto::DirectControlPrimitive& direct_control,
                             TbotsProto::RobotStatus& robot_status);

    /**
     * Updates the dribbler command to execute with the one in the given
     * DirectControlPrimitive, and updates the given robot status with the latest
     * dribbler status.
     *
     * @param direct_control DirectControlPrimitive to execute
     * @param robot_status RobotStatus message to modify with the current dribbler status
     */
    void updateDribblerStatus(const TbotsProto::DirectControlPrimitive& direct_control,
                              TbotsProto::RobotStatus& robot_status);

    /**
     * Locates the Raspberry Pi undervoltage hwmon alarm file and opens it.
     */
    void openUndervoltageAlarm();
    
    /**
     * Returns whether the power supply is currently stable.
     *
     * @return true if the power supply is stable, false otherwise
     */
    bool isPowerSupplyStable();

    /**
     * Returns the current CPU temperature.
     *
     * @return the current CPU temperature in degrees Celsius
     */
    double getCpuTemperature();

    const double kick_coefficient_;
    const int kick_constant_;
    const int chip_constant_;

    std::thread read_thread_;
    std::atomic<TbotsProto_PowerStatus> power_status_;
    std::atomic<TbotsProto_PowerPulseControl> power_pulse_command_;
    std::atomic<TbotsProto_DribblerControl> dribbler_command_;
    std::unique_ptr<BoostUartCommunication> uart_;

    std::ifstream undervoltage_alarm_file_;
    std::ifstream cpu_temp_file_;

    std::chrono::time_point<std::chrono::steady_clock> last_time_kicker_fired_;
    std::chrono::time_point<std::chrono::steady_clock> last_time_chipper_fired_;

    // Constants
    const size_t READ_BUFFER_SIZE =
        getMarshalledSize(TbotsProto_PowerStatus TbotsProto_PowerStatus_init_default);
    const std::string DEVICE_SERIAL_PORT             = "/dev/ttyAMA0";
    const std::string HWMON_ROOT_PATH                = "/sys/class/hwmon";
    const std::string HWMON_UNDERVOLTAGE_DRIVER_NAME = "rpi_volt";
    const std::string HWMON_UNDERVOLTAGE_ALARM_FILE  = "in0_lcrit_alarm";
    const std::string CPU_TEMP_FILE_PATH    = "/sys/class/thermal/thermal_zone0/temp";
    static constexpr unsigned int BAUD_RATE = 460800;

    // Required flag to exit power service cleanly
    bool is_running_ = true;
};
