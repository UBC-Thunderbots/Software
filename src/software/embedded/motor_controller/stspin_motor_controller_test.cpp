#include "software/embedded/motor_controller/stspin_motor_controller.h"

#include <boost/program_options.hpp>
#include <algorithm>
#include <chrono>
#include <csignal>
#include <iomanip>
#include <limits>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "shared/constants.h"
#include "software/constants.h"
#include "software/embedded/toml_config/toml_config_client.h"
#include "software/logger/logger.h"
#include "software/logger/network_logger.h"

// Flag to indicate when a stop has been requested (e.g. via Ctrl+C)
static volatile std::sig_atomic_t g_stop_requested = false;

class StSpinMotorControllerTest
{
   public:
    struct CommandLineArgs
    {
        struct PidOption
        {
            std::optional<int16_t> kp;
            std::optional<int16_t> ki;
        };

        bool help                = false;
        std::string mode         = "speed";
        int setpoint_duration_ms = 2000;
        int stress_duration_ms   = 10000;
        std::vector<int16_t> setpoints;
        std::unordered_set<MotorIndex> enabled_motors;
        PidOption torque_pid;
        PidOption flux_pid;
        PidOption speed_pid;
    };

    explicit StSpinMotorControllerTest(CommandLineArgs args) : args_(std::move(args)) {}

    void runMotorTest() const
    {
        LOG(INFO) << "Running Motor Test";

        std::stringstream ss;
        for (const MotorIndex motor : args_.enabled_motors)
        {
            ss << motor << " ";
        }
        LOG(INFO) << "Enabled motors: " << ss.str();

        const auto motor_controller = std::make_unique<StSpinMotorController>(
            robot_constants::createRobotConstants());
        motor_controller->setup();

        LOG(INFO) << "Motor controller setup complete";

        for (const MotorIndex motor : args_.enabled_motors)
        {
            if (args_.torque_pid.kp && args_.torque_pid.ki)
            {
                motor_controller->sendAndReceiveMessage(
                    motor, SetPidTorqueKpKiMessage{.kp = args_.torque_pid.kp.value(),
                                                   .ki = args_.torque_pid.ki.value()});
            }

            if (args_.flux_pid.kp && args_.flux_pid.ki)
            {
                motor_controller->sendAndReceiveMessage(
                    motor, SetPidFluxKpKiMessage{.kp = args_.flux_pid.kp.value(),
                                                 .ki = args_.flux_pid.ki.value()});
            }

            if (args_.speed_pid.kp && args_.speed_pid.ki)
            {
                motor_controller->sendAndReceiveMessage(
                    motor, SetPidSpeedKpKiMessage{.kp = args_.speed_pid.kp.value(),
                                                  .ki = args_.speed_pid.ki.value()});
            }
        }

        LOG(INFO) << "PID configuration complete";

        LOG(INFO) << "Running " << args_.mode << " profile";

        for (const int16_t setpoint : args_.setpoints)
        {
            if (g_stop_requested)
            {
                break;
            }

            StSpinMotorController::OutgoingMessage command_message;
            if (args_.mode == "speed")
            {
                command_message = SetTargetSpeedMessage{
                    .motor_enabled          = true,
                    .motor_target_speed_rpm = setpoint,
                };
            }
            else if (args_.mode == "torque")
            {
                command_message = SetTargetTorqueMessage{
                    .motor_enabled       = true,
                    .motor_target_torque = setpoint,
                };
            }

            for (const MotorIndex motor : args_.enabled_motors)
            {
                motor_controller->sendAndReceiveMessage(motor, command_message);
            }

            auto start_time = std::chrono::steady_clock::now();
            auto duration   = std::chrono::milliseconds(args_.setpoint_duration_ms);
            while (std::chrono::steady_clock::now() - start_time < duration)
            {
                if (g_stop_requested)
                {
                    break;
                }

                for (const MotorIndex motor : args_.enabled_motors)
                {
                    motor_controller->sendMotorStatusToPlotJuggler(motor);
                    motor_controller->checkFaults(motor);
                }

                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }

        motor_controller->immediatelyDisable();

        LOG(INFO) << "Motor Test Complete";
    }

    void runCommsStressTest() const
    {
        LOG(INFO) << "Running CAN Communication Stress Test";
        LOG(INFO) << "Motors will not be commanded; only NoOp and response-type "
                     "query messages will be sent";

        std::stringstream ss;
        for (const MotorIndex motor : args_.enabled_motors)
        {
            ss << motor << " ";
        }
        LOG(INFO) << "Enabled motors: " << ss.str();

        const auto motor_controller = std::make_unique<StSpinMotorController>(
            robot_constants::createRobotConstants());

        // Initialize motor status entries without calling setup(), which
        // commands the motors and waits for encoder alignment.
        for (const MotorIndex motor : reflective_enum::values<MotorIndex>())
        {
            motor_controller->motor_status_.try_emplace(motor);
        }

        struct MotorStressStats
        {
            uint64_t messages_sent    = 0;
            uint64_t replies_received = 0;
            uint64_t failures         = 0;
            int64_t min_rtt_us        = std::numeric_limits<int64_t>::max();
            int64_t max_rtt_us        = 0;
            int64_t total_rtt_us      = 0;
        };

        std::unordered_map<MotorIndex, MotorStressStats> motor_stats;
        for (const MotorIndex motor : args_.enabled_motors)
        {
            motor_stats.emplace(motor, MotorStressStats{});
        }

        const std::vector<StSpinMotorController::OutgoingMessage> messages = {
            NoOpMessage{},
            SetResponseTypeMessage{StSpinResponseType::SPEED_AND_FAULTS},
            SetResponseTypeMessage{StSpinResponseType::IQ_AND_ID},
            SetResponseTypeMessage{StSpinResponseType::VQ_AND_VD},
            SetResponseTypeMessage{StSpinResponseType::PHASE_CURRENT_AND_VOLTAGE},
            SetResponseTypeMessage{StSpinResponseType::IQ_AND_IQ_REF},
            SetResponseTypeMessage{StSpinResponseType::ID_AND_ID_REF},
            SetResponseTypeMessage{StSpinResponseType::SPEED_AND_SPEED_REF},
            SetResponseTypeMessage{StSpinResponseType::MOTOR_STATE},
        };

        const auto end_time = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(args_.stress_duration_ms);
        size_t message_index    = 0;
        uint64_t total_sent     = 0;
        uint64_t total_replies  = 0;
        uint64_t total_failures = 0;

        LOG(INFO) << "Running communication stress test for "
                  << args_.stress_duration_ms << " ms";

        while (!g_stop_requested && std::chrono::steady_clock::now() < end_time)
        {
            for (const MotorIndex motor : args_.enabled_motors)
            {
                const auto& message = messages[message_index % messages.size()];
                ++message_index;

                const auto start = std::chrono::steady_clock::now();
                const bool success =
                    motor_controller->sendAndReceiveMessage(motor, message);
                const auto rtt_us = std::chrono::duration_cast<std::chrono::microseconds>(
                                        std::chrono::steady_clock::now() - start)
                                        .count();

                auto& stats = motor_stats.at(motor);
                ++stats.messages_sent;
                ++total_sent;
                if (success)
                {
                    ++stats.replies_received;
                    ++total_replies;
                    stats.min_rtt_us =
                        std::min(stats.min_rtt_us, static_cast<int64_t>(rtt_us));
                    stats.max_rtt_us =
                        std::max(stats.max_rtt_us, static_cast<int64_t>(rtt_us));
                    stats.total_rtt_us += rtt_us;
                }
                else
                {
                    ++stats.failures;
                    ++total_failures;
                }
            }
        }

        LOG(INFO) << "CAN Communication Stress Test Complete";
        for (const MotorIndex motor : args_.enabled_motors)
        {
            const auto& stats    = motor_stats.at(motor);
            const double avg_rtt = stats.replies_received > 0
                                       ? static_cast<double>(stats.total_rtt_us) /
                                             static_cast<double>(stats.replies_received)
                                       : 0.0;
            const int64_t min_rtt = stats.replies_received > 0 ? stats.min_rtt_us : 0;

            LOG(INFO) << "Motor " << motor << ": sent=" << stats.messages_sent
                      << ", replies=" << stats.replies_received
                      << ", failures=" << stats.failures << ", avg_rtt="
                      << std::fixed << std::setprecision(1) << avg_rtt
                      << " us, min_rtt=" << min_rtt
                      << " us, max_rtt=" << stats.max_rtt_us << " us";
        }
        LOG(INFO) << "Totals: sent=" << total_sent << ", replies=" << total_replies
                  << ", failures=" << total_failures;
    }

   private:
    CommandLineArgs args_;
};

static std::vector<int16_t> parseSetpoints(const std::string& setpoints_str)
{
    std::vector<int16_t> setpoints;
    std::stringstream ss(setpoints_str);
    std::string item;

    while (std::getline(ss, item, ','))
    {
        if (!item.empty())
        {
            setpoints.push_back(static_cast<int16_t>(std::stoi(item)));
        }
    }

    return setpoints;
}

static std::unordered_set<MotorIndex> parseEnabledMotors(
    const std::string& enabled_motors_str)
{
    std::string enabled_motors_lowercase_str = enabled_motors_str;
    std::transform(enabled_motors_str.begin(), enabled_motors_str.end(),
                   enabled_motors_lowercase_str.begin(),
                   [](unsigned char c) { return std::tolower(c); });

    if (enabled_motors_lowercase_str == "all")
    {
        constexpr auto all_motors = driveMotors();
        return {all_motors.begin(), all_motors.end()};
    }

    std::unordered_set<MotorIndex> enabled_motors;
    std::stringstream ss(enabled_motors_lowercase_str);
    std::string item;

    while (std::getline(ss, item, ','))
    {
        if (item == "fl")
        {
            enabled_motors.insert(MotorIndex::FRONT_LEFT);
        }
        else if (item == "fr")
        {
            enabled_motors.insert(MotorIndex::FRONT_RIGHT);
        }
        else if (item == "bl")
        {
            enabled_motors.insert(MotorIndex::BACK_LEFT);
        }
        else if (item == "br")
        {
            enabled_motors.insert(MotorIndex::BACK_RIGHT);
        }
    }

    return enabled_motors;
}

int main(int argc, char** argv)
{
    TomlConfigClient toml_client(TOML_CONFIG_FILE_PATH);

    const RobotId robot_id =
        static_cast<const RobotId>(std::stoul(toml_client.get(ROBOT_ID_CONFIG_KEY)));
    const std::string network_interface =
        toml_client.get(ROBOT_NETWORK_INTERFACE_CONFIG_KEY);

    NetworkLoggerSingleton::initializeLogger(robot_id, true, network_interface);

    StSpinMotorControllerTest::CommandLineArgs args;

    boost::program_options::options_description desc{"Options"};
    // clang-format off
    desc.add_options()
        ("help,h", boost::program_options::bool_switch(&args.help), "Show help")
        ("mode", boost::program_options::value<std::string>(&args.mode),
            "Control mode: speed | torque | comms_stress")
        ("setpoints", boost::program_options::value<std::string>(),
            "Comma-separated setpoints (required for speed and torque modes)")
        ("setpoint_duration", boost::program_options::value<int>(&args.setpoint_duration_ms),
            "Duration to hold each setpoint in milliseconds")
        ("stress_duration", boost::program_options::value<int>(&args.stress_duration_ms),
            "Duration to run the communication stress test in milliseconds")
        ("enabled_motors", boost::program_options::value<std::string>(),
            "Motors to enable: 'all' (default) or comma-separated list (e.g. 'fl,fr,bl,br')")
        ("torque_kp", boost::program_options::value<int16_t>(), "Torque PID Kp")
        ("torque_ki", boost::program_options::value<int16_t>(), "Torque PID Ki")
        ("flux_kp", boost::program_options::value<int16_t>(), "Flux PID Kp")
        ("flux_ki", boost::program_options::value<int16_t>(), "Flux PID Ki")
        ("speed_kp", boost::program_options::value<int16_t>(), "Speed PID Kp")
        ("speed_ki", boost::program_options::value<int16_t>(), "Speed PID Ki");
    // clang-format on

    boost::program_options::variables_map vm;
    boost::program_options::store(parse_command_line(argc, argv, desc), vm);
    boost::program_options::notify(vm);

    if (args.help)
    {
        std::cout << desc << std::endl;
        return 0;
    }

    if (args.mode != "speed" && args.mode != "torque" &&
        args.mode != "comms_stress")
    {
        std::cerr << "Error: invalid mode '" << args.mode
                  << "' (expected speed, torque, or comms_stress)" << std::endl;
        return 1;
    }

    if (args.mode != "comms_stress")
    {
        if (!vm.count("setpoints"))
        {
            std::cerr << "Error: setpoints not set" << std::endl;
            return 1;
        }

        args.setpoints = parseSetpoints(vm.at("setpoints").as<std::string>());
    }

    if (vm.count("enabled_motors"))
    {
        args.enabled_motors =
            parseEnabledMotors(vm.at("enabled_motors").as<std::string>());
    }
    else
    {
        args.enabled_motors = parseEnabledMotors("all");
    }

    if (vm.count("torque_kp"))
    {
        args.torque_pid.kp = vm.at("torque_kp").as<int16_t>();
    }

    if (vm.count("torque_ki"))
    {
        args.torque_pid.ki = vm.at("torque_ki").as<int16_t>();
    }

    if (vm.count("flux_kp"))
    {
        args.flux_pid.kp = vm.at("flux_kp").as<int16_t>();
    }

    if (vm.count("flux_ki"))
    {
        args.flux_pid.ki = vm.at("flux_ki").as<int16_t>();
    }

    if (vm.count("speed_kp"))
    {
        args.speed_pid.kp = vm.at("speed_kp").as<int16_t>();
    }

    if (vm.count("speed_ki"))
    {
        args.speed_pid.ki = vm.at("speed_ki").as<int16_t>();
    }

    std::signal(SIGINT, [](int) { g_stop_requested = true; });

    StSpinMotorControllerTest stspin_motor_controller_test(args);
    if (args.mode == "comms_stress")
    {
        stspin_motor_controller_test.runCommsStressTest();
    }
    else
    {
        stspin_motor_controller_test.runMotorTest();
    }

    return 0;
}
