#include "software/embedded/thunderloop.h"

#include <Tracy.hpp>
#include <algorithm>
#include <chrono>
#include <csignal>
#include <iostream>
#include <optional>
#include <thread>

#include "proto/message_translation/tbots_geometry.h"
#include "proto/message_translation/tbots_protobuf.h"
#include "proto/primitive/primitive_msg_factory.h"
#include "proto/robot_crash_msg.pb.h"
#include "proto/robot_status_msg.pb.h"
#include "shared/constants.h"
#include "software/constants.h"
#include "software/embedded/primitive_executor.h"
#include "software/embedded/services/imu.h"
#include "software/embedded/services/motor.h"
#include "software/logger/custom_logging_levels.h"
#include "software/logger/network_logger.h"
#include "software/networking/tbots_network_exception.h"
#include "software/time/duration.h"
#include "software/tracy/tracy_constants.h"

namespace
{
/**
 * Stuff that the signal handler needs to stop the motors and send a crash message.
 *
 * The signal handler must be a free function with C linkage, so it cannot reach
 * Thunderloop's members directly. Instead, we populate a global CrashContext during
 * Thunderloop initialization with everything necessary to handle a crash.
 */
struct CrashContext
{
    MotorService* motor_service           = nullptr;
    TbotsProto::RobotStatus* robot_status = nullptr;
    int channel_id                        = 0;
    std::string network_interface;
    RobotId robot_id = 0;
};

CrashContext crash_context;

// Bounds on the estimated vision age. Estimates outside of these are clamped.
constexpr double MIN_VISION_AGE_S = 0.0;
constexpr double MAX_VISION_AGE_S = 0.2;

/**
 * Estimates how old the vision data a primitive was planned from is right now.
 *
 * The age is the vision age when Thunderscope sent the primitive, plus the one-way
 * network latency to the robot, plus how long the primitive has been waiting on the
 * robot. Unknown terms fall back to RTT_S / 2.
 *
 * @param primitive The received primitive
 * @param seconds_since_received How long ago the primitive was received
 *
 * @return the estimated vision age in seconds
 */
double estimateVisionAgeSeconds(const TbotsProto::Primitive& primitive,
                                double seconds_since_received)
{
    if (primitive.vision_age_at_send_s() <= 0.0)
    {
        return RTT_S / 2;
    }

    const double one_way_latency_s = primitive.estimated_one_way_latency_s() > 0.0
                                         ? primitive.estimated_one_way_latency_s()
                                         : RTT_S / 2;

    return std::clamp(primitive.vision_age_at_send_s() + one_way_latency_s +
                          std::max(seconds_since_received, 0.0),
                      MIN_VISION_AGE_S, MAX_VISION_AGE_S);
}
}  // namespace

/**
 * Handles a termination signal. Stops the motors, sends a crash message with the
 * stack dump, and exits.
 *
 * Must have C linkage to be registered with std::signal.
 *
 * @param signal_num the signal number that triggered the handler
 */
extern "C" void tbotsExit(const int signal_num)
{
    if (crash_context.motor_service)
    {
        crash_context.motor_service->reset();
    }

    // g3log may have died due to the termination signal, so it isn't reliable to LOG
    std::cerr << "\n\n!!!\nReceived termination signal: " << g3::signalToStr(signal_num)
              << std::endl;
    std::cerr << "Thunderloop shutting down\n!!!\n" << std::endl;

    TbotsProto::RobotCrash crash_msg;
    const auto dump = g3::internal::stackdump();
    crash_msg.set_robot_id(crash_context.robot_id);
    crash_msg.set_stack_dump(dump);
    crash_msg.set_exit_signal(g3::signalToStr(signal_num));
    *(crash_msg.mutable_status()) = *crash_context.robot_status;

    auto sender = ThreadedProtoUdpSender<TbotsProto::RobotCrash>(
        std::string(ROBOT_MULTICAST_CHANNELS.at(crash_context.channel_id)),
        ROBOT_CRASH_PORT, crash_context.network_interface, true);
    sender.sendProto(crash_msg);
    std::cerr << "Broadcasting robot crash msg";

    exit(signal_num);
}

Thunderloop::Thunderloop(const robot_constants::RobotConstants& robot_constants,
                         const bool enable_log_merging, const int loop_hz)
    : toml_config_client_(std::make_unique<TomlConfigClient>(TOML_CONFIG_FILE_PATH)),
      loop_hz_(loop_hz)
{
    const RobotId robot_id = std::stoi(toml_config_client_->get(ROBOT_ID_CONFIG_KEY));
    const int channel_id =
        std::stoi(toml_config_client_->get(ROBOT_MULTICAST_CHANNEL_CONFIG_KEY));
    const std::string network_interface =
        toml_config_client_->get(ROBOT_NETWORK_INTERFACE_CONFIG_KEY);

    g3::overrideSetupSignals({});

    std::signal(SIGSEGV, tbotsExit);
    std::signal(SIGTERM, tbotsExit);
    std::signal(SIGABRT, tbotsExit);
    std::signal(SIGFPE, tbotsExit);
    std::signal(SIGINT, tbotsExit);
    std::signal(SIGILL, tbotsExit);

    // Initialize the crash context used by the signal handler
    crash_context.robot_status      = &robot_status_;
    crash_context.channel_id        = channel_id;
    crash_context.network_interface = network_interface;
    crash_context.robot_id          = robot_id;

    NetworkLoggerSingleton::initializeLogger(robot_id, enable_log_merging,
                                             network_interface);

    const NetworkService::NetworkConfig network_config{
        .robot_id                 = static_cast<RobotId>(robot_id),
        .multicast_ip             = std::string(ROBOT_MULTICAST_CHANNELS.at(channel_id)),
        .primitive_listener_port  = PRIMITIVE_PORT,
        .robot_status_sender_port = ROBOT_STATUS_PORT,
        .full_system_to_robot_ip_notification_port =
            FULL_SYSTEM_TO_ROBOT_IP_NOTIFICATION_PORT,
        .robot_to_full_system_ip_notification_port =
            ROBOT_TO_FULL_SYSTEM_IP_NOTIFICATION_PORT,
        .interface = network_interface,
    };

    network_service_ = std::make_unique<NetworkService>(network_config);
    LOG(INFO) << "THUNDERLOOP: Network Service initialized!";

#ifndef DISABLE_POWER_SERVICE
    power_service_ = std::make_unique<PowerService>(
        std::stod(toml_config_client_->get(ROBOT_KICK_EXP_COEFF_CONFIG_KEY)),
        std::stoi(toml_config_client_->get(ROBOT_KICK_CONSTANT_CONFIG_KEY)),
        std::stoi(toml_config_client_->get(ROBOT_CHIP_PULSE_WIDTH_CONFIG_KEY)));
    LOG(INFO) << "THUNDERLOOP: Power Service initialized!";
#else
    LOG(INFO) << "THUNDERLOOP: Power Service DISABLED!";
#endif

#ifndef DISABLE_MOTOR_SERVICE
    motor_service_              = std::make_unique<MotorService>(robot_constants);
    crash_context.motor_service = motor_service_.get();
    motor_service_->setup();

    LOG(INFO) << "THUNDERLOOP: Motor Service initialized!";
#else
    LOG(INFO) << "THUNDERLOOP: Motor Service DISABLED!";
#endif

    imu_service_ = std::make_unique<ImuService>();
    LOG(INFO) << "THUNDERLOOP: IMU Service initialized!";

    robot_localizer_ = std::make_unique<RobotLocalizer>();
    LOG(INFO) << "THUNDERLOOP: Robot Localizer initialized!";

    primitive_executor_ = std::make_unique<PrimitiveExecutor>(robot_constants, robot_id);
    LOG(INFO) << "THUNDERLOOP: Primitive Executor initialized!";

    // Initial version setup
    std::string thunderloop_hash, thunderloop_date_flashed;
    std::ifstream hashFile("~/thunderbots_hashes/thunderloop.hash");
    std::ifstream dateFile("~/thunderbots_hashes/thunderloop.date");
    std::getline(hashFile, thunderloop_hash);
    std::getline(dateFile, thunderloop_date_flashed);
    hashFile.close();
    dateFile.close();

    robot_status_.set_robot_id(robot_id);
    robot_status_.set_thunderloop_version(thunderloop_hash);
    robot_status_.set_thunderloop_date_flashed(thunderloop_date_flashed);

    LOG(INFO) << "THUNDERLOOP: finished initialization with ROBOT ID: " << robot_id
              << ", CHANNEL ID: " << channel_id
              << ", and NETWORK INTERFACE: " << network_interface;
    LOG(INFO)
        << "THUNDERLOOP: to update Thunderloop configuration, edit TOML config file and restart Thunderloop";
}

/*
 * Run the main robot loop!
 *
 * Each iteration reads from the sensors and network, fuses them into a robot state
 * estimate, steps the active primitive, and drives the actuators. The body is kept
 * as a short sequence of named stages so the high-level control flow stays readable;
 * each stage is implemented in its own helper below.
 */
void Thunderloop::runLoop()
{
    const auto interval = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / static_cast<double>(loop_hz_)));

    auto prev_iter_start_time = std::chrono::steady_clock::now();
    auto next_shot            = prev_iter_start_time;

    for (;;)
    {
        std::this_thread::sleep_until(next_shot);

        const auto iter_start_time      = std::chrono::steady_clock::now();
        const auto time_since_prev_iter = iter_start_time - prev_iter_start_time;
        const Duration delta_time       = Duration::fromSeconds(
                  std::chrono::duration<double>(time_since_prev_iter).count());

        FrameMarkStart(TracyConstants::THUNDERLOOP_FRAME_MARKER);

        robot_status_.clear_error_code();

        const std::optional<TbotsProto::Primitive> primitive =
            network_service_->poll(robot_status_, delta_time);

        if (primitive.has_value())
        {
            updateRobotLocalizer(primitive.value());
        }

        robot_localizer_->predict(primitive_executor_->getPrevCommandedVelocity(),
                                  delta_time);
        updateRobotLocalizer(robot_status_);

        const RobotState robot_state = robot_localizer_->getRobotState();
        primitive_executor_->updateRobotState(robot_state);
        sendRobotStateToPlotJuggler(robot_state);

        // Update the primitive after the robot state so that new trajectories start
        // from this tick's localizer estimate
        if (primitive.has_value())
        {
            primitive_executor_->updatePrimitive(primitive.value(), robot_status_);
        }

        imu_service_->poll(robot_status_);

        const TbotsProto::DirectControlPrimitive direct_control_primitive =
            primitive_executor_->stepPrimitive(robot_status_, delta_time);


#ifndef DISABLE_MOTOR_SERVICE
        motor_service_->poll(direct_control_primitive, robot_status_, delta_time);
#endif

#ifndef DISABLE_POWER_SERVICE
        power_service_->poll(direct_control_primitive, robot_status_);
#endif

        FrameMarkEnd(TracyConstants::THUNDERLOOP_FRAME_MARKER);

        const auto iter_end_time = std::chrono::steady_clock::now();
        const auto iter_duration = iter_end_time - iter_start_time;
        robot_status_.mutable_thunderloop_status()->set_iteration_time_ms(
            std::chrono::duration<double, std::milli>(iter_duration).count());

        prev_iter_start_time = iter_start_time;
        next_shot += interval;

        if (next_shot < iter_end_time)
        {
            LOG(WARNING) << "Thunderloop iteration overran its "
                         << std::chrono::duration<double, std::milli>(interval).count()
                         << " ms interval, resetting loop schedule";
            next_shot = iter_end_time;
        }
    }
}

void Thunderloop::updateRobotLocalizer(const TbotsProto::Primitive& primitive)
{
    if (primitive.has_move())
    {
        const Point position =
            createPoint(primitive.move().xy_traj_params().start_position());
        const Angle orientation =
            createAngle(primitive.move().w_traj_params().start_angle());
        const double seconds_since_received =
            network_service_->getSecondsSinceReturnedPrimitiveReceived();
        const double vision_age_s =
            estimateVisionAgeSeconds(primitive, seconds_since_received);
        robot_localizer_->update(
            RobotLocalizer::VisionData{position, orientation, vision_age_s});

        if (ENABLE_ROBOT_PLOTJUGGLER)
        {
            LOG(INFO) << "Total vision age: " << vision_age_s * 1000.0 << " ms"
                      << " (at send: " << primitive.vision_age_at_send_s() * 1000.0
                      << " ms, one-way: "
                      << primitive.estimated_one_way_latency_s() * 1000.0
                      << " ms, on robot: " << seconds_since_received * 1000.0 << " ms)";

            const std::string prefix =
                "robot_" + std::to_string(robot_status_.robot_id()) + "/raw/vision/";
            LOG(PLOTJUGGLER) << *createPlotJugglerValue({
                {prefix + "x", position.x()},
                {prefix + "y", position.y()},
                {prefix + "orientation", orientation.toRadians()},
            });
        }
    }
}

void Thunderloop::sendRobotStateToPlotJuggler(const RobotState& robot_state) const
{
    if (!ENABLE_ROBOT_PLOTJUGGLER)
    {
        return;
    }

    const std::string prefix =
        "robot_" + std::to_string(robot_status_.robot_id()) + "/localizer/";

    LOG(PLOTJUGGLER) << *createPlotJugglerValue({
        {prefix + "x", robot_state.position().x()},
        {prefix + "y", robot_state.position().y()},
        {prefix + "orientation", robot_state.orientation().toRadians()},
        {prefix + "v_x", robot_state.velocity().x()},
        {prefix + "v_y", robot_state.velocity().y()},
        {prefix + "angular_velocity", robot_state.angularVelocity().toRadians()},
    });
}

void Thunderloop::updateRobotLocalizer(const TbotsProto::RobotStatus& robot_status)
{
    const std::string prefix =
        "robot_" + std::to_string(robot_status.robot_id()) + "/raw/";

    // Separate update is okay because measurement model is linear
    if (robot_status.has_imu_status())
    {
        const AngularVelocity angular_velocity =
            createAngularVelocity(robot_status.imu_status().angular_velocity());
        robot_localizer_->update(RobotLocalizer::ImuData{angular_velocity});

        if (ENABLE_ROBOT_PLOTJUGGLER)
        {
            LOG(PLOTJUGGLER) << *createPlotJugglerValue({
                {prefix + "imu/angular_velocity", angular_velocity.toRadians()},
            });
        }
    }
    if (robot_status.has_motor_status())
    {
        const Vector velocity =
            createVector(robot_status.motor_status().local_velocity());
        const AngularVelocity angular_velocity =
            createAngularVelocity(robot_status.motor_status().angular_velocity());
        robot_localizer_->update(RobotLocalizer::MotorData{velocity, angular_velocity});

        if (ENABLE_ROBOT_PLOTJUGGLER)
        {
            LOG(PLOTJUGGLER) << *createPlotJugglerValue({
                {prefix + "motor/local_v_x", velocity.x()},
                {prefix + "motor/local_v_y", velocity.y()},
                {prefix + "motor/angular_velocity", angular_velocity.toRadians()},
            });
        }
    }
}
