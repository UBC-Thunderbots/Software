#include "software/embedded/services/motor.h"

#include <Tracy.hpp>
#include <cmath>

#include "proto/message_translation/tbots_protobuf.h"
#include "proto/tbots_software_msgs.pb.h"
#include "shared/constants.h"
#include "software/embedded/motor_controller/stspin_motor_controller.h"
#include "software/logger/logger.h"

MotorService::MotorService(const robot_constants::RobotConstants& robot_constants)
    : robot_constants_(robot_constants),
      motor_controller_(std::make_unique<StSpinMotorController>(robot_constants)),
      euclidean_to_four_wheel_(robot_constants),
      dribbler_target_rpm_(0),
      drive_motor_mps_per_rpm_(2 * M_PI * robot_constants.wheel_radius_meters / 60),
      num_tracked_motor_resets_(0)
{
}

void MotorService::poll(const TbotsProto::DirectControlPrimitive& primitive,
                        TbotsProto::RobotStatus& robot_status,
                        const Duration& time_elapsed_since_last_poll)
{
    ZoneNamedN(_tracy_motor_service_poll, "Thunderloop: Poll MotorService", true);

    const auto poll_start = std::chrono::steady_clock::now();

    resetMotorsIfNeeded();

    const auto [current_wheel_velocities, dribbler_rpm] = driveMotors();

    checkForMotorRunaway(current_wheel_velocities);

    updateTargetVelocities(primitive, time_elapsed_since_last_poll.toSeconds());

    updateMotorStatus(robot_status, current_wheel_velocities, dribbler_rpm);

    const auto poll_end    = std::chrono::steady_clock::now();
    using Millis           = std::chrono::duration<double, std::milli>;
    const Millis poll_time = std::chrono::duration_cast<Millis>(poll_end - poll_start);

    robot_status.mutable_thunderloop_status()->set_motor_service_poll_time_ms(
        poll_time.count());
}

void MotorService::setup()
{
    prev_wheel_velocities_   = WheelSpace_t::Zero();
    target_wheel_velocities_ = WheelSpace_t::Zero();
    dribbler_target_rpm_     = 0;
    motor_controller_->setup();
}

void MotorService::reset()
{
    motor_controller_->reset();
}

void MotorService::resetMotorsIfNeeded()
{
    if (anyMotorRequiresReset())
    {
        LOG(INFO) << "Resetting motors due to fault indicators requiring reset";
        trackMotorReset();
        setup();
    }
}

std::pair<WheelSpace_t, double> MotorService::driveMotors()
{
    const Eigen::Vector4<int> target_wheel_rpms =
        (target_wheel_velocities_ / drive_motor_mps_per_rpm_).cast<int>();

    const Eigen::Vector4<int> current_wheel_rpms = {
        motor_controller_->readThenWriteVelocity(
            MotorIndex::FRONT_RIGHT, target_wheel_rpms[FRONT_RIGHT_WHEEL_SPACE_INDEX]),
        motor_controller_->readThenWriteVelocity(
            MotorIndex::FRONT_LEFT, target_wheel_rpms[FRONT_LEFT_WHEEL_SPACE_INDEX]),
        motor_controller_->readThenWriteVelocity(
            MotorIndex::BACK_LEFT, target_wheel_rpms[BACK_LEFT_WHEEL_SPACE_INDEX]),
        motor_controller_->readThenWriteVelocity(
            MotorIndex::BACK_RIGHT, target_wheel_rpms[BACK_RIGHT_WHEEL_SPACE_INDEX]),
    };

    const double dribbler_rpm = motor_controller_->readThenWriteVelocity(
        MotorIndex::DRIBBLER, dribbler_target_rpm_);

    const WheelSpace_t current_wheel_velocities =
        current_wheel_rpms.cast<double>() * drive_motor_mps_per_rpm_;

    return {current_wheel_velocities, dribbler_rpm};
}

void MotorService::checkForMotorRunaway(const WheelSpace_t& current_wheel_velocities)
{
    if (std::abs(current_wheel_velocities[FRONT_RIGHT_WHEEL_SPACE_INDEX] -
                 prev_wheel_velocities_[FRONT_RIGHT_WHEEL_SPACE_INDEX]) >
        RUNAWAY_PROTECTION_THRESHOLD_MPS)
    {
        motor_controller_->immediatelyDisable();
        LOG(FATAL) << "Front right motor runaway";
    }
    else if (std::abs(current_wheel_velocities[FRONT_LEFT_WHEEL_SPACE_INDEX] -
                      prev_wheel_velocities_[FRONT_LEFT_WHEEL_SPACE_INDEX]) >
             RUNAWAY_PROTECTION_THRESHOLD_MPS)
    {
        motor_controller_->immediatelyDisable();
        LOG(FATAL) << "Front left motor runaway";
    }
    else if (std::abs(current_wheel_velocities[BACK_LEFT_WHEEL_SPACE_INDEX] -
                      prev_wheel_velocities_[BACK_LEFT_WHEEL_SPACE_INDEX]) >
             RUNAWAY_PROTECTION_THRESHOLD_MPS)
    {
        motor_controller_->immediatelyDisable();
        LOG(FATAL) << "Back left motor runaway";
    }
    else if (std::abs(current_wheel_velocities[BACK_RIGHT_WHEEL_SPACE_INDEX] -
                      prev_wheel_velocities_[BACK_RIGHT_WHEEL_SPACE_INDEX]) >
             RUNAWAY_PROTECTION_THRESHOLD_MPS)
    {
        motor_controller_->immediatelyDisable();
        LOG(FATAL) << "Back right motor runaway";
    }
}

void MotorService::updateTargetVelocities(
    const TbotsProto::DirectControlPrimitive& primitive,
    const double time_elapsed_since_last_poll_s)
{
    const TbotsProto::MotorControl& motor_control = primitive.motor_control();

    // Get target wheel velocities from the primitive
    if (motor_control.has_direct_per_wheel_control())
    {
        const auto& direct_per_wheel = motor_control.direct_per_wheel_control();

        target_wheel_velocities_ = {
            direct_per_wheel.front_right_wheel_velocity(),
            direct_per_wheel.front_left_wheel_velocity(),
            direct_per_wheel.back_left_wheel_velocity(),
            direct_per_wheel.back_right_wheel_velocity(),
        };
    }
    else if (motor_control.has_direct_velocity_control())
    {
        const auto& direct_velocity = motor_control.direct_velocity_control();

        EuclideanSpace_t target_euclidean_velocity = {
            direct_velocity.velocity().x_component_meters(),
            direct_velocity.velocity().y_component_meters(),
            direct_velocity.angular_velocity().radians_per_second()};

        const double vx    = target_euclidean_velocity[0];
        const double vy    = target_euclidean_velocity[1];
        const double speed = std::hypot(vx, vy);

        // Compensate for the robot over-delivering forward/backward motion on diagonals
        // (see RobotConstants::diagonal_forward_reduction). |sin(2θ)| is 0 on the axes
        // and 1 at 45/135/225/315 degrees.
        if (speed > 1e-3)
        {
            const double diagonal_fraction = 2.0 * std::abs(vx * vy) / (speed * speed);
            target_euclidean_velocity[0] *=
                1.0 - robot_constants_.diagonal_forward_reduction * diagonal_fraction;
        }

        target_wheel_velocities_ =
            euclidean_to_four_wheel_.getWheelVelocity(target_euclidean_velocity);

        // Compensate for the front wheels under-delivering sideways motion relative to
        // the back wheels (see RobotConstants::front_wheel_sideways_gain)
        if (speed > 1e-3)
        {
            const double front_scale =
                1.0 + robot_constants_.front_wheel_sideways_gain * std::abs(vy) / speed;
            target_wheel_velocities_[FRONT_RIGHT_WHEEL_SPACE_INDEX] *= front_scale;
            target_wheel_velocities_[FRONT_LEFT_WHEEL_SPACE_INDEX] *= front_scale;
        }
    }

    // Ramp the target velocities to keep acceleration compared to current velocities
    // within safe bounds
    target_wheel_velocities_ = euclidean_to_four_wheel_.rampWheelVelocity(
        prev_wheel_velocities_, target_wheel_velocities_, time_elapsed_since_last_poll_s);

    prev_wheel_velocities_ = target_wheel_velocities_;

    // Get target dribbler rpm from the primitive
    int target_dribbler_rpm;
    if (motor_control.drive_control_case() ==
        TbotsProto::MotorControl::DriveControlCase::DRIVE_CONTROL_NOT_SET)
    {
        target_dribbler_rpm = 0;
    }
    else
    {
        target_dribbler_rpm = motor_control.dribbler_speed_rpm();
    }

    // Ramp the dribbler velocity, clamping the max acceleration
    int max_dribbler_delta_rpm = static_cast<int>(
        DRIBBLER_ACCELERATION_THRESHOLD_RPM_PER_S_2 * time_elapsed_since_last_poll_s);
    int delta_rpm = std::clamp(target_dribbler_rpm - dribbler_target_rpm_,
                               -max_dribbler_delta_rpm, max_dribbler_delta_rpm);
    dribbler_target_rpm_ += delta_rpm;

    // Clamp to the max rpm
    int max_dribbler_rpm = std::abs(robot_constants_.max_force_dribbler_speed_rpm);
    dribbler_target_rpm_ =
        std::clamp(dribbler_target_rpm_, -max_dribbler_rpm, max_dribbler_rpm);
}

void MotorService::updateMotorStatus(TbotsProto::RobotStatus& robot_status,
                                     const WheelSpace_t& current_wheel_velocities,
                                     const double dribbler_rpm)
{
    TbotsProto::MotorStatus motor_status;

    // Populate motor faults and current velocities
    for (const MotorIndex motor : reflective_enum::values<MotorIndex>())
    {
        const MotorFaultIndicator& motor_faults = motor_controller_->checkFaults(motor);

        if (motor != MotorIndex::DRIBBLER)
        {
            TbotsProto::DriveUnit drive_status;
            drive_status.set_enabled(motor_faults.drive_enabled);

            for (const TbotsProto::MotorFault& fault : motor_faults.faults)
            {
                drive_status.add_motor_faults(fault);
            }

            if (motor == MotorIndex::FRONT_LEFT)
            {
                *(motor_status.mutable_front_left()) = drive_status;
            }
            if (motor == MotorIndex::FRONT_RIGHT)
            {
                *(motor_status.mutable_front_right()) = drive_status;
            }
            if (motor == MotorIndex::BACK_LEFT)
            {
                *(motor_status.mutable_back_left()) = drive_status;
            }
            if (motor == MotorIndex::BACK_RIGHT)
            {
                *(motor_status.mutable_back_right()) = drive_status;
            }
        }
        else
        {
            TbotsProto::DribblerStatus dribbler_status;
            dribbler_status.set_dribbler_rpm(static_cast<float>(dribbler_rpm));
            dribbler_status.set_enabled(motor_faults.drive_enabled);

            for (const TbotsProto::MotorFault& fault : motor_faults.faults)
            {
                dribbler_status.add_motor_faults(fault);
            }

            *(motor_status.mutable_dribbler()) = dribbler_status;
        }
    }

    motor_status.mutable_front_left()->set_wheel_velocity(
        static_cast<float>(current_wheel_velocities[FRONT_LEFT_WHEEL_SPACE_INDEX]));
    motor_status.mutable_front_right()->set_wheel_velocity(
        static_cast<float>(current_wheel_velocities[FRONT_RIGHT_WHEEL_SPACE_INDEX]));
    motor_status.mutable_back_left()->set_wheel_velocity(
        static_cast<float>(current_wheel_velocities[BACK_LEFT_WHEEL_SPACE_INDEX]));
    motor_status.mutable_back_right()->set_wheel_velocity(
        static_cast<float>(current_wheel_velocities[BACK_RIGHT_WHEEL_SPACE_INDEX]));

    // Log the commanded wheel speeds directly. The STSpin speed/speed_ref series
    // are feedback from the motor driver; these are the values before the driver.
    if (ENABLE_ROBOT_PLOTJUGGLER)
    {
        LOG(PLOTJUGGLER) << *createPlotJugglerValue({
            {"motor/target/fr",
             static_cast<double>(
                 target_wheel_velocities_[FRONT_RIGHT_WHEEL_SPACE_INDEX])},
            {"motor/target/fl",
             static_cast<double>(
                 target_wheel_velocities_[FRONT_LEFT_WHEEL_SPACE_INDEX])},
            {"motor/target/bl",
             static_cast<double>(
                 target_wheel_velocities_[BACK_LEFT_WHEEL_SPACE_INDEX])},
            {"motor/target/br",
             static_cast<double>(
                 target_wheel_velocities_[BACK_RIGHT_WHEEL_SPACE_INDEX])},
        });
    }

    // Convert to Euclidean velocity
    const EuclideanSpace_t current_euclidean_velocity =
        euclidean_to_four_wheel_.getEuclideanVelocity(current_wheel_velocities);

    motor_status.mutable_local_velocity()->set_x_component_meters(
        current_euclidean_velocity[0]);
    motor_status.mutable_local_velocity()->set_y_component_meters(
        current_euclidean_velocity[1]);
    motor_status.mutable_angular_velocity()->set_radians_per_second(
        current_euclidean_velocity[2]);

    const EuclideanSpace_t target_euclidean_velocity =
        euclidean_to_four_wheel_.getEuclideanVelocity(target_wheel_velocities_);

    motor_status.mutable_target_local_velocity()->set_x_component_meters(
        target_euclidean_velocity[0]);
    motor_status.mutable_target_local_velocity()->set_y_component_meters(
        target_euclidean_velocity[1]);
    motor_status.mutable_target_angular_velocity()->set_radians_per_second(
        target_euclidean_velocity[2]);

    motor_status.mutable_dribbler()->set_dribbler_rpm(
        static_cast<float>(dribbler_target_rpm_));

    *(robot_status.mutable_motor_status()) = motor_status;
}

void MotorService::trackMotorReset()
{
    const auto now = std::chrono::steady_clock::now();

    if (num_tracked_motor_resets_ == 0)
    {
        tracked_motor_reset_start_time_ = now;
        num_tracked_motor_resets_       = 1;
        return;
    }

    const auto elapsed_s = std::chrono::duration_cast<std::chrono::seconds>(
                               now - tracked_motor_reset_start_time_)
                               .count();

    if (elapsed_s < MOTOR_RESET_TIME_THRESHOLD_S)
    {
        num_tracked_motor_resets_++;
    }
    else
    {
        tracked_motor_reset_start_time_ = now;
        num_tracked_motor_resets_       = 1;
    }

    if (num_tracked_motor_resets_ > MOTOR_RESET_THRESHOLD_COUNT)
    {
        LOG(FATAL) << "Motors reset too frequently (" << num_tracked_motor_resets_
                   << " times in " << elapsed_s
                   << " seconds). Thunderloop crashing for safety.";
    }
}

bool MotorService::anyMotorRequiresReset() const
{
    return std::any_of(reflective_enum::values<MotorIndex>().begin(),
                       reflective_enum::values<MotorIndex>().end(),
                       [&](const MotorIndex motor)
                       { return motor_controller_->checkFaults(motor).requiresReset(); });
}
