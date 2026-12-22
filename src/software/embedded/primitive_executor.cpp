#include "software/embedded/primitive_executor.h"

#include <Tracy.hpp>

#include "proto/message_translation/tbots_geometry.h"
#include "proto/message_translation/tbots_protobuf.h"
#include "proto/primitive.pb.h"
#include "proto/primitive/primitive_msg_factory.h"
#include "proto/tbots_software_msgs.pb.h"
#include "proto/visualization.pb.h"
#include "shared/constants.h"
#include "software/embedded/robot_localizer/robot_localizer.h"
#include "software/geom/algorithms/distance.h"
#include "software/logger/logger.h"
#include "software/physics/velocity_conversion_util.h"

PrimitiveExecutor::PrimitiveExecutor(
    const robot_constants::RobotConstants& robot_constants, const RobotId robot_id)
    : robot_state_(), robot_constants_(robot_constants), robot_id_(robot_id)
{
}

void PrimitiveExecutor::updatePrimitive(const TbotsProto::Primitive& primitive_msg,
                                        TbotsProto::RobotStatus& robot_status)
{
    ZoneNamedN(_tracy_update_primitive, "Thunderloop: Update Primitive", true);

    const auto update_start = std::chrono::steady_clock::now();

    current_primitive_ = primitive_msg;

    if (current_primitive_.has_move())
    {
        // Start the trajectories from the robot state rather than the vision start
        // state in the primitive. The robot state already has that (delayed) vision
        // measurement fused in and is propagated to the current time, so it needs no
        // vision delay compensation. It is then predicted forward by the command
        // delay, since a command sent now only takes effect COMMAND_DELAY_S later:
        // trajectory time 0 is when the first command from it reaches the wheels.
        const Point predicted_position    = getPredictedPosition();
        const Angle predicted_orientation = getPredictedOrientation();

        TbotsProto::TrajectoryPathParams2D xy_traj_params =
            current_primitive_.move().xy_traj_params();
        *(xy_traj_params.mutable_start_position()) =
            *createPointProto(predicted_position);

        TbotsProto::TrajectoryParamsAngular1D w_traj_params =
            current_primitive_.move().w_traj_params();
        *(w_traj_params.mutable_start_angle()) =
            *createAngleProto(predicted_orientation);

        // Only replan the linear trajectory when the route actually changes (or the
        // robot has fallen far behind it), so a single trajectory plays out to
        // completion, including its deceleration, instead of being restarted every
        // primitive.
        const bool linear_route_changed =
            !trajectory_path_.has_value() || !last_xy_traj_params_.has_value() ||
            hasLinearRouteChanged(*last_xy_traj_params_, xy_traj_params);
        const bool linear_stalled =
            trajectory_path_.has_value() &&
            distance(trajectory_path_->getPosition(
                         time_since_linear_trajectory_creation_.toSeconds()),
                     predicted_position) > LINEAR_STALL_ERROR_MAX_METERS;

        // Once the trajectory has finished, its feedforward is zero and the PID effort
        // has decayed, so replan if the robot has drifted off the destination
        const bool linear_drifted_after_finish =
            trajectory_path_.has_value() &&
            time_since_linear_trajectory_creation_.toSeconds() >=
                trajectory_path_->getTotalTime() &&
            distance(predicted_position, createPoint(xy_traj_params.destination())) >
                LINEAR_DESTINATION_THRESHOLD_METERS;

        const bool linear_replan =
            linear_route_changed || linear_stalled || linear_drifted_after_finish;
        if (linear_replan)
        {
            LOG(INFO) << "Robot " << robot_id_ << " linear replan:"
                      << (linear_route_changed ? " route_changed" : "")
                      << (linear_stalled ? " stalled" : "")
                      << (linear_drifted_after_finish ? " drifted_after_finish" : "")
                      << " (t=" << time_since_linear_trajectory_creation_.toSeconds()
                      << " s)";
            trajectory_path_ = createTrajectoryPathFromParams(
                xy_traj_params, robot_state_.velocity(), robot_constants_);
            last_xy_traj_params_ = xy_traj_params;
            position_controller_.reset();
            time_since_linear_trajectory_creation_ = Duration::fromSeconds(0);
        }

        // Only replan the angular trajectory when the target heading actually changes
        // (or the robot has fallen far behind it), so a single trajectory plays out
        // to completion, including its deceleration, instead of being restarted
        // every primitive.
        const Angle final_angle = createAngle(w_traj_params.final_angle());
        const bool angular_target_changed =
            !angular_trajectory_.has_value() ||
            angular_trajectory_->getDestination().minDiff(final_angle) >
                Angle::fromDegrees(ANGULAR_DESTINATION_THRESHOLD_DEGREES);
        const bool angular_stalled =
            angular_trajectory_.has_value() &&
            angular_trajectory_
                    ->getPosition(time_since_angular_trajectory_creation_.toSeconds())
                    .minDiff(predicted_orientation) >
                Angle::fromDegrees(ANGULAR_STALL_ERROR_MAX_DEGREES);

        // Once the trajectory has finished, its feedforward is zero and the PID effort
        // has decayed, so replan if the heading has drifted off the target
        const bool angular_drifted_after_finish =
            angular_trajectory_.has_value() &&
            time_since_angular_trajectory_creation_.toSeconds() >=
                angular_trajectory_->getTotalTime() &&
            predicted_orientation.minDiff(final_angle) >
                Angle::fromDegrees(ANGULAR_DESTINATION_THRESHOLD_DEGREES);

        const bool angular_replan =
            angular_target_changed || angular_stalled || angular_drifted_after_finish;
        if (angular_replan)
        {
            LOG(INFO) << "Robot " << robot_id_ << " angular replan:"
                      << (angular_target_changed ? " target_changed" : "")
                      << (angular_stalled ? " stalled" : "")
                      << (angular_drifted_after_finish ? " drifted_after_finish" : "")
                      << " (t=" << time_since_angular_trajectory_creation_.toSeconds()
                      << " s)";
            angular_trajectory_ = createAngularTrajectoryFromParams(
                w_traj_params, robot_state_.angularVelocity(), robot_constants_);
            orientation_controller_.reset();
            time_since_angular_trajectory_creation_ = Duration::fromSeconds(0);
        }

        if (ENABLE_ROBOT_PLOTJUGGLER)
        {
            // 1 on the primitive that caused a replan, 0 otherwise, per reason
            const std::string prefix =
                "robot_" + std::to_string(robot_id_) + "/replan/";
            LOG(PLOTJUGGLER) << *createPlotJugglerValue({
                {prefix + "linear", linear_replan ? 1.0 : 0.0},
                {prefix + "linear_route_changed", linear_route_changed ? 1.0 : 0.0},
                {prefix + "linear_stalled", linear_stalled ? 1.0 : 0.0},
                {prefix + "linear_drifted_after_finish",
                 linear_drifted_after_finish ? 1.0 : 0.0},
                {prefix + "angular", angular_replan ? 1.0 : 0.0},
                {prefix + "angular_target_changed", angular_target_changed ? 1.0 : 0.0},
                {prefix + "angular_stalled", angular_stalled ? 1.0 : 0.0},
                {prefix + "angular_drifted_after_finish",
                 angular_drifted_after_finish ? 1.0 : 0.0},
            });
        }
    }
    else
    {
        // Force fresh trajectories when the next Move primitive arrives
        trajectory_path_.reset();
        last_xy_traj_params_.reset();
        angular_trajectory_.reset();
    }

    const auto update_end = std::chrono::steady_clock::now();
    using Millis          = std::chrono::duration<double, std::milli>;
    const Millis update_time =
        std::chrono::duration_cast<Millis>(update_end - update_start);

    robot_status.mutable_thunderloop_status()->set_primitive_executor_update_time_ms(
        update_time.count());
}

bool PrimitiveExecutor::hasLinearRouteChanged(
    const TbotsProto::TrajectoryPathParams2D& old_params,
    const TbotsProto::TrajectoryPathParams2D& new_params)
{
    if (old_params.max_speed_mode() != new_params.max_speed_mode() ||
        old_params.sub_destinations_size() != new_params.sub_destinations_size())
    {
        return true;
    }

    if (distance(createPoint(old_params.destination()),
                 createPoint(new_params.destination())) >
        LINEAR_DESTINATION_THRESHOLD_METERS)
    {
        return true;
    }

    // Sub-destinations change when the path planner re-routes (e.g. around an
    // obstacle) even if the final destination stays put
    for (int i = 0; i < new_params.sub_destinations_size(); ++i)
    {
        if (distance(createPoint(old_params.sub_destinations(i).sub_destination()),
                     createPoint(new_params.sub_destinations(i).sub_destination())) >
            LINEAR_DESTINATION_THRESHOLD_METERS)
        {
            return true;
        }
    }

    return false;
}

Point PrimitiveExecutor::getPredictedPosition() const
{
    return robot_state_.position() + robot_state_.velocity() * COMMAND_DELAY_S;
}

Angle PrimitiveExecutor::getPredictedOrientation() const
{
    return robot_state_.orientation() + robot_state_.angularVelocity() * COMMAND_DELAY_S;
}

void PrimitiveExecutor::updateRobotState(const RobotState& robot_state)
{
    robot_state_ = robot_state;
}

Vector PrimitiveExecutor::getPrevCommandedVelocity() const
{
    return prev_target_global_velocity_;
}

Vector PrimitiveExecutor::stepTargetLinearVelocity(const Duration& delta_time)
{
    Vector target_v_global =
        position_controller_.step(getPredictedPosition(), *trajectory_path_,
                                  time_since_linear_trajectory_creation_, delta_time);

    // make sure robot doesn't go faster than max speed (speed is frame-invariant)
    target_v_global = target_v_global.normalize(
        std::min(target_v_global.length(),
                 static_cast<double>(robot_constants_.robot_max_speed_m_per_s)));

    const Vector velocity_delta = target_v_global - prev_target_global_velocity_;
    const double max_velocity_delta =
        robot_constants_.robot_max_acceleration_m_per_s_2 * delta_time.toSeconds();
    if (velocity_delta.length() > max_velocity_delta)
    {
        target_v_global =
            prev_target_global_velocity_ + velocity_delta.normalize(max_velocity_delta);
    }
    prev_target_global_velocity_ = target_v_global;

    // Rotate into the robot frame at the heading the robot will have when this
    // command takes effect
    return globalToLocalVelocity(target_v_global, getPredictedOrientation());
}

AngularVelocity PrimitiveExecutor::stepTargetAngularVelocity(const Duration& delta_time)
{
    auto target_w =
        orientation_controller_.step(getPredictedOrientation(), *angular_trajectory_,
                                     time_since_angular_trajectory_creation_, delta_time);

    // make sure robot doesn't rotate faster than max angular speed
    const double max_speed = robot_constants_.robot_max_ang_speed_rad_per_s;
    const double clamped_w = std::clamp(target_w.toRadians(), -max_speed, max_speed);
    target_w               = AngularVelocity::fromRadians(clamped_w);

    const double max_angular_velocity_delta =
        robot_constants_.robot_max_ang_acceleration_rad_per_s_2 * delta_time.toSeconds();
    const double angular_velocity_delta =
        std::clamp((target_w - prev_target_angular_velocity_).toRadians(),
                   -max_angular_velocity_delta, max_angular_velocity_delta);
    target_w = prev_target_angular_velocity_ +
               AngularVelocity::fromRadians(angular_velocity_delta);
    prev_target_angular_velocity_ = target_w;
    return target_w;
}


TbotsProto::DirectControlPrimitive PrimitiveExecutor::stepPrimitive(
    TbotsProto::RobotStatus& robot_status, const Duration& delta_time)
{
    ZoneNamedN(_tracy_step_primitive, "Thunderloop: Step Primitive", true);

    const auto step_start = std::chrono::steady_clock::now();

    TbotsProto::PrimitiveExecutorStatus& prim_exec_status =
        *(robot_status.mutable_primitive_executor_status());

    time_since_linear_trajectory_creation_ += delta_time;
    time_since_angular_trajectory_creation_ += delta_time;
    prim_exec_status.set_running_primitive(true);

    TbotsProto::DirectControlPrimitive output;

    switch (current_primitive_.primitive_case())
    {
        case TbotsProto::Primitive::kStop:
        {
            auto prim = createDirectControlPrimitive(Vector(), AngularVelocity(), 0.0,
                                                     TbotsProto::AutoChipOrKick());
            output    = prim->direct_control();
            prim_exec_status.set_running_primitive(false);
            setPrevCommandedVelocity(Vector(), AngularVelocity());
            break;
        }
        case TbotsProto::Primitive::kDirectControl:
        {
            const auto& motor_control =
                current_primitive_.direct_control().motor_control();
            if (motor_control.has_direct_velocity_control())
            {
                setPrevCommandedVelocity(
                    createVector(motor_control.direct_velocity_control().velocity()),
                    createAngularVelocity(
                        motor_control.direct_velocity_control().angular_velocity()));
            }
            else
            {
                setPrevCommandedVelocity(Vector(), AngularVelocity());
            }
            output = current_primitive_.direct_control();
            break;
        }
        case TbotsProto::Primitive::kMove:
        {
            if (!trajectory_path_.has_value() || !angular_trajectory_.has_value())
            {
                auto prim = createDirectControlPrimitive(Vector(), AngularVelocity(), 0.0,
                                                         TbotsProto::AutoChipOrKick());
                output    = prim->direct_control();
                LOG(INFO)
                    << "Not moving because trajectory_path_ or angular_trajectory_ is not set";
                setPrevCommandedVelocity(Vector(), AngularVelocity());
                break;
            }

            const Vector local_velocity = stepTargetLinearVelocity(delta_time);
            const AngularVelocity angular_velocity =
                stepTargetAngularVelocity(delta_time);

            if (ENABLE_ROBOT_PLOTJUGGLER)
            {
                // Global frame, so it overlays directly on localizer/v_x, v_y
                const std::string prefix =
                    "robot_" + std::to_string(robot_id_) + "/target/";
                const double t_lin = time_since_linear_trajectory_creation_.toSeconds();
                const double t_ang =
                    time_since_angular_trajectory_creation_.toSeconds();
                const Vector ref_v  = trajectory_path_->getVelocity(t_lin);
                const Point ref_pos = trajectory_path_->getPosition(t_lin);
                const Angle traj_heading = angular_trajectory_->getPosition(t_ang);
                const Angle final_heading =
                    createAngle(current_primitive_.move().w_traj_params().final_angle());
                LOG(PLOTJUGGLER) << *createPlotJugglerValue({
                    {prefix + "v_x", prev_target_global_velocity_.x()},
                    {prefix + "v_y", prev_target_global_velocity_.y()},
                    {prefix + "local_v_x", local_velocity.x()},
                    {prefix + "local_v_y", local_velocity.y()},
                    {prefix + "angular_velocity", angular_velocity.toRadians()},
                    {prefix + "traj_v_x", ref_v.x()},
                    {prefix + "traj_v_y", ref_v.y()},
                    {prefix + "traj_x", ref_pos.x()},
                    {prefix + "traj_y", ref_pos.y()},
                    {prefix + "traj_angular_velocity",
                     angular_trajectory_->getVelocity(t_ang).toRadians()},
                    // Heading diagnostics: what heading the robot is being told to
                    // hold, not just how well it follows the commanded rate
                    {prefix + "heading", robot_state_.orientation().toRadians()},
                    {prefix + "traj_heading", traj_heading.clamp().toRadians()},
                    {prefix + "final_heading", final_heading.clamp().toRadians()},
                    {prefix + "heading_error",
                     (traj_heading - robot_state_.orientation()).clamp().toRadians()},
                    {prefix + "heading_to_final",
                     (final_heading - robot_state_.orientation()).clamp().toRadians()},
                });
            }

            auto prim = createDirectControlPrimitive(
                local_velocity, angular_velocity,
                convertDribblerModeToDribblerSpeed(
                    current_primitive_.move().dribbler_mode(), robot_constants_),
                current_primitive_.move().auto_chip_or_kick());

            output = prim->direct_control();
            break;
        }
        case TbotsProto::Primitive::PRIMITIVE_NOT_SET:
        {
            // TODO (#2283) Once we can add/remove robots, this log should
            // be re-enabled. Right now it just gets spammed because we command
            // 6 robots for Div B when there are 11 on the field.
            //
            // LOG(DEBUG) << "No primitive set!";
            break;
        }
        default:
        {
            prim_exec_status.set_running_primitive(false);
            setPrevCommandedVelocity(Vector(), AngularVelocity());
            output = TbotsProto::DirectControlPrimitive();
            break;
        }
    }

    robot_status.set_last_handled_primitive_seq_num(current_primitive_.sequence_number());

    const auto step_end    = std::chrono::steady_clock::now();
    using Millis           = std::chrono::duration<double, std::milli>;
    const Millis step_time = std::chrono::duration_cast<Millis>(step_end - step_start);

    robot_status.mutable_thunderloop_status()->set_primitive_executor_step_time_ms(
        step_time.count());

    return output;
}

void PrimitiveExecutor::setPrevCommandedVelocity(const Vector& local_velocity,
                                                 const AngularVelocity& angular_velocity)
{
    prev_target_global_velocity_ =
        localToGlobalVelocity(local_velocity, robot_state_.orientation());
    prev_target_angular_velocity_ = angular_velocity;
}

