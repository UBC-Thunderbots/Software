#include "software/embedded/primitive_executor.h"

#include <Tracy.hpp>
#include <algorithm>

#include "proto/message_translation/tbots_geometry.h"
#include "proto/message_translation/tbots_protobuf.h"
#include "proto/primitive.pb.h"
#include "proto/primitive/primitive_msg_factory.h"
#include "proto/tbots_software_msgs.pb.h"
#include "proto/visualization.pb.h"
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
        // Let the current trajectories play out unless they no longer fit. New ones
        // start from the localizer's estimate, which is newer than the primitive's.
        auto& xy_traj_params =
            *current_primitive_.mutable_move()->mutable_xy_traj_params();
        if (shouldReplanLinearTrajectory(xy_traj_params))
        {
            *xy_traj_params.mutable_start_position() =
                *createPointProto(robot_state_.position());
            trajectory_path_ = createTrajectoryPathFromParams(
                xy_traj_params, robot_state_.velocity(), robot_constants_);
            planned_xy_traj_params_ = xy_traj_params;
            position_controller_.reset();
            time_since_linear_trajectory_creation_ = Duration::fromSeconds(0);
        }

        auto& w_traj_params = *current_primitive_.mutable_move()->mutable_w_traj_params();
        if (shouldReplanAngularTrajectory(createAngle(w_traj_params.final_angle())))
        {
            *w_traj_params.mutable_start_angle() =
                *createAngleProto(robot_state_.orientation());
            angular_trajectory_ = createAngularTrajectoryFromParams(
                w_traj_params, robot_state_.angularVelocity(), robot_constants_);
            orientation_controller_.reset();
            time_since_angular_trajectory_creation_ = Duration::fromSeconds(0);
        }
    }
    else
    {
        // Force a replan on the next move primitive
        trajectory_path_.reset();
        angular_trajectory_.reset();
    }

    const auto update_end = std::chrono::steady_clock::now();
    using Millis          = std::chrono::duration<double, std::milli>;
    const Millis update_time =
        std::chrono::duration_cast<Millis>(update_end - update_start);

    robot_status.mutable_thunderloop_status()->set_primitive_executor_update_time_ms(
        update_time.count());
}

bool PrimitiveExecutor::shouldReplanLinearTrajectory(
    const TbotsProto::TrajectoryPathParams2D& params) const
{
    if (!trajectory_path_.has_value() ||
        params.max_speed_mode() != planned_xy_traj_params_.max_speed_mode())
    {
        return true;
    }

    const auto is_same_point = [](const TbotsProto::Point& a, const TbotsProto::Point& b)
    {
        return distance(createPoint(a), createPoint(b)) <=
               LINEAR_DESTINATION_THRESHOLD_METERS;
    };
    const auto& planned_subs = planned_xy_traj_params_.sub_destinations();
    const auto& new_subs     = params.sub_destinations();
    if (!is_same_point(planned_xy_traj_params_.destination(), params.destination()) ||
        !std::equal(planned_subs.begin(), planned_subs.end(), new_subs.begin(),
                    new_subs.end(),
                    [&](const auto& a, const auto& b)
                    { return is_same_point(a.sub_destination(), b.sub_destination()); }))
    {
        return true;
    }

    // Allow some tracking error while moving, but little once the trajectory is done
    const double elapsed_time_s = time_since_linear_trajectory_creation_.toSeconds();
    const double max_error_m    = elapsed_time_s < trajectory_path_->getTotalTime()
                                      ? LINEAR_TRACKING_ERROR_MAX_METERS
                                      : LINEAR_DESTINATION_THRESHOLD_METERS;
    return distance(trajectory_path_->getPosition(elapsed_time_s),
                    robot_state_.position()) > max_error_m;
}

bool PrimitiveExecutor::shouldReplanAngularTrajectory(const Angle& final_angle) const
{
    if (!angular_trajectory_.has_value() ||
        angular_trajectory_->getDestination().minDiff(final_angle).toDegrees() >
            ANGULAR_DESTINATION_THRESHOLD_DEGREES)
    {
        return true;
    }

    const double elapsed_time_s = time_since_angular_trajectory_creation_.toSeconds();
    const double max_error_deg  = elapsed_time_s < angular_trajectory_->getTotalTime()
                                      ? ANGULAR_TRACKING_ERROR_MAX_DEGREES
                                      : ANGULAR_DESTINATION_THRESHOLD_DEGREES;
    return angular_trajectory_->getPosition(elapsed_time_s)
               .minDiff(robot_state_.orientation())
               .toDegrees() > max_error_deg;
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
        position_controller_.step(robot_state_.position(), *trajectory_path_,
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

    return globalToLocalVelocity(target_v_global, robot_state_.orientation());
}

AngularVelocity PrimitiveExecutor::stepTargetAngularVelocity(const Duration& delta_time)
{
    auto target_w =
        orientation_controller_.step(robot_state_.orientation(), *angular_trajectory_,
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
    target_w                      = prev_target_angular_velocity_ +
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

            // For debugging:
            // sendLinearMotionToPlotJuggler(local_velocity);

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

void PrimitiveExecutor::sendLinearMotionToPlotJuggler(
    const Vector& target_local_velocity) const
{
    const std::string robot_prefix = "robot_" + std::to_string(robot_id_);

    LOG(PLOTJUGGLER) << *createPlotJugglerValue(
        {{robot_prefix + "/x", robot_state_.position().x()},
         {robot_prefix + "/y", robot_state_.position().y()},
         {robot_prefix + "/v_x", robot_state_.velocity().x()},
         {robot_prefix + "/v_y", robot_state_.velocity().y()},
         {robot_prefix + "/target_v_x", target_local_velocity.x()},
         {robot_prefix + "/target_v_y", target_local_velocity.y()}});
}
