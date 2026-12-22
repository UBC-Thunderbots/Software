#pragma once

#include "proto/primitive.pb.h"
#include "proto/robot_status_msg.pb.h"
#include "software/ai/navigator/trajectory/bang_bang_trajectory_1d_angular.h"
#include "software/ai/navigator/trajectory/trajectory_path.h"
#include "software/embedded/motion_control/orientation_controller.h"
#include "software/embedded/motion_control/position_controller.h"
#include "software/geom/vector.h"
#include "software/time/duration.h"
#include "software/world/robot_state.h"

/**
 * "Executes" primitives, turning them into the direct control commands that
 * drive the robot's motors and actuate the kicker/chipper.
 *
 * For a MovePrimitive, "execution" is done by planning a trajectory to the destination
 * and, on each step, tracking that trajectory to compute the target velocities.
 */
class PrimitiveExecutor
{
   public:
    /**
     * Constructs a new PrimitiveExecutor.
     *
     * @param robot_constants The constants for the robot using this primitive executor
     * @param robot_id The ID of the robot using this primitive executor
     */
    explicit PrimitiveExecutor(const robot_constants::RobotConstants& robot_constants,
                               RobotId robot_id);

    /**
     * Starts executing a new primitive.
     *
     * For a Move primitive, this plans the trajectory the robot will follow to
     * reach its destination.
     *
     * @param primitive_msg The primitive to execute
     * @param robot_status The robot status to update
     */
    void updatePrimitive(const TbotsProto::Primitive& primitive_msg,
                         TbotsProto::RobotStatus& robot_status);

    /**
     * Updates the primitive executor with the current state of the robot.
     *
     * @param robot_state The current state of the robot
     */
    void updateRobotState(const RobotState& robot_state);

    /**
     * Advances the current primitive's execution by one step and returns the direct
     * control command to drive the motors.
     *
     * For a Move primitive, this tracks the planned trajectory against the latest robot
     * state estimate to compute the target velocities. A Stop primitive produces zero
     * velocities, and a DirectControl primitive is passed through unchanged.
     *
     * @param robot_status RobotStatus message to modify with the current primitive
     *                     executor status
     * @param delta_time The elapsed time since the last primitive step
     *
     * @return The direct control command to send to the motors
     */
    TbotsProto::DirectControlPrimitive stepPrimitive(
        TbotsProto::RobotStatus& robot_status, const Duration& delta_time);

    /**
     * Gets the global-frame velocity commanded on the last call to stepPrimitive.
     *
     * @return The global-frame velocity commanded on the last step
     */
    Vector getPrevCommandedVelocity() const;

   private:
    /**
     * Whether the current linear trajectory should be replaced: there is none, the
     * route or speed mode changed, or the robot is too far from where the trajectory
     * says it should be.
     *
     * @param params The trajectory params of the newest primitive
     *
     * @return true if the linear trajectory should be replanned
     */
    bool shouldReplanLinearTrajectory(
        const TbotsProto::TrajectoryPathParams2D& params) const;

    /**
     * Whether the current angular trajectory should be replaced: there is none, the
     * target changed, or the robot is too far from where the trajectory says it should
     * be.
     *
     * @param final_angle The target orientation of the newest primitive
     *
     * @return true if the angular trajectory should be replanned
     */
    bool shouldReplanAngularTrajectory(const Angle& final_angle) const;

    /**
     * Tracks the planned trajectory to compute the robot's next target local linear
     * velocity, respecting the robot's speed and acceleration limits.
     *
     * @param delta_time The elapsed time since the last step
     *
     * @return The target local linear velocity
     */
    Vector stepTargetLinearVelocity(const Duration& delta_time);

    /**
     * Tracks the planned angular trajectory to compute the robot's next target angular
     * velocity, respecting the robot's angular speed and acceleration limits.
     *
     * @param delta_time The elapsed time since the last step
     *
     * @return The target angular velocity
     */
    AngularVelocity stepTargetAngularVelocity(const Duration& delta_time);

    /**
     * Sends the position, local velocity, and target local velocity to PlotJuggler.
     *
     * @param target_local_velocity The local velocity being sent to the next direct
     * control primitive
     */
    void sendLinearMotionToPlotJuggler(const Vector& target_local_velocity) const;

    /**
     * Records the velocities commanded this step so the next step can measure the
     * commanded (tick-to-tick) acceleration. Call on every code path that commands a
     * velocity without going through stepTargetLinearVelocity/stepTargetAngularVelocity.
     *
     * @param local_velocity The local velocity commanded this step
     * @param angular_velocity The angular velocity commanded this step
     */
    void setPrevCommandedVelocity(const Vector& local_velocity,
                                  const AngularVelocity& angular_velocity);

    RobotState robot_state_;
    TbotsProto::Primitive current_primitive_;

    robot_constants::RobotConstants robot_constants_;
    RobotId robot_id_;

    std::optional<TrajectoryPath> trajectory_path_;
    std::optional<BangBangTrajectory1DAngular> angular_trajectory_;

    // The params trajectory_path_ was planned from
    TbotsProto::TrajectoryPathParams2D planned_xy_traj_params_;

    Duration time_since_linear_trajectory_creation_;
    Duration time_since_angular_trajectory_creation_;

    PositionController position_controller_;
    OrientationController orientation_controller_;

    // The velocities commanded on the previous step. Used to measure the commanded
    // (tick-to-tick) acceleration
    Vector prev_target_global_velocity_;
    AngularVelocity prev_target_angular_velocity_;

    // The distance away from the destination at which we start dampening the velocity
    // to avoid jittering around the destination.
    static constexpr double MAX_DAMPENING_VELOCITY_DISTANCE_M = 0.05;

    // Replan if the destination moves by more than this, or if the robot is further than
    // this from the destination once the trajectory has finished
    static constexpr double LINEAR_DESTINATION_THRESHOLD_METERS   = 0.01;
    static constexpr double ANGULAR_DESTINATION_THRESHOLD_DEGREES = 2;

    // Replan if the robot is further than this from an unfinished trajectory
    static constexpr double LINEAR_TRACKING_ERROR_MAX_METERS   = 0.15;
    static constexpr double ANGULAR_TRACKING_ERROR_MAX_DEGREES = 15;
};
