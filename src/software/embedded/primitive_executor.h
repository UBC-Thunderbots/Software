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
     * Records the velocities commanded this step so the next step can measure the
     * commanded (tick-to-tick) acceleration. Call on every code path that commands a
     * velocity without going through stepTargetLinearVelocity/stepTargetAngularVelocity.
     *
     * @param local_velocity The local velocity commanded this step
     * @param angular_velocity The angular velocity commanded this step
     */
    void setPrevCommandedVelocity(const Vector& local_velocity,
                                  const AngularVelocity& angular_velocity);

    /**
     * Whether the route described by new_params differs materially from old_params:
     * a different speed mode, a different number of sub-destinations, or the
     * destination or any sub-destination moving by more than
     * LINEAR_DESTINATION_THRESHOLD_METERS.
     *
     * @param old_params The params the current linear trajectory was built from
     * @param new_params The params from the newest primitive
     *
     * @return true if the linear trajectory should be replanned
     */
    static bool hasLinearRouteChanged(const TbotsProto::TrajectoryPathParams2D& old_params,
                                      const TbotsProto::TrajectoryPathParams2D& new_params);

    /**
     * Predicts where the robot will be once a command sent now takes effect, by
     * extrapolating the current robot state at constant velocity over COMMAND_DELAY_S.
     *
     * @return The predicted position/orientation of the robot
     */
    Point getPredictedPosition() const;
    Angle getPredictedOrientation() const;

    RobotState robot_state_;
    TbotsProto::Primitive current_primitive_;

    robot_constants::RobotConstants robot_constants_;
    RobotId robot_id_;

    std::optional<TrajectoryPath> trajectory_path_;
    std::optional<BangBangTrajectory1DAngular> angular_trajectory_;

    // Params the current linear trajectory was built from, to detect route changes
    std::optional<TbotsProto::TrajectoryPathParams2D> last_xy_traj_params_;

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

    // If distance between current linear trajectory destination and new one is larger
    // than this, we change trajectories.
    static constexpr double LINEAR_DESTINATION_THRESHOLD_METERS   = 0.01;
    static constexpr double ANGULAR_DESTINATION_THRESHOLD_DEGREES = 2;

    // If the robot's heading is further than this from where the current angular
    // trajectory says it should be, the trajectory is replanned from the current heading
    static constexpr double ANGULAR_STALL_ERROR_MAX_DEGREES = 15;

    // If the robot's position is further than this from where the current linear
    // trajectory says it should be, the trajectory is replanned from the current position
    static constexpr double LINEAR_STALL_ERROR_MAX_METERS = 0.15;

    // Time between a command being sent from the primitive executor and it taking
    // effect at the wheels. Trajectories are planned, and tracked, from the robot state
    // predicted forward by this delay.
    static constexpr double COMMAND_DELAY_S = 0.2;
};
