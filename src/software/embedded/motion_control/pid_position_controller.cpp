#include "software/embedded/motion_control/pid_position_controller.h"

#include "software/geom/algorithms/distance.h"

Vector PidPositionController::step(const Point& position,
                                   const Trajectory2D& target_trajectory,
                                   Duration elapsed_time, Duration delta_time)
{
    // feedforward trajectory velocity with small pid control effort
    const Vector error =
        target_trajectory.getPosition(elapsed_time.toSeconds()) - position;
    const Vector control_effort{x_pid_.step(error.x(), delta_time.toSeconds()),
                                y_pid_.step(error.y(), delta_time.toSeconds())};
    double distance_to_destination =
        distance(position, target_trajectory.getDestination());

    Vector global_velocity =
        target_trajectory.getVelocity(elapsed_time.toSeconds()) + control_effort;

    // Dampen velocity as we get closer to the destination at the end of the trajectory
    // to reduce jittering. The time check prevents damping trajectories (such as loops)
    // that pass near their destination earlier in the trajectory.
    const double time_remaining =
        target_trajectory.getTotalTime() - elapsed_time.toSeconds();
    if (distance_to_destination < MAX_DAMPENING_VELOCITY_DISTANCE_M &&
        time_remaining <= MAX_DAMPENING_TIME_REMAINING_S)
    {
        global_velocity *= distance_to_destination / MAX_DAMPENING_VELOCITY_DISTANCE_M;
    }
    return global_velocity;
}

void PidPositionController::reset()
{
    x_pid_.reset();
    y_pid_.reset();
}

const PidController<double>& PidPositionController::getXPid() const
{
    return x_pid_;
}

const PidController<double>& PidPositionController::getYPid() const
{
    return y_pid_;
}
