#include "software/embedded/motion_control/position_controller.h"

#include <algorithm>

#include "software/geom/algorithms/distance.h"

Vector PositionController::step(const Point& position,
                                const TrajectoryPath& target_trajectory,
                                Duration elapsed_time, Duration delta_time)
{
    // feedforward trajectory velocity with small pid control effort
    const Vector error =
        target_trajectory.getPosition(elapsed_time.toSeconds()) - position;
    const Vector control_effort{x_pid_.step(error.x(), delta_time.toSeconds()),
                                y_pid_.step(error.y(), delta_time.toSeconds())};

    const Vector global_velocity =
        target_trajectory.getVelocity(elapsed_time.toSeconds()) + control_effort;

    // Dampen velocity as we get closer to the destination to reduce jittering
    return global_velocity * getDampeningFactor(position, target_trajectory);
}

double PositionController::getDampeningFactor(const Point& position,
                                              const TrajectoryPath& target_trajectory)
{
    const double distance_to_destination =
        distance(position, target_trajectory.getDestination());
    return std::min(distance_to_destination / MAX_DAMPENING_VELOCITY_DISTANCE_M, 1.0);
}

void PositionController::reset()
{
    x_pid_.reset();
    y_pid_.reset();
}

const PidController<double>& PositionController::getXPid() const
{
    return x_pid_;
}

const PidController<double>& PositionController::getYPid() const
{
    return y_pid_;
}
