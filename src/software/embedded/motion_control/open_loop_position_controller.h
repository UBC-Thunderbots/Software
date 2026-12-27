#pragma once

#include "software/ai/navigator/trajectory/trajectory_path.h"
#include "software/embedded/motion_control/controller.h"
#include "software/geom/point.h"
#include "software/geom/vector.h"
#include "software/time/duration.h"

/**
 * An open loop position controller that commands the target trajectory's velocity
 * without using position feedback.
 */
class OpenLoopPositionController : public MotionController<Point, TrajectoryPath, Vector>
{
   public:
    /**
     * Constructs a position controller that follows a trajectory's feedforward
     * velocity without attempting to correct position error.
     */
    OpenLoopPositionController() = default;

    /**
     * Given a target trajectory, returns the trajectory's target global velocity at
     * the elapsed time without correcting for the robot's position.
     *
     * @param position The actual position (unused in open loop control).
     * @param target_trajectory The target 2D trajectory path.
     * @param elapsed_time The elapsed time since the trajectory was created.
     * @param delta_time The time passed since last time step (unused).
     *
     * @return The feedforward target velocity from the trajectory.
     */
    Vector step(const Point& position, const TrajectoryPath& target_trajectory,
                Duration elapsed_time, Duration delta_time) override;

    /**
     * Resets the state of this position controller.
     */
    void reset() override;
};
