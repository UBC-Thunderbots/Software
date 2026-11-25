#pragma once

#include "software/ai/navigator/trajectory/trajectory_path.h"
#include "software/embedded/motion_control/controller.h"
#include "software/embedded/motion_control/pid_controller.h"
#include "software/geom/point.h"
#include "software/geom/vector.h"
#include "software/time/duration.h"

class PositionController : public MotionController<Point, TrajectoryPath, Vector>
{
   public:
    /**
     * Constructs a position controller that uses measurements over multiple time
     * intervals to calculate the target velocity to minimize error.
     */
    PositionController() = default;

    /**
     * Given a position and target trajectory, returns a target global velocity to
     * minimize error between the two.
     *
     * @param position The actual position.
     * @param target_trajectory The target 2D trajectory path.
     * @param elapsed_time The elapsed time since the trajectory was created.
     * @param delta_time The time passed since last time step.
     *
     * @return A target velocity as the sum of a feed forward vector and an error
     * correction vector.
     *
     * @note @ref elapsed_time and @ref delta_time expect positive @ref Duration
     * values.
     *
     * @note The @ref elapsed_time is used with the @ref target_trajectory to determine
     * where the position should be.
     */
    Vector step(const Point& position, const TrajectoryPath& target_trajectory,
                Duration elapsed_time, Duration delta_time) override;

    /**
     * Resets the state of this position controller.
     */
    void reset() override;

    const PidController<double>& getXPid() const;

    const PidController<double>& getYPid() const;

   private:
    // TODO(#3737): tune constants
    PidController<double> x_pid_{0.4, 0.0, 0.05, 0.0};
    PidController<double> y_pid_{0.4, 0.0, 0.05, 0.0};

    static constexpr double MAX_DAMPENING_VELOCITY_DISTANCE_M = 0.05;

    // Time constant the PID effort decays with since the trajectory was created,
    // since the position estimate drifts from the last vision fix over time
    static constexpr double PID_DECAY_TIME_CONSTANT_S = 1.0;
};
