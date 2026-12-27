#pragma once

#include "software/ai/navigator/trajectory/bang_bang_trajectory_1d_angular.h"
#include "software/embedded/motion_control/controller.h"
#include "software/geom/angle.h"
#include "software/geom/angular_velocity.h"
#include "software/time/duration.h"

/**
 * An open loop orientation controller that commands the target trajectory's angular
 * velocity without using orientation feedback.
 */
class OpenLoopOrientationController
    : public MotionController<Angle, BangBangTrajectory1DAngular, AngularVelocity>
{
   public:
    /**
     * Constructs an orientation controller that follows a trajectory's feedforward
     * angular velocity without attempting to correct orientation error.
     */
    OpenLoopOrientationController() = default;

    /**
     * Given a target angular trajectory, returns the trajectory's target angular
     * velocity at the elapsed time without correcting for the robot's orientation.
     *
     * @param orientation The actual orientation (unused in open loop control).
     * @param target_trajectory The target angular trajectory.
     * @param elapsed_time The elapsed time since the trajectory was created.
     * @param delta_time The time passed since last time step (unused).
     *
     * @return The feedforward angular velocity from the trajectory.
     */
    AngularVelocity step(const Angle& orientation,
                         const BangBangTrajectory1DAngular& target_trajectory,
                         Duration elapsed_time, Duration delta_time) override;

    /**
     * Resets the state of this orientation controller.
     */
    void reset() override;
};
