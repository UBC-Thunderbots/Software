#include "software/embedded/motion_control/open_loop_orientation_controller.h"

AngularVelocity OpenLoopOrientationController::step(
    const Angle& orientation, const BangBangTrajectory1DAngular& target_trajectory,
    Duration elapsed_time, Duration delta_time)
{
    return target_trajectory.getVelocity(elapsed_time.toSeconds());
}

void OpenLoopOrientationController::reset() {}
