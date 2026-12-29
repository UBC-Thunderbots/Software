#include "software/embedded/motion_control/open_loop_position_controller.h"

Vector OpenLoopPositionController::step(const Point& position,
                                        const TrajectoryPath& target_trajectory,
                                        Duration elapsed_time, Duration delta_time)
{
    return target_trajectory.getVelocity(elapsed_time.toSeconds());
}

void OpenLoopPositionController::reset() {}
