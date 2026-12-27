#pragma once

#include "software/ai/navigator/trajectory/trajectory.hpp"
#include "software/geom/angle.h"
#include "software/geom/angular_acceleration.h"
#include "software/geom/angular_velocity.h"

/**
 * A time-parameterized trajectory of an orientation (1D angular trajectory).
 */
using AngularTrajectory = Trajectory<Angle, AngularVelocity, AngularAcceleration>;
