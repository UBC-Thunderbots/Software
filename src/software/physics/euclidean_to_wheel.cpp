#include "euclidean_to_wheel.h"

#include <cmath>

#include "proto/message_translation/tbots_geometry.h"
#include "proto/primitive/primitive_msg_factory.h"
#include "shared/robot_constants.h"
#include "software/geom/angular_velocity.h"
#include "software/geom/vector.h"

EuclideanToWheel::EuclideanToWheel(const robot_constants::RobotConstants& robot_constants)
    : robot_constants_(robot_constants)
{
    // Phi, the angle between the hemisphere line of the robot and the front wheel axles
    // [rads]
    const double p = robot_constants_.front_wheel_angle_deg * M_PI / 180.;

    // Theta, the angle between the hemisphere line of the robot and the rear wheel axles
    // [rads]
    const double t = robot_constants_.back_wheel_angle_deg * M_PI / 180.;

    // Caching repeated calculations
    const double cos_p = std::cos(p);
    const double cos_t = std::cos(t);
    const double sin_p = std::sin(p);
    const double sin_t = std::sin(t);

    // Assume when looking directly at the motor shaft end, clockwise motor rotation
    // is the positive direction.
    // clang-format off
    euclidean_to_wheel_velocity_D_ <<
         cos_p,  sin_p, robot_constants_.robot_center_to_wheel_meters,
        -cos_p,  sin_p, robot_constants_.robot_center_to_wheel_meters,
        -cos_t, -sin_t, robot_constants_.robot_center_to_wheel_meters,
         cos_t, -sin_t, robot_constants_.robot_center_to_wheel_meters;
    // clang-format on

    // Inverse of euclidean to wheel matrix (D) for converting wheel velocity to
    // euclidean velocity.
    // NOTE: The pseudoinverse given in the paper
    // (http://robocup.mi.fu-berlin.de/buch/omnidrive.pdf pg 17) is incorrect.
    wheel_to_euclidean_velocity_D_inverse_ =
        euclidean_to_wheel_velocity_D_.completeOrthogonalDecomposition().pseudoInverse();
}

WheelSpace_t EuclideanToWheel::getWheelVelocity(EuclideanSpace_t euclidean_velocity) const
{
    return euclidean_to_wheel_velocity_D_ * euclidean_velocity;
}

EuclideanSpace_t EuclideanToWheel::getEuclideanVelocity(
    const WheelSpace_t& wheel_velocity) const
{
    return wheel_to_euclidean_velocity_D_inverse_ * wheel_velocity;
}

WheelSpace_t EuclideanToWheel::rampWheelVelocity(
    const WheelSpace_t& current_wheel_velocity, const WheelSpace_t& target_wheel_velocity,
    const double& time_to_ramp)
{
    double allowed_acceleration =
        static_cast<double>(robot_constants_.motor_max_acceleration_m_per_s_2);
    double max_allowable_wheel_velocity =
        static_cast<double>(robot_constants_.robot_max_speed_m_per_s);

    // ramp wheel velocity
    WheelSpace_t ramp_wheel_velocity;

    // calculate max allowable wheel velocity delta using dv = a*t
    auto allowable_delta_wheel_velocity = allowed_acceleration * time_to_ramp;

    // Ramp wheel velocity vector
    // Step 1: Find absolute max velocity delta
    auto delta_target_wheel_velocity = target_wheel_velocity - current_wheel_velocity;
    auto max_delta_target_wheel_velocity =
        delta_target_wheel_velocity.cwiseAbs().maxCoeff();

    // Step 2: Compare max delta velocity against the calculated maximum
    if (max_delta_target_wheel_velocity > allowable_delta_wheel_velocity)
    {
        // Step 3: If larger, scale down to allowable max
        ramp_wheel_velocity =
            (delta_target_wheel_velocity / max_delta_target_wheel_velocity) *
                allowable_delta_wheel_velocity +
            current_wheel_velocity;
    }
    else
    {
        // If smaller, go straight to target
        ramp_wheel_velocity = target_wheel_velocity;
    }

    // find absolute max wheel velocity
    auto max_ramp_wheel_velocity = ramp_wheel_velocity.cwiseAbs().maxCoeff();

    // compare against max wheel velocity
    if (max_ramp_wheel_velocity > max_allowable_wheel_velocity)
    {
        // if larger, scale down to max
        ramp_wheel_velocity = (ramp_wheel_velocity / max_ramp_wheel_velocity) *
                              max_allowable_wheel_velocity;
    }

    return ramp_wheel_velocity;
}
