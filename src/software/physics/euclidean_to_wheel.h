#pragma once

#include <Eigen/Dense>

#include "proto/primitive.pb.h"
#include "shared/robot_constants.h"
#include "software/geom/angular_velocity.h"
#include "software/geom/vector.h"

/**
 * Vector representation of 2D Euclidean space.
 *
 * 0: X
 * 1: Y
 * 2: W/Rotation
 */
typedef Eigen::Vector3d EuclideanSpace_t;

/**
 * Vector representation of the robot wheel space.
 *
 * 0: Front Right
 * 1: Front Left
 * 2: Back Left
 * 3: Back Right
 */
typedef Eigen::Vector4d WheelSpace_t;

static constexpr int FRONT_RIGHT_WHEEL_SPACE_INDEX = 0;
static constexpr int FRONT_LEFT_WHEEL_SPACE_INDEX  = 1;
static constexpr int BACK_LEFT_WHEEL_SPACE_INDEX   = 2;
static constexpr int BACK_RIGHT_WHEEL_SPACE_INDEX  = 3;

class EuclideanToWheel
{
   public:
    EuclideanToWheel() = delete;

    /**
     * Initializes the Euclidean velocity to wheel speed conversion matrices.
     *
     * @param robot_constants The constants of the robot we are computing for.
     */
    explicit EuclideanToWheel(const robot_constants::RobotConstants& robot_constants);

    /**
     * Gets the wheel velocity from the Euclidean velocity.
     *
     * @param euclidean_velocity The Euclidean velocity.
     * @return The equivalent wheel speeds.
     */
    WheelSpace_t getWheelVelocity(EuclideanSpace_t euclidean_velocity) const;

    /**
     * Gets the Euclidean velocity from the wheel velocity.
     *
     * @param wheel_velocity The wheel velocity.
     * @return The equivalent Euclidean velocity.
     */
    EuclideanSpace_t getEuclideanVelocity(const WheelSpace_t& wheel_velocity) const;

    /**
     * Splits a desired body wrench across the four wheels.
     *
     * The wheel forces f relate to the body wrench F by F = D^T * f, where D is the
     * Euclidean to wheel velocity matrix. D^T is 3x4, so there are infinitely many
     * solutions; this returns the minimum norm one, f = pinv(D^T) * F, which is the
     * combination with the least internal force (wheels fighting each other).
     *
     * @param body_wrench The desired body wrench: force along X [N], force along Y [N]
     * and torque about the robot centre [N*m], in the robot's local frame.
     * @return The force each wheel must apply along its rolling direction [N], with the
     * same sign convention as the wheel velocities.
     */
    WheelSpace_t getWheelForces(const EuclideanSpace_t& body_wrench) const;


    /**
     * Ramp the velocity over the given timestep and set the target velocity on the motor.
     *
     * NOTE: This function has no state.
     *
     * @param current_wheel_velocity The current 4-wheel velocity in m/s
     * @param target_wheel_velocity The target 4-wheel velocity m/s
     * @param time_to_ramp The time allocated for acceleration in seconds
     * @return The ramped 4-wheel velocity in m/s
     */
    WheelSpace_t rampWheelVelocity(const WheelSpace_t& current_wheel_velocity,
                                   const WheelSpace_t& target_wheel_velocity,
                                   const double& time_to_ramp);

   private:
    const robot_constants::RobotConstants robot_constants_;

    /**
     * Euclidean velocity to wheel velocity coupling matrix.
     *
     * ref: http://robocup.mi.fu-berlin.de/buch/omnidrive.pdf pg 16
     */
    Eigen::Matrix<double, 4, 3> euclidean_to_wheel_velocity_D_;

    /**
     * Wheel velocity to Euclidean velocity coupling matrix.
     *
     * ref: http://robocup.mi.fu-berlin.de/buch/omnidrive.pdf pg 16
     */
    Eigen::Matrix<double, 3, 4> wheel_to_euclidean_velocity_D_inverse_;
};
