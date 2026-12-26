#pragma once

#include "shared/robot_constants.h"
#include "software/physics/euclidean_to_wheel.h"

/**
 * Computes the dynamic current feedforward for each drive motor from the planned body
 * acceleration of the robot.
 *
 * Each wheel's speed loop on the motor driver only sees its own wheel, so on its own
 * it supplies just enough torque to spin that wheel. The torque a wheel actually needs
 * also includes its share of the force that accelerates the whole robot, which
 * depends on what all the other wheels are doing. This class computes that torque
 * up front so the speed PI only has to trim the remaining error:
 *
 *  1. Convert the planned body acceleration (ax, ay, alpha) into a body wrench
 *     (Fx, Fy, Tz) using the robot mass, center of mass and moment of inertia.
 *  2. Split the wrench across the four wheels with the pseudo-inverse of the
 *     transposed kinematic matrix (the minimum norm split, see
 *     EuclideanToWheel::getWheelForces).
 *  3. Convert each wheel force into a motor torque with the wheel radius, add the
 *     torque needed to accelerate the wheel and rotor themselves, and divide by the
 *     motor torque constant to get an Iq current.
 *
 * The centripetal force from the center of mass offset while spinning is ignored.
 *
 * Friction (static and viscous) is intentionally not included here, since it is
 * handled by the speed feedforward (Ks, Kv) on the motor driver.
 */
class DynamicFeedforward
{
   public:
    /**
     * Constructs a DynamicFeedforward.
     *
     * @param robot_constants The robot constants, which provide the robot geometry and
     * the identified dynamics parameters (mass, moments of inertia, torque constant)
     * @param gain A scale applied to the whole feedforward. 1.0 applies the full
     * model, 0.0 disables the feedforward
     * @param max_current_a The maximum feedforward current for any one wheel [A]. If a
     * wheel would exceed it, the currents of all wheels are scaled down by the same
     * factor, so the direction of the resulting body force is preserved
     */
    explicit DynamicFeedforward(const robot_constants::RobotConstants& robot_constants,
                                double gain          = 1.0,
                                double max_current_a = DEFAULT_MAX_CURRENT_A);

    /**
     * Computes the feedforward Iq current for each wheel.
     *
     * @param local_acceleration The planned acceleration of the robot in its local frame:
     * [ax (m/s^2), ay (m/s^2), alpha (rad/s^2)]
     * @return The feedforward current for each wheel [A], in the same order and sign
     * convention as the wheel velocities, with magnitudes at most max_current_a
     */
    WheelSpace_t getWheelCurrents(const EuclideanSpace_t& local_acceleration) const;

    // Default maximum feedforward current per wheel [A]. The motors can take 9.5 A
    // peak but only 3.5 A sustained, and an acceleration phase of a trajectory can
    // last close to a second, so the feedforward is limited to the sustained rating
    static constexpr double DEFAULT_MAX_CURRENT_A = 3.5;

   private:
    EuclideanToWheel euclidean_to_wheel_;

    double gain_;
    double max_current_a_;
    double robot_mass_kg_;
    double center_of_mass_x_offset_m_;
    double center_of_mass_y_offset_m_;
    double robot_moment_of_inertia_kg_m_2_;
    double wheel_moment_of_inertia_kg_m_2_;
    double wheel_radius_m_;
    double motor_torque_constant_nm_per_a_;
};
