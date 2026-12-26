#include "software/embedded/motion_control/dynamic_feedforward.h"

#include "software/logger/logger.h"

DynamicFeedforward::DynamicFeedforward(
    const robot_constants::RobotConstants& robot_constants, const double gain,
    const double max_current_a)
    : euclidean_to_wheel_(robot_constants),
      gain_(gain),
      max_current_a_(max_current_a),
      robot_mass_kg_(robot_constants.robot_mass_kg),
      center_of_mass_x_offset_m_(robot_constants.center_of_mass_x_offset_meters),
      center_of_mass_y_offset_m_(robot_constants.center_of_mass_y_offset_meters),
      robot_moment_of_inertia_kg_m_2_(robot_constants.robot_moment_of_inertia_kg_m_2),
      wheel_moment_of_inertia_kg_m_2_(robot_constants.wheel_moment_of_inertia_kg_m_2),
      wheel_radius_m_(robot_constants.wheel_radius_meters),
      motor_torque_constant_nm_per_a_(robot_constants.motor_torque_constant_nm_per_a)
{
    CHECK(wheel_radius_m_ > 0) << "Wheel radius must be positive";
    CHECK(motor_torque_constant_nm_per_a_ > 0)
        << "Motor torque constant must be positive";
    CHECK(max_current_a_ >= 0) << "Max feedforward current must be non-negative";
}

WheelSpace_t DynamicFeedforward::getWheelCurrents(
    const EuclideanSpace_t& local_acceleration) const
{
    // 1. Body wrench about the robot center needed to produce the planned acceleration.
    // The planned acceleration is that of the robot center, so first find the
    // acceleration of the center of mass: a_com = a + alpha x r
    const double force_x =
        robot_mass_kg_ *
        (local_acceleration[0] - local_acceleration[2] * center_of_mass_y_offset_m_);
    const double force_y =
        robot_mass_kg_ *
        (local_acceleration[1] + local_acceleration[2] * center_of_mass_x_offset_m_);

    // The force acts through the center of mass, so it adds a torque r x F about the
    // robot center
    const EuclideanSpace_t body_wrench = {
        force_x,
        force_y,
        robot_moment_of_inertia_kg_m_2_ * local_acceleration[2] +
            center_of_mass_x_offset_m_ * force_y - center_of_mass_y_offset_m_ * force_x,
    };

    // 2. Minimum norm split of the wrench across the wheels [N]
    const WheelSpace_t wheel_forces = euclidean_to_wheel_.getWheelForces(body_wrench);

    // 3. Motor torque: wheel force through the wheel radius, plus the torque to
    // accelerate the wheel and rotor (wheel angular acceleration = a_wheel / r)
    const WheelSpace_t wheel_accelerations =
        euclidean_to_wheel_.getWheelVelocity(local_acceleration);

    const WheelSpace_t motor_torques =
        wheel_forces * wheel_radius_m_ +
        wheel_accelerations * (wheel_moment_of_inertia_kg_m_2_ / wheel_radius_m_);

    const WheelSpace_t currents = gain_ * motor_torques / motor_torque_constant_nm_per_a_;

    // Scale all wheels together rather than clamping each one, so a saturated
    // feedforward still pushes the robot in the planned direction
    const double largest_current = currents.cwiseAbs().maxCoeff();
    if (largest_current > max_current_a_)
    {
        return currents * (max_current_a_ / largest_current);
    }
    return currents;
}
