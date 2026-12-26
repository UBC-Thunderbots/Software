#include "software/embedded/motion_control/dynamic_feedforward.h"

#include <gtest/gtest.h>

class DynamicFeedforwardTest : public ::testing::Test
{
   protected:
    robot_constants::RobotConstants robot_constants_ =
        robot_constants::createRobotConstants();
    EuclideanToWheel euclidean_to_wheel_{robot_constants_};
};

TEST_F(DynamicFeedforwardTest, zero_acceleration_gives_zero_current)
{
    DynamicFeedforward feedforward(robot_constants_);
    const WheelSpace_t currents = feedforward.getWheelCurrents({0, 0, 0});

    EXPECT_TRUE(currents.isZero(1e-12));
}

TEST_F(DynamicFeedforwardTest, zero_gain_disables_feedforward)
{
    DynamicFeedforward feedforward(robot_constants_, 0.0);
    const WheelSpace_t currents = feedforward.getWheelCurrents({2.0, -1.0, 5.0});

    EXPECT_TRUE(currents.isZero(1e-12));
}

TEST_F(DynamicFeedforwardTest, current_is_linear_in_acceleration_and_gain)
{
    DynamicFeedforward full(robot_constants_, 1.0);
    DynamicFeedforward half(robot_constants_, 0.5);

    const EuclideanSpace_t acceleration = {1.5, 0.7, -3.0};

    const WheelSpace_t currents = full.getWheelCurrents(acceleration);

    EXPECT_TRUE(full.getWheelCurrents(2.0 * acceleration).isApprox(2.0 * currents));
    EXPECT_TRUE(full.getWheelCurrents(-acceleration).isApprox(-currents));
    EXPECT_TRUE(half.getWheelCurrents(acceleration).isApprox(0.5 * currents));
}

TEST_F(DynamicFeedforwardTest, wheel_torques_produce_planned_body_wrench)
{
    // Without wheel inertia, the wheel forces implied by the currents must produce
    // exactly the wrench that accelerates the body about its offset center of mass
    robot_constants_.wheel_moment_of_inertia_kg_m_2 = 0.0f;
    robot_constants_.robot_mass_kg                  = 2.0f;
    robot_constants_.robot_moment_of_inertia_kg_m_2 = 0.01f;
    robot_constants_.center_of_mass_x_offset_meters = -0.01f;
    robot_constants_.center_of_mass_y_offset_meters = 0.02f;
    DynamicFeedforward feedforward(robot_constants_);

    const EuclideanSpace_t acceleration = {2.0, -1.0, 4.0};
    const WheelSpace_t currents         = feedforward.getWheelCurrents(acceleration);

    const WheelSpace_t wheel_forces = currents *
                                      robot_constants_.motor_torque_constant_nm_per_a /
                                      robot_constants_.wheel_radius_meters;

    // a_com = (2 - 4 * 0.02, -1 + 4 * -0.01) = (1.92, -1.04), F = 2 * a_com
    // T = 0.01 * 4 + (-0.01 * -2.08 - 0.02 * 3.84) = -0.016
    const EuclideanSpace_t expected_wrench = {3.84, -2.08, -0.016};

    // Power balance for every body velocity: F . v == f . (D * v)
    for (int axis = 0; axis < 3; ++axis)
    {
        EuclideanSpace_t unit_velocity = EuclideanSpace_t::Zero();
        unit_velocity[axis]            = 1.0;

        EXPECT_NEAR(expected_wrench[axis],
                    wheel_forces.dot(euclidean_to_wheel_.getWheelVelocity(unit_velocity)),
                    1e-4);
    }
}

TEST_F(DynamicFeedforwardTest, wheel_inertia_adds_current_along_wheel_acceleration)
{
    robot_constants::RobotConstants no_wheel_inertia = robot_constants_;
    no_wheel_inertia.wheel_moment_of_inertia_kg_m_2  = 0.0f;

    DynamicFeedforward with_inertia(robot_constants_);
    DynamicFeedforward without_inertia(no_wheel_inertia);

    const EuclideanSpace_t acceleration = {1.0, 0.5, 2.0};

    const WheelSpace_t extra_current = with_inertia.getWheelCurrents(acceleration) -
                                       without_inertia.getWheelCurrents(acceleration);

    const WheelSpace_t expected_extra_current =
        euclidean_to_wheel_.getWheelVelocity(acceleration) *
        robot_constants_.wheel_moment_of_inertia_kg_m_2 /
        robot_constants_.wheel_radius_meters /
        robot_constants_.motor_torque_constant_nm_per_a;

    EXPECT_TRUE(extra_current.isApprox(expected_extra_current, 1e-6));
}

TEST_F(DynamicFeedforwardTest, forward_acceleration_current_has_same_sign_as_wheel_speed)
{
    // Accelerating forward, each wheel's feedforward should push in the same direction
    // that wheel spins when driving forward
    DynamicFeedforward feedforward(robot_constants_);

    const WheelSpace_t currents = feedforward.getWheelCurrents({2.0, 0.0, 0.0});
    const WheelSpace_t forward_wheel_velocity =
        euclidean_to_wheel_.getWheelVelocity({1.0, 0.0, 0.0});

    for (int i = 0; i < 4; ++i)
    {
        EXPECT_GT(currents[i] * forward_wheel_velocity[i], 0.0) << "wheel " << i;
    }
}

TEST_F(DynamicFeedforwardTest, saturated_currents_are_scaled_uniformly)
{
    const double max_current_a = 1.0;
    DynamicFeedforward unlimited(robot_constants_, 1.0, 1e9);
    DynamicFeedforward limited(robot_constants_, 1.0, max_current_a);

    // Large enough to saturate
    const EuclideanSpace_t acceleration = {50.0, -20.0, 100.0};

    const WheelSpace_t unlimited_currents = unlimited.getWheelCurrents(acceleration);
    const WheelSpace_t limited_currents   = limited.getWheelCurrents(acceleration);

    ASSERT_GT(unlimited_currents.cwiseAbs().maxCoeff(), max_current_a);
    EXPECT_NEAR(limited_currents.cwiseAbs().maxCoeff(), max_current_a, 1e-9);

    // Same direction, just scaled down
    const double scale = max_current_a / unlimited_currents.cwiseAbs().maxCoeff();
    EXPECT_TRUE(limited_currents.isApprox(unlimited_currents * scale));
}

TEST_F(DynamicFeedforwardTest, currents_below_max_are_unchanged)
{
    DynamicFeedforward unlimited(robot_constants_, 1.0, 1e9);
    DynamicFeedforward limited(robot_constants_, 1.0, 1e9 / 2);

    const EuclideanSpace_t acceleration = {1.0, 0.5, 2.0};
    EXPECT_TRUE(limited.getWheelCurrents(acceleration)
                    .isApprox(unlimited.getWheelCurrents(acceleration)));
}
