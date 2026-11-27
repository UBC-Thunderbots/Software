#include "software/physics/euclidean_to_wheel.h"

#include <cmath>

#include <gtest/gtest.h>

#include "proto/primitive/primitive_msg_factory.h"
#include "software/test_util/test_util.h"

class EuclideanToWheelTest : public ::testing::Test
{
   protected:
    EuclideanToWheelTest() = default;
    EuclideanSpace_t target_euclidean_velocity{};
    WheelSpace_t expected_wheel_speeds{};
    WheelSpace_t calculated_wheel_speeds{};
    robot_constants::RobotConstants robot_constants =
        robot_constants::createRobotConstants();
    double robot_radius = robot_constants::createRobotConstants().robot_radius_m;
    double expected_lever_arm =
        robot_constants::createRobotConstants().expected_lever_arm;
    const float EQUALITY_COMPARISON = 0.001f;

    WheelSpace_t target_wheel_velocity{};
    WheelSpace_t current_wheel_velocity{};
    double time_to_ramp = 0.1;



    EuclideanToWheel euclidean_to_four_wheel =
        EuclideanToWheel(robot_constants::createRobotConstants());
};

TEST_F(EuclideanToWheelTest, test_target_wheel_speeds_zero)
{
    target_euclidean_velocity = {0, 0, 0};
    expected_wheel_speeds     = {0, 0, 0, 0};

    EXPECT_TRUE(TestUtil::equalWithinTolerance(
        expected_wheel_speeds,
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity), 0.001));
}

// Note: The tests below assume that counter-clockwise motor rotation is positive
// velocity, and vise-versa.
TEST_F(EuclideanToWheelTest, test_target_wheel_speeds_positive_x)
{
    // Test +x/forward
    target_euclidean_velocity = {1, 0, 0};
    calculated_wheel_speeds =
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);

    // Right wheels must be + velocity, left wheels must be - velocity.
    EXPECT_GT(calculated_wheel_speeds[FRONT_RIGHT_WHEEL_SPACE_INDEX], 0);
    EXPECT_LT(calculated_wheel_speeds[FRONT_LEFT_WHEEL_SPACE_INDEX], 0);
    EXPECT_LT(calculated_wheel_speeds[BACK_LEFT_WHEEL_SPACE_INDEX], 0);
    EXPECT_GT(calculated_wheel_speeds[BACK_RIGHT_WHEEL_SPACE_INDEX], 0);


    // Right wheels must have same velocity magnitude as left wheels, but opposite sign.
    EXPECT_DOUBLE_EQ(calculated_wheel_speeds[FRONT_RIGHT_WHEEL_SPACE_INDEX],
                     -calculated_wheel_speeds[FRONT_LEFT_WHEEL_SPACE_INDEX]);
    EXPECT_DOUBLE_EQ(calculated_wheel_speeds[BACK_LEFT_WHEEL_SPACE_INDEX],
                     -calculated_wheel_speeds[BACK_RIGHT_WHEEL_SPACE_INDEX]);
}

TEST_F(EuclideanToWheelTest, test_target_wheel_speeds_negative_x)
{
    // Test -x/backward
    target_euclidean_velocity = {-1, 0, 0};
    calculated_wheel_speeds =
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);

    // Right wheels must be - velocity, left wheels must be + velocity.
    EXPECT_LT(calculated_wheel_speeds[FRONT_RIGHT_WHEEL_SPACE_INDEX], 0);
    EXPECT_GT(calculated_wheel_speeds[FRONT_LEFT_WHEEL_SPACE_INDEX], 0);
    EXPECT_GT(calculated_wheel_speeds[BACK_LEFT_WHEEL_SPACE_INDEX], 0);
    EXPECT_LT(calculated_wheel_speeds[BACK_RIGHT_WHEEL_SPACE_INDEX], 0);

    // Right wheels must have same velocity magnitude as left wheels, but opposite sign.
    EXPECT_DOUBLE_EQ(calculated_wheel_speeds[FRONT_RIGHT_WHEEL_SPACE_INDEX],
                     -calculated_wheel_speeds[FRONT_LEFT_WHEEL_SPACE_INDEX]);
    EXPECT_DOUBLE_EQ(calculated_wheel_speeds[BACK_LEFT_WHEEL_SPACE_INDEX],
                     -calculated_wheel_speeds[BACK_RIGHT_WHEEL_SPACE_INDEX]);
}

TEST_F(EuclideanToWheelTest, test_target_wheel_speeds_positive_y)
{
    // Test +y/left
    target_euclidean_velocity = {0, 1, 0};
    calculated_wheel_speeds =
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);

    // Back wheels must be - velocity, front wheels must be + velocity.
    EXPECT_GT(calculated_wheel_speeds[FRONT_RIGHT_WHEEL_SPACE_INDEX], 0);
    EXPECT_GT(calculated_wheel_speeds[FRONT_LEFT_WHEEL_SPACE_INDEX], 0);
    EXPECT_LT(calculated_wheel_speeds[BACK_LEFT_WHEEL_SPACE_INDEX], 0);
    EXPECT_LT(calculated_wheel_speeds[BACK_RIGHT_WHEEL_SPACE_INDEX], 0);
}

TEST_F(EuclideanToWheelTest, test_target_wheel_speeds_negative_y)
{
    // Test -y/right
    target_euclidean_velocity = {0, -1, 0};
    calculated_wheel_speeds =
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);

    // Back wheels must be + velocity, front wheels must be - velocity.
    EXPECT_LT(calculated_wheel_speeds[FRONT_RIGHT_WHEEL_SPACE_INDEX], 0);
    EXPECT_LT(calculated_wheel_speeds[FRONT_LEFT_WHEEL_SPACE_INDEX], 0);
    EXPECT_GT(calculated_wheel_speeds[BACK_LEFT_WHEEL_SPACE_INDEX], 0);
    EXPECT_GT(calculated_wheel_speeds[BACK_RIGHT_WHEEL_SPACE_INDEX], 0);
}

TEST_F(EuclideanToWheelTest, test_target_wheel_speeds_positive_w_sign)
{
    // Test +w / counter-clockwise
    target_euclidean_velocity = {0, 0, 1};
    calculated_wheel_speeds =
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);

    // Right wheels must be - velocity, Left wheels must be + velocity.
    EXPECT_GT(calculated_wheel_speeds[FRONT_RIGHT_WHEEL_SPACE_INDEX], 0);
    EXPECT_GT(calculated_wheel_speeds[FRONT_LEFT_WHEEL_SPACE_INDEX], 0);
    EXPECT_GT(calculated_wheel_speeds[BACK_LEFT_WHEEL_SPACE_INDEX], 0);
    EXPECT_GT(calculated_wheel_speeds[BACK_RIGHT_WHEEL_SPACE_INDEX], 0);
}

TEST_F(EuclideanToWheelTest, test_target_wheel_speeds_negative_w_sign)
{
    // Test -w / clockwise
    target_euclidean_velocity = {0, 0, -1};
    calculated_wheel_speeds =
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);

    // Right wheels must be + velocity, Left wheels must be - velocity.
    EXPECT_LT(calculated_wheel_speeds[FRONT_RIGHT_WHEEL_SPACE_INDEX], 0);
    EXPECT_LT(calculated_wheel_speeds[FRONT_LEFT_WHEEL_SPACE_INDEX], 0);
    EXPECT_LT(calculated_wheel_speeds[BACK_LEFT_WHEEL_SPACE_INDEX], 0);
    EXPECT_LT(calculated_wheel_speeds[BACK_RIGHT_WHEEL_SPACE_INDEX], 0);
}

TEST_F(EuclideanToWheelTest, test_target_wheel_speeds_positive_w_magnitude)
{
    // Test +w/counter-clockwise
    target_euclidean_velocity = {0, 0, 1};
    calculated_wheel_speeds =
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);

    // Because the wheels are offset, their speed at 1 rad/s equals their
    // exact physical lever arm (in meters), NOT the nominal robot_radius.

    EXPECT_NEAR(std::abs(calculated_wheel_speeds[FRONT_RIGHT_WHEEL_SPACE_INDEX]),
                expected_lever_arm, EQUALITY_COMPARISON);
    EXPECT_NEAR(std::abs(calculated_wheel_speeds[FRONT_LEFT_WHEEL_SPACE_INDEX]),
                expected_lever_arm, EQUALITY_COMPARISON);
    EXPECT_NEAR(std::abs(calculated_wheel_speeds[BACK_LEFT_WHEEL_SPACE_INDEX]),
                expected_lever_arm, EQUALITY_COMPARISON);
    EXPECT_NEAR(std::abs(calculated_wheel_speeds[BACK_RIGHT_WHEEL_SPACE_INDEX]),
                expected_lever_arm, EQUALITY_COMPARISON);
}

TEST_F(EuclideanToWheelTest, test_target_wheel_speeds_negative_w_magnitude)
{
    // Test -w/clockwise
    target_euclidean_velocity = {0, 0, -1};
    calculated_wheel_speeds =
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);

    // Because the wheels are offset, their speed at -1 rad/s equals their
    // exact physical lever arm (in meters) multiplied by the negative velocity.

    EXPECT_NEAR(std::abs(calculated_wheel_speeds[FRONT_RIGHT_WHEEL_SPACE_INDEX]),
                expected_lever_arm, EQUALITY_COMPARISON);
    EXPECT_NEAR(std::abs(calculated_wheel_speeds[FRONT_LEFT_WHEEL_SPACE_INDEX]),
                expected_lever_arm, EQUALITY_COMPARISON);
    EXPECT_NEAR(std::abs(calculated_wheel_speeds[BACK_LEFT_WHEEL_SPACE_INDEX]),
                expected_lever_arm, EQUALITY_COMPARISON);
    EXPECT_NEAR(std::abs(calculated_wheel_speeds[BACK_RIGHT_WHEEL_SPACE_INDEX]),
                expected_lever_arm, EQUALITY_COMPARISON);
}


TEST_F(EuclideanToWheelTest, test_conversion_is_linear)
{
    target_euclidean_velocity = {3, 1, 5};
    auto result = euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);

    target_euclidean_velocity = {300, 100, 500};
    auto scaled_result =
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);

    EXPECT_TRUE(TestUtil::equalWithinTolerance(result * 100, scaled_result, 0.001));
}

TEST_F(EuclideanToWheelTest, test_double_convertion)
{
    // Use a pure rotation here: the intentional front-wheel boost only applies to
    // translation, so a translating command is not expected to round-trip.
    target_euclidean_velocity = {0, 0, 5};

    auto wheel_velocity =
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);
    auto calculated_euclidean_velocity =
        euclidean_to_four_wheel.getEuclideanVelocity(wheel_velocity);

    EXPECT_TRUE(TestUtil::equalWithinTolerance(target_euclidean_velocity,
                                               calculated_euclidean_velocity, 0.001));
}

TEST_F(EuclideanToWheelTest, test_horizontal_motion_boosts_front_wheels_by_1_2)
{
    const double front_angle = robot_constants.front_wheel_angle_deg * M_PI / 180.0;
    const double back_angle  = robot_constants.back_wheel_angle_deg * M_PI / 180.0;

    // Pure +X motion: only the front wheels should get the 1.2x factor.
    target_euclidean_velocity = {1, 0, 0};
    calculated_wheel_speeds =
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);

    EXPECT_NEAR(calculated_wheel_speeds[FRONT_RIGHT_WHEEL_SPACE_INDEX],
                1.2 * std::cos(front_angle), EQUALITY_COMPARISON);
    EXPECT_NEAR(calculated_wheel_speeds[FRONT_LEFT_WHEEL_SPACE_INDEX],
                -1.2 * std::cos(front_angle), EQUALITY_COMPARISON);
    EXPECT_NEAR(calculated_wheel_speeds[BACK_LEFT_WHEEL_SPACE_INDEX],
                -std::cos(back_angle), EQUALITY_COMPARISON);
    EXPECT_NEAR(calculated_wheel_speeds[BACK_RIGHT_WHEEL_SPACE_INDEX],
                std::cos(back_angle), EQUALITY_COMPARISON);
}

TEST_F(EuclideanToWheelTest, test_vertical_motion_has_no_front_wheel_boost)
{
    const double front_angle = robot_constants.front_wheel_angle_deg * M_PI / 180.0;
    const double back_angle  = robot_constants.back_wheel_angle_deg * M_PI / 180.0;

    // Pure +Y motion: the factor is 1.0, so no wheel is boosted.
    target_euclidean_velocity = {0, 1, 0};
    calculated_wheel_speeds =
        euclidean_to_four_wheel.getWheelVelocity(target_euclidean_velocity);

    EXPECT_NEAR(calculated_wheel_speeds[FRONT_RIGHT_WHEEL_SPACE_INDEX],
                std::sin(front_angle), EQUALITY_COMPARISON);
    EXPECT_NEAR(calculated_wheel_speeds[FRONT_LEFT_WHEEL_SPACE_INDEX],
                std::sin(front_angle), EQUALITY_COMPARISON);
    EXPECT_NEAR(calculated_wheel_speeds[BACK_LEFT_WHEEL_SPACE_INDEX],
                -std::sin(back_angle), EQUALITY_COMPARISON);
    EXPECT_NEAR(calculated_wheel_speeds[BACK_RIGHT_WHEEL_SPACE_INDEX],
                -std::sin(back_angle), EQUALITY_COMPARISON);
}

TEST_F(EuclideanToWheelTest, test_velocity_no_ramping)
{
    auto allowable_delta_wheel_velocity =
        static_cast<double>(robot_constants.motor_max_acceleration_m_per_s_2) *
        time_to_ramp;
    auto max_allowable_wheel_velocity =
        static_cast<double>(robot_constants.robot_max_speed_m_per_s);

    current_wheel_velocity = {0, 0, 0, 0};

    auto target_wheel_velocity_coefficient = allowable_delta_wheel_velocity * 0.9;

    target_wheel_velocity = {
        target_wheel_velocity_coefficient, target_wheel_velocity_coefficient,
        target_wheel_velocity_coefficient, target_wheel_velocity_coefficient};

    auto ramped_wheel_velocity = euclidean_to_four_wheel.rampWheelVelocity(
        current_wheel_velocity, target_wheel_velocity, time_to_ramp);

    EXPECT_LE((ramped_wheel_velocity - current_wheel_velocity).cwiseAbs().maxCoeff(),
              allowable_delta_wheel_velocity);

    EXPECT_LE(ramped_wheel_velocity.cwiseAbs().maxCoeff(), max_allowable_wheel_velocity);
}

TEST_F(EuclideanToWheelTest, test_velocity_delta_ramp)
{
    auto allowable_delta_wheel_velocity =
        static_cast<double>(robot_constants.motor_max_acceleration_m_per_s_2) *
        time_to_ramp;
    auto max_allowable_wheel_velocity =
        static_cast<double>(robot_constants.robot_max_speed_m_per_s);

    current_wheel_velocity = {0, 0, 0, 0};

    auto target_wheel_velocity_coefficient = 5 * allowable_delta_wheel_velocity;

    target_wheel_velocity = {
        target_wheel_velocity_coefficient, target_wheel_velocity_coefficient,
        target_wheel_velocity_coefficient, target_wheel_velocity_coefficient};

    auto ramped_wheel_velocity = euclidean_to_four_wheel.rampWheelVelocity(
        current_wheel_velocity, target_wheel_velocity, time_to_ramp);

    WheelSpace_t expected_wheel_velocity = {
        allowable_delta_wheel_velocity, allowable_delta_wheel_velocity,
        allowable_delta_wheel_velocity, allowable_delta_wheel_velocity};

    EXPECT_TRUE(TestUtil::equalWithinTolerance(ramped_wheel_velocity,
                                               expected_wheel_velocity, 0.001));

    EXPECT_LE((ramped_wheel_velocity - current_wheel_velocity).cwiseAbs().maxCoeff(),
              allowable_delta_wheel_velocity);

    EXPECT_LE(ramped_wheel_velocity.cwiseAbs().maxCoeff(), max_allowable_wheel_velocity);
}

TEST_F(EuclideanToWheelTest, test_velocity_total_ramp)
{
    auto allowable_delta_wheel_velocity =
        static_cast<double>(robot_constants.motor_max_acceleration_m_per_s_2) *
        time_to_ramp;
    auto max_allowable_wheel_velocity =
        static_cast<double>(robot_constants.robot_max_speed_m_per_s);

    auto current_speed = max_allowable_wheel_velocity * 0.95;

    current_wheel_velocity = {current_speed, current_speed, current_speed, current_speed};

    auto target_wheel_velocity_coefficient = allowable_delta_wheel_velocity;

    target_wheel_velocity = {current_speed + target_wheel_velocity_coefficient,
                             current_speed + target_wheel_velocity_coefficient,
                             current_speed + target_wheel_velocity_coefficient,
                             current_speed + target_wheel_velocity_coefficient};

    auto ramped_wheel_velocity = euclidean_to_four_wheel.rampWheelVelocity(
        current_wheel_velocity, target_wheel_velocity, time_to_ramp);

    WheelSpace_t expected_wheel_velocity = {
        max_allowable_wheel_velocity, max_allowable_wheel_velocity,
        max_allowable_wheel_velocity, max_allowable_wheel_velocity};

    EXPECT_TRUE(TestUtil::equalWithinTolerance(ramped_wheel_velocity,
                                               expected_wheel_velocity, 0.001));

    EXPECT_LE((ramped_wheel_velocity - current_wheel_velocity).cwiseAbs().maxCoeff(),
              allowable_delta_wheel_velocity);

    EXPECT_LE(ramped_wheel_velocity.cwiseAbs().maxCoeff(), max_allowable_wheel_velocity);
}

TEST_F(EuclideanToWheelTest, test_velocity_both_ramps)
{
    auto allowable_delta_wheel_velocity =
        static_cast<double>(robot_constants.motor_max_acceleration_m_per_s_2) *
        time_to_ramp;
    auto max_allowable_wheel_velocity =
        static_cast<double>(robot_constants.robot_max_speed_m_per_s);

    auto current_speed = max_allowable_wheel_velocity * 0.95;

    current_wheel_velocity = {current_speed, current_speed, current_speed, current_speed};

    auto target_wheel_velocity_coefficient = 5 * allowable_delta_wheel_velocity;

    target_wheel_velocity = {current_speed + target_wheel_velocity_coefficient,
                             current_speed + target_wheel_velocity_coefficient,
                             current_speed + target_wheel_velocity_coefficient,
                             current_speed + target_wheel_velocity_coefficient};

    auto ramped_wheel_velocity = euclidean_to_four_wheel.rampWheelVelocity(
        current_wheel_velocity, target_wheel_velocity, time_to_ramp);

    WheelSpace_t expected_wheel_velocity = {
        max_allowable_wheel_velocity, max_allowable_wheel_velocity,
        max_allowable_wheel_velocity, max_allowable_wheel_velocity};

    EXPECT_TRUE(TestUtil::equalWithinTolerance(ramped_wheel_velocity,
                                               expected_wheel_velocity, 0.001));

    EXPECT_LE((ramped_wheel_velocity - current_wheel_velocity).cwiseAbs().maxCoeff(),
              allowable_delta_wheel_velocity);

    EXPECT_LE(ramped_wheel_velocity.cwiseAbs().maxCoeff(), max_allowable_wheel_velocity);
}
