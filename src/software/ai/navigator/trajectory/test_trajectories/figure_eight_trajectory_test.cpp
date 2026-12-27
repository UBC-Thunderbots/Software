#include "software/ai/navigator/trajectory/test_trajectories/figure_eight_trajectory.h"

#include <gtest/gtest.h>

#include "software/test_util/test_util.h"

TEST(FigureEightTrajectoryTest, starts_at_right_lobe_and_returns_after_one_loop)
{
    const Point center(1.0, -2.0);
    const double radius = 0.75;
    const FigureEightTrajectory trajectory(center, radius, Angle::zero(), M_PI);

    const Point start_position = trajectory.getPosition(0.0);
    EXPECT_NEAR(start_position.x(), center.x() + radius, 1e-9);
    EXPECT_NEAR(start_position.y(), center.y(), 1e-9);
    EXPECT_NEAR(trajectory.getTotalTime(), 2.0, 1e-9);

    const Point end_position = trajectory.getPosition(trajectory.getTotalTime());
    EXPECT_NEAR(end_position.x(), start_position.x(), 1e-9);
    EXPECT_NEAR(end_position.y(), start_position.y(), 1e-9);
}

TEST(FigureEightTrajectoryTest, computes_position_velocity_and_acceleration)
{
    const Point center(0.0, 0.0);
    const double radius = 2.0;
    const double angular_speed = 1.0;
    const FigureEightTrajectory trajectory(center, radius, Angle::zero(),
                                           angular_speed);

    // At theta = pi / 2 the trajectory passes through the center.
    const Point middle = trajectory.getPosition(trajectory.getTotalTime() / 4.0);
    EXPECT_NEAR(middle.x(), center.x(), 1e-9);
    EXPECT_NEAR(middle.y(), center.y(), 1e-9);

    // At theta = pi it reaches the left lobe.
    const Point opposite = trajectory.getPosition(trajectory.getTotalTime() / 2.0);
    EXPECT_NEAR(opposite.x(), center.x() - radius, 1e-9);
    EXPECT_NEAR(opposite.y(), center.y(), 1e-9);

    const Vector velocity = trajectory.getVelocity(0.0);
    EXPECT_NEAR(velocity.x(), 0.0, 1e-9);
    EXPECT_NEAR(velocity.y(), radius * angular_speed, 1e-9);

    const Vector acceleration = trajectory.getAcceleration(0.0);
    EXPECT_NEAR(acceleration.x(), -radius * angular_speed * angular_speed, 1e-9);
    EXPECT_NEAR(acceleration.y(), 0.0, 1e-9);

    const Vector end_velocity = trajectory.getVelocity(trajectory.getTotalTime());
    EXPECT_NEAR(end_velocity.x(), 0.0, 1e-9);
    EXPECT_NEAR(end_velocity.y(), 0.0, 1e-9);
}

TEST(FigureEightTrajectoryTest, respects_kinematic_constraints_and_starts_at_rest)
{
    const KinematicConstraints constraints(2.0, 4.0, 4.0);
    const double radius = 1.0;
    const FigureEightTrajectory trajectory(Point(0, 0), radius,
                                           Point(radius, 0), constraints);

    EXPECT_GT(trajectory.getTotalTime(), 0.0);
    EXPECT_GT(trajectory.getAngularSpeed(), 0.0);
    EXPECT_GT(trajectory.getAngularAcceleration(), 0.0);

    const Vector start_velocity = trajectory.getVelocity(0.0);
    EXPECT_NEAR(start_velocity.x(), 0.0, 1e-9);
    EXPECT_NEAR(start_velocity.y(), 0.0, 1e-9);
    const Vector end_velocity = trajectory.getVelocity(trajectory.getTotalTime());
    EXPECT_NEAR(end_velocity.x(), 0.0, 1e-9);
    EXPECT_NEAR(end_velocity.y(), 0.0, 1e-9);

    for (double t = 0.0; t <= trajectory.getTotalTime(); t += 0.01)
    {
        const Point p = trajectory.getPosition(t);
        EXPECT_LE(std::abs(p.x()), radius + 1e-9);
        EXPECT_LE(std::abs(p.y()), radius / 2.0 + 1e-9);

        const Vector velocity = trajectory.getVelocity(t);
        EXPECT_LE(velocity.length(), constraints.getMaxVelocity() + 1e-6);

        const Vector acceleration = trajectory.getAcceleration(t);
        EXPECT_LE(acceleration.length(), constraints.getMaxAcceleration() + 1e-6);
    }
}

TEST(FigureEightTrajectoryTest, bounding_box_contains_figure_eight)
{
    const FigureEightTrajectory trajectory(Point(1.0, 2.0), 0.5, 1.0);
    const auto boxes = trajectory.getBoundingBoxes();
    ASSERT_EQ(boxes.size(), 1u);
    EXPECT_TRUE(TestUtil::equalWithinTolerance(
        boxes[0], Rectangle(Point(0.5, 1.75), Point(1.5, 2.25)), 1e-9));
}

TEST(FigureEightTrajectoryTest, angular_trajectory_can_hold_fixed_orientation)
{
    const FigureEightTrajectory trajectory(Point(0.0, 0.0), 1.0, Angle::zero(),
                                           M_PI);
    const Angle initial_orientation = Angle::half();
    auto angular_trajectory = trajectory.createAngularTrajectory(
        initial_orientation, AngularVelocity::fromRadians(10.0),
        AngularAcceleration::fromRadians(30.0),
        AngularAcceleration::fromRadians(30.0));

    ASSERT_NE(angular_trajectory, nullptr);
    EXPECT_NEAR(
        angular_trajectory->getPosition(0.5).minDiff(initial_orientation).toRadians(),
        0.0, 1e-9);
    EXPECT_NEAR(angular_trajectory->getVelocity(0.5).toRadians(), 0.0, 1e-9);
}

TEST(FigureEightTrajectoryTest, angular_trajectory_can_face_driving_direction)
{
    const FigureEightTrajectory trajectory(
        Point(0.0, 0.0), 1.0, Angle::zero(), M_PI / 2.0, 0.0,
        TbotsProto::FigureEightTrajectory::FACE_DRIVING_DIRECTION);
    auto angular_trajectory = trajectory.createAngularTrajectory(
        Angle::zero(), AngularVelocity::fromRadians(10.0),
        AngularAcceleration::fromRadians(30.0),
        AngularAcceleration::fromRadians(30.0));

    ASSERT_NE(angular_trajectory, nullptr);
    // At theta = 0 the trajectory moves along +y.
    EXPECT_NEAR(
        angular_trajectory->getPosition(0.0).minDiff(Angle::quarter()).toRadians(), 0.0,
        1e-9);
    // At t = 1 theta = pi / 2, when the velocity points down-left (-3pi/4).
    EXPECT_NEAR(angular_trajectory->getPosition(1.0)
                    .minDiff(Angle::fromRadians(-3.0 * M_PI / 4.0))
                    .toRadians(),
                0.0, 1e-9);
    EXPECT_NEAR(angular_trajectory->getVelocity(0.0).toRadians(), M_PI / 2.0, 1e-9);
}
