#include "software/ai/navigator/trajectory/test_trajectories/circle_trajectory.h"

#include <gtest/gtest.h>

#include "software/test_util/test_util.h"

TEST(CircleTrajectoryTest, starts_on_circle_and_returns_after_one_loop)
{
    const Point center(1.0, -2.0);
    const double radius = 0.75;
    const CircleTrajectory trajectory(center, radius, Angle::zero(), M_PI);

    const Point start_position = trajectory.getPosition(0.0);
    EXPECT_NEAR(start_position.x(), center.x() + radius, 1e-9);
    EXPECT_NEAR(start_position.y(), center.y(), 1e-9);
    EXPECT_NEAR(trajectory.getTotalTime(), 2.0, 1e-9);

    const Point end_position = trajectory.getPosition(trajectory.getTotalTime());
    EXPECT_NEAR(end_position.x(), start_position.x(), 1e-9);
    EXPECT_NEAR(end_position.y(), start_position.y(), 1e-9);
}

TEST(CircleTrajectoryTest, computes_position_velocity_and_acceleration)
{
    const Point center(0.0, 0.0);
    const double radius = 2.0;
    const double angular_speed = M_PI / 2.0;
    const CircleTrajectory trajectory(center, radius, Angle::zero(), angular_speed);

    const Point position = trajectory.getPosition(1.0);
    EXPECT_NEAR(position.x(), 0.0, 1e-9);
    EXPECT_NEAR(position.y(), 2.0, 1e-9);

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

TEST(CircleTrajectoryTest, respects_kinematic_constraints_and_starts_at_rest)
{
    const KinematicConstraints constraints(2.0, 4.0, 4.0);
    const double radius = 1.0;
    const CircleTrajectory trajectory(Point(0, 0), radius, Point(radius, 0),
                                      constraints);

    const double angular_speed = trajectory.getAngularSpeed();
    EXPECT_LE(std::abs(angular_speed) * radius, constraints.getMaxVelocity() + 1e-9);
    EXPECT_LE(angular_speed * angular_speed * radius,
              constraints.getMaxAcceleration() + 1e-9);

    EXPECT_GT(trajectory.getAngularAcceleration(), 0.0);
    const Vector start_velocity = trajectory.getVelocity(0.0);
    EXPECT_NEAR(start_velocity.x(), 0.0, 1e-9);
    EXPECT_NEAR(start_velocity.y(), 0.0, 1e-9);
    const Vector end_velocity = trajectory.getVelocity(trajectory.getTotalTime());
    EXPECT_NEAR(end_velocity.x(), 0.0, 1e-9);
    EXPECT_NEAR(end_velocity.y(), 0.0, 1e-9);

    // The trajectory stays on the circle throughout.
    for (double t = 0.0; t <= trajectory.getTotalTime(); t += 0.05)
    {
        const Point p = trajectory.getPosition(t);
        EXPECT_NEAR(std::hypot(p.x(), p.y()), radius, 1e-9);
    }
}

TEST(CircleTrajectoryTest, bounding_box_contains_circle)
{
    const CircleTrajectory trajectory(Point(1.0, 2.0), 0.5, 1.0);
    const auto boxes = trajectory.getBoundingBoxes();
    ASSERT_EQ(boxes.size(), 1u);
    EXPECT_TRUE(TestUtil::equalWithinTolerance(
        boxes[0], Rectangle(Point(0.5, 1.5), Point(1.5, 2.5)), 1e-9));
}

TEST(CircleTrajectoryTest, angular_trajectory_can_hold_fixed_orientation)
{
    const CircleTrajectory trajectory(Point(1.0, 2.0), 0.5, Angle::zero(), M_PI);
    const Angle initial_orientation = Angle::quarter();
    auto angular_trajectory = trajectory.createAngularTrajectory(
        initial_orientation, AngularVelocity::fromRadians(10.0),
        AngularAcceleration::fromRadians(30.0),
        AngularAcceleration::fromRadians(30.0));

    ASSERT_NE(angular_trajectory, nullptr);
    EXPECT_NEAR(angular_trajectory->getPosition(0.5).minDiff(initial_orientation).toRadians(),
                0.0, 1e-9);
    EXPECT_NEAR(angular_trajectory->getVelocity(0.5).toRadians(), 0.0, 1e-9);
    EXPECT_NEAR(angular_trajectory->getAcceleration(0.5).toRadians(), 0.0, 1e-9);
    EXPECT_NEAR(angular_trajectory->getTotalTime(), trajectory.getTotalTime(), 1e-9);
}

TEST(CircleTrajectoryTest, angular_trajectory_can_face_driving_direction)
{
    const CircleTrajectory trajectory(
        Point(0.0, 0.0), 1.0, Angle::zero(), M_PI / 2.0, 0.0,
        TbotsProto::CircleTrajectory::FACE_DRIVING_DIRECTION);
    auto angular_trajectory = trajectory.createAngularTrajectory(
        Angle::zero(), AngularVelocity::fromRadians(10.0),
        AngularAcceleration::fromRadians(30.0),
        AngularAcceleration::fromRadians(30.0));

    ASSERT_NE(angular_trajectory, nullptr);
    // At theta = 0 counter-clockwise motion is along +y (90 degrees).
    EXPECT_NEAR(angular_trajectory->getPosition(0.0).minDiff(Angle::quarter()).toRadians(),
                0.0, 1e-9);
    // At t = 1 theta = pi / 2, so the tangent points along -x (180 degrees).
    EXPECT_NEAR(angular_trajectory->getPosition(1.0).minDiff(Angle::half()).toRadians(),
                0.0, 1e-9);
    EXPECT_NEAR(angular_trajectory->getVelocity(1.0).toRadians(), M_PI / 2.0, 1e-9);
}
