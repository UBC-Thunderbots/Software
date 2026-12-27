#include "software/ai/navigator/trajectory/test_trajectories/square_trajectory.h"

#include <gtest/gtest.h>

#include "software/test_util/test_util.h"

TEST(SquareTrajectoryTest, starts_at_corner_and_returns_after_one_loop)
{
    const Point center(1.0, -2.0);
    const double side_length = 2.0;
    const KinematicConstraints constraints(2.0, 4.0, 4.0);
    const Point start_position(center.x() - side_length / 2.0,
                               center.y() - side_length / 2.0);
    const SquareTrajectory trajectory(center, side_length, start_position, constraints);

    EXPECT_EQ(trajectory.getStartCorner(), 0u);
    EXPECT_GT(trajectory.getTotalTime(), 0.0);

    const Point start = trajectory.getPosition(0.0);
    EXPECT_NEAR(start.x(), start_position.x(), 1e-9);
    EXPECT_NEAR(start.y(), start_position.y(), 1e-9);

    const Point end = trajectory.getPosition(trajectory.getTotalTime());
    EXPECT_NEAR(end.x(), start_position.x(), 1e-9);
    EXPECT_NEAR(end.y(), start_position.y(), 1e-9);

    const Vector start_velocity = trajectory.getVelocity(0.0);
    EXPECT_NEAR(start_velocity.x(), 0.0, 1e-9);
    EXPECT_NEAR(start_velocity.y(), 0.0, 1e-9);
    const Vector end_velocity = trajectory.getVelocity(trajectory.getTotalTime());
    EXPECT_NEAR(end_velocity.x(), 0.0, 1e-9);
    EXPECT_NEAR(end_velocity.y(), 0.0, 1e-9);
}

TEST(SquareTrajectoryTest, stops_at_each_corner)
{
    const Point center(0.0, 0.0);
    const double side_length = 1.0;
    const KinematicConstraints constraints(1.0, 2.0, 2.0);
    const SquareTrajectory trajectory(center, side_length, 0u, constraints);

    const double half = side_length / 2.0;
    const Point expected_corners[] = {
        Point(-half, -half), Point(half, -half), Point(half, half), Point(-half, half)};

    const double edge_time = trajectory.getTotalTime() / 4.0;
    for (unsigned int i = 0; i < 4; ++i)
    {
        const Point corner = trajectory.getPosition(static_cast<double>(i) * edge_time);
        EXPECT_NEAR(corner.x(), expected_corners[i].x(), 1e-6);
        EXPECT_NEAR(corner.y(), expected_corners[i].y(), 1e-6);

        const Vector velocity =
            trajectory.getVelocity(static_cast<double>(i) * edge_time);
        EXPECT_NEAR(velocity.length(), 0.0, 1e-6);
    }
}

TEST(SquareTrajectoryTest, respects_kinematic_constraints)
{
    const KinematicConstraints constraints(1.5, 3.0, 3.0);
    const double side_length = 2.0;
    const SquareTrajectory trajectory(Point(0, 0), side_length, 0u, constraints);

    for (double t = 0.0; t <= trajectory.getTotalTime(); t += 0.01)
    {
        const Vector velocity = trajectory.getVelocity(t);
        EXPECT_LE(velocity.length(), constraints.getMaxVelocity() + 1e-6);

        const Vector acceleration = trajectory.getAcceleration(t);
        if (acceleration.length() > 1e-9)
        {
            EXPECT_LE(acceleration.length(),
                      std::max(constraints.getMaxAcceleration(),
                               constraints.getMaxDeceleration()) +
                          1e-6);
        }

        const Point position = trajectory.getPosition(t);
        EXPECT_LE(std::abs(position.x()), side_length / 2.0 + 1e-9);
        EXPECT_LE(std::abs(position.y()), side_length / 2.0 + 1e-9);
    }
}

TEST(SquareTrajectoryTest, bounding_box_contains_square)
{
    const SquareTrajectory trajectory(Point(1.0, 2.0), 2.0, 0u,
                                      KinematicConstraints(1.0, 1.0, 1.0));
    const auto boxes = trajectory.getBoundingBoxes();
    ASSERT_EQ(boxes.size(), 1u);
    EXPECT_TRUE(TestUtil::equalWithinTolerance(
        boxes[0], Rectangle(Point(0.0, 1.0), Point(2.0, 3.0)), 1e-9));
}

TEST(SquareTrajectoryTest, angular_trajectory_can_hold_fixed_orientation)
{
    const SquareTrajectory trajectory(Point(1.0, 2.0), 1.0, 0u,
                                      KinematicConstraints(1.0, 1.0, 1.0));
    const Angle initial_orientation = Angle::threeQuarter();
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

TEST(SquareTrajectoryTest, angular_trajectory_turns_90_degrees_at_each_corner)
{
    const SquareTrajectory trajectory(
        Point(0.0, 0.0), 1.0, 0u, KinematicConstraints(2.0, 4.0, 4.0),
        TbotsProto::SquareTrajectory::TURN_90_DEGREES_AT_CORNERS);
    auto angular_trajectory = trajectory.createAngularTrajectory(
        Angle::threeQuarter(), AngularVelocity::fromRadians(10.0),
        AngularAcceleration::fromRadians(30.0),
        AngularAcceleration::fromRadians(30.0));

    ASSERT_NE(angular_trajectory, nullptr);
    const double edge_time = trajectory.getTotalTime() / 4.0;

    EXPECT_NEAR(angular_trajectory->getPosition(0.0).minDiff(Angle::zero()).toRadians(),
                0.0, 1e-9);
    EXPECT_NEAR(
        angular_trajectory->getPosition(edge_time).minDiff(Angle::quarter()).toRadians(),
        0.0, 1e-9);
    EXPECT_NEAR(
        angular_trajectory->getPosition(2.0 * edge_time).minDiff(Angle::half()).toRadians(),
        0.0, 1e-9);
    EXPECT_NEAR(angular_trajectory->getPosition(3.0 * edge_time)
                    .minDiff(Angle::threeQuarter())
                    .toRadians(),
                0.0, 1e-9);
    EXPECT_NEAR(angular_trajectory->getPosition(4.0 * edge_time)
                    .minDiff(Angle::zero())
                    .toRadians(),
                0.0, 1e-9);

    for (double t = 0.0; t <= angular_trajectory->getTotalTime(); t += 0.01)
    {
        EXPECT_LE(std::abs(angular_trajectory->getVelocity(t).toRadians()), 10.0 + 1e-6);
        EXPECT_LE(
            std::abs(angular_trajectory->getAcceleration(t).toRadians()), 30.0 + 1e-6);
    }
}
