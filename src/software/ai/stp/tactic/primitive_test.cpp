#include <gtest/gtest.h>

#include "proto/message_translation/tbots_protobuf.h"
#include "shared/robot_constants.h"
#include "software/ai/stp/tactic/move_primitive.h"
#include "software/ai/stp/tactic/stop_primitive.h"
#include "software/ai/stp/tactic/test_trajectory_primitive.h"
#include "software/ai/navigator/trajectory/test_trajectories/circle_trajectory.h"
#include "software/ai/navigator/trajectory/test_trajectories/figure_eight_trajectory.h"
#include "software/ai/navigator/trajectory/test_trajectories/square_trajectory.h"
#include "software/geom/algorithms/contains.h"
#include "software/test_util/test_util.h"

class PrimitiveTest : public testing::Test
{
   public:
    PrimitiveTest()
    {
        TestUtil::setFriendlyRobotPositions(world, {Point(0, 0)},
                                            Timestamp::fromSeconds(0));
    }

   protected:
    robot_constants::RobotConstants robot_constants =
        robot_constants::createRobotConstants();
    Robot robot                  = TestUtil::createRobotAtPos(Point(0, 0));
    std::shared_ptr<World> world = TestUtil::createBlankTestingWorld();
    RobotNavigationObstacleFactory obstacle_factory =
        RobotNavigationObstacleFactory(TbotsProto::RobotNavigationObstacleConfig());
};

TEST_F(PrimitiveTest, test_create_move_primitive)
{
    const Point destination(-4, 1);

    std::shared_ptr<MovePrimitive> move_primitive = std::make_shared<MovePrimitive>(
        robot, destination, Angle::threeQuarter(),
        TbotsProto::MaxAllowedSpeedMode::PHYSICAL_LIMIT,
        TbotsProto::ObstacleAvoidanceMode::SAFE, TbotsProto::DribblerMode::INDEFINITE,
        TbotsProto::BallCollisionType::AVOID, AutoChipOrKick(), std::optional<double>());

    EXPECT_GT(move_primitive->getEstimatedPrimitiveCost(), 0.0);

    auto [trajectory_path_opt, move_primitive_msg] =
        move_primitive->generatePrimitiveProtoMessage(*world, {}, {}, obstacle_factory);

    EXPECT_NE(trajectory_path_opt, std::nullopt);
    ASSERT_TRUE(move_primitive_msg->has_move());
    auto generated_destination =
        move_primitive_msg->move().xy_traj_params().destination();
    EXPECT_EQ(generated_destination.x_meters(), destination.x());
    EXPECT_EQ(generated_destination.y_meters(), destination.y());
    EXPECT_EQ(move_primitive_msg->move().w_traj_params().final_angle().radians(),
              Angle::threeQuarter().toRadians());
    EXPECT_EQ(move_primitive_msg->move().dribbler_mode(),
              TbotsProto::DribblerMode::INDEFINITE);
    EXPECT_EQ(move_primitive_msg->move().auto_chip_or_kick().autochip_distance_meters(),
              0.0);
    EXPECT_EQ(move_primitive_msg->move().auto_chip_or_kick().autokick_speed_m_per_s(),
              0.0);
    EXPECT_EQ(move_primitive_msg->move().xy_traj_params().max_speed_mode(),
              TbotsProto::MaxAllowedSpeedMode::PHYSICAL_LIMIT);
}

TEST_F(PrimitiveTest, test_create_move_primitive_with_sub_destination)
{
    // Add friendly defense area as a motion constraint and path plan around it
    const Point start(-4, -1.5);
    const Point destination(-4, 1.5);

    robot.updateState(
        RobotState(start, Vector(0, 0), Angle::zero(), AngularVelocity::zero()),
        Timestamp::fromSeconds(0.0));

    std::shared_ptr<MovePrimitive> primitive = std::make_shared<MovePrimitive>(
        robot, destination, Angle::threeQuarter(),
        TbotsProto::MaxAllowedSpeedMode::STOP_COMMAND,
        TbotsProto::ObstacleAvoidanceMode::SAFE, TbotsProto::DribblerMode::INDEFINITE,
        TbotsProto::BallCollisionType::AVOID, AutoChipOrKick(), std::optional<double>());

    EXPECT_GT(primitive->getEstimatedPrimitiveCost(), 0.0);

    auto [trajectory_path_opt, move_primitive_msg] =
        primitive->generatePrimitiveProtoMessage(
            *world, {TbotsProto::MotionConstraint::FRIENDLY_DEFENSE_AREA}, {},
            obstacle_factory);

    EXPECT_NE(trajectory_path_opt, std::nullopt);
    ASSERT_TRUE(move_primitive_msg->has_move());
    TbotsProto::MovePrimitive move_primitive          = move_primitive_msg->move();
    TbotsProto::TrajectoryPathParams2D xy_traj_params = move_primitive.xy_traj_params();
    auto generated_destination                        = xy_traj_params.destination();
    EXPECT_EQ(generated_destination.x_meters(), destination.x());
    EXPECT_EQ(generated_destination.y_meters(), destination.y());

    ASSERT_EQ(xy_traj_params.sub_destinations().size(), 1);
    // Greater than 0 connection time indicating a sub destination
    EXPECT_GT(xy_traj_params.sub_destinations(0).connection_time_s(), 0.0);
    // Sub destination should not be the default (0,0)
    EXPECT_NE(xy_traj_params.sub_destinations(0).sub_destination().x_meters(), 0.0);
    EXPECT_NE(xy_traj_params.sub_destinations(0).sub_destination().y_meters(), 0.0);

    EXPECT_EQ(move_primitive.w_traj_params().final_angle().radians(),
              Angle::threeQuarter().toRadians());
    EXPECT_EQ(move_primitive.dribbler_mode(), TbotsProto::DribblerMode::INDEFINITE);
    EXPECT_EQ(move_primitive.auto_chip_or_kick().autochip_distance_meters(), 0.0);
    EXPECT_EQ(move_primitive.auto_chip_or_kick().autokick_speed_m_per_s(), 0.0);
    EXPECT_EQ(move_primitive.xy_traj_params().max_speed_mode(),
              TbotsProto::MaxAllowedSpeedMode::STOP_COMMAND);
}

TEST_F(PrimitiveTest, test_create_move_primitive_with_autochip)
{
    const Point destination(-4, 1);

    std::shared_ptr<MovePrimitive> move_primitive = std::make_shared<MovePrimitive>(
        robot, destination, Angle::threeQuarter(),
        TbotsProto::MaxAllowedSpeedMode::STOP_COMMAND,
        TbotsProto::ObstacleAvoidanceMode::SAFE, TbotsProto::DribblerMode::OFF,
        TbotsProto::BallCollisionType::AVOID,
        AutoChipOrKick({AutoChipOrKickMode::AUTOCHIP, 2.5}), std::optional<double>());

    EXPECT_GT(move_primitive->getEstimatedPrimitiveCost(), 0.0);

    auto [trajectory_path_opt, move_primitive_msg] =
        move_primitive->generatePrimitiveProtoMessage(*world, {}, {}, obstacle_factory);

    EXPECT_NE(trajectory_path_opt, std::nullopt);
    ASSERT_TRUE(move_primitive_msg->has_move());
    auto generated_destination =
        move_primitive_msg->move().xy_traj_params().destination();
    EXPECT_EQ(generated_destination.x_meters(), destination.x());
    EXPECT_EQ(generated_destination.y_meters(), destination.y());
    EXPECT_EQ(move_primitive_msg->move().w_traj_params().final_angle().radians(),
              Angle::threeQuarter().toRadians());
    EXPECT_EQ(move_primitive_msg->move().dribbler_mode(), TbotsProto::DribblerMode::OFF);
    EXPECT_EQ(move_primitive_msg->move().xy_traj_params().max_speed_mode(),
              TbotsProto::MaxAllowedSpeedMode::STOP_COMMAND);

    ASSERT_TRUE(move_primitive_msg->move().has_auto_chip_or_kick());
    EXPECT_EQ(move_primitive_msg->move().auto_chip_or_kick().autochip_distance_meters(),
              2.5);
}

TEST_F(PrimitiveTest, test_create_move_primitive_with_autokick)
{
    const Point destination(-4, 1);

    std::shared_ptr<MovePrimitive> move_primitive = std::make_shared<MovePrimitive>(
        robot, destination, Angle::threeQuarter(),
        TbotsProto::MaxAllowedSpeedMode::STOP_COMMAND,
        TbotsProto::ObstacleAvoidanceMode::SAFE, TbotsProto::DribblerMode::OFF,
        TbotsProto::BallCollisionType::AVOID,
        AutoChipOrKick({AutoChipOrKickMode::AUTOKICK, 3.5}), std::optional<double>());

    EXPECT_GT(move_primitive->getEstimatedPrimitiveCost(), 0.0);

    auto [trajectory_path_opt, move_primitive_msg] =
        move_primitive->generatePrimitiveProtoMessage(*world, {}, {}, obstacle_factory);

    ASSERT_NE(trajectory_path_opt, std::nullopt);
    ASSERT_TRUE(move_primitive_msg->has_move());
    auto generated_destination =
        move_primitive_msg->move().xy_traj_params().destination();
    EXPECT_EQ(generated_destination.x_meters(), destination.x());
    EXPECT_EQ(generated_destination.y_meters(), destination.y());
    EXPECT_EQ(trajectory_path_opt->getDestination(), destination);

    EXPECT_EQ(move_primitive_msg->move().w_traj_params().final_angle().radians(),
              Angle::threeQuarter().toRadians());
    EXPECT_EQ(move_primitive_msg->move().dribbler_mode(), TbotsProto::DribblerMode::OFF);
    EXPECT_EQ(move_primitive_msg->move().xy_traj_params().max_speed_mode(),
              TbotsProto::MaxAllowedSpeedMode::STOP_COMMAND);

    ASSERT_TRUE(move_primitive_msg->move().has_auto_chip_or_kick());
    EXPECT_EQ(move_primitive_msg->move().auto_chip_or_kick().autokick_speed_m_per_s(),
              3.5);
}

TEST_F(PrimitiveTest, test_destination_outside_of_field)
{
    // Point outside the navigable area should be moved into the field
    const Point destination(6, 0);

    std::shared_ptr<MovePrimitive> move_primitive = std::make_shared<MovePrimitive>(
        robot, destination, Angle::threeQuarter(),
        TbotsProto::MaxAllowedSpeedMode::STOP_COMMAND,
        TbotsProto::ObstacleAvoidanceMode::SAFE, TbotsProto::DribblerMode::OFF,
        TbotsProto::BallCollisionType::AVOID,
        AutoChipOrKick({AutoChipOrKickMode::AUTOKICK, 3.5}), std::optional<double>());

    auto [trajectory_path_opt, move_primitive_msg] =
        move_primitive->generatePrimitiveProtoMessage(*world, {}, {}, obstacle_factory);

    ASSERT_TRUE(move_primitive_msg->has_move());
    Point generated_destination =
        createPoint(move_primitive_msg->move().xy_traj_params().destination());
    EXPECT_TRUE(contains(world->field().fieldBoundary(), generated_destination));
}

TEST_F(PrimitiveTest, test_create_stop_primitive)
{
    StopPrimitive stop_primitive;
    EXPECT_EQ(stop_primitive.getEstimatedPrimitiveCost(), 0.0);

    auto [trajectory_path_opt, move_primitive_msg] =
        stop_primitive.generatePrimitiveProtoMessage(*world, {}, {}, obstacle_factory);
    EXPECT_TRUE(move_primitive_msg->has_stop());
    EXPECT_EQ(trajectory_path_opt, std::nullopt);
}

TEST_F(PrimitiveTest, test_create_test_trajectory_primitive)
{
    const CircleTrajectory circle(Point(1, 2), 0.5, Angle::quarter(), 2.0);
    TestTrajectoryPrimitive primitive(circle);

    EXPECT_GT(primitive.getEstimatedPrimitiveCost(), 0.0);

    auto [trajectory_path_opt, primitive_msg] =
        primitive.generatePrimitiveProtoMessage(*world, {}, {}, obstacle_factory);
    EXPECT_EQ(trajectory_path_opt, std::nullopt);
    ASSERT_TRUE(primitive_msg->has_test_trajectory());

    const auto& test_trajectory = primitive_msg->test_trajectory();
    ASSERT_TRUE(test_trajectory.has_circle());
    EXPECT_EQ(test_trajectory.circle().orientation_mode(),
              TbotsProto::CircleTrajectory::FIXED_ORIENTATION);
    EXPECT_EQ(test_trajectory.circle().center().x_meters(), 1.0);
    EXPECT_EQ(test_trajectory.circle().center().y_meters(), 2.0);
    EXPECT_EQ(test_trajectory.circle().radius_meters(), 0.5);
    EXPECT_EQ(test_trajectory.circle().start_angle().radians(), Angle::quarter().toRadians());
    EXPECT_EQ(test_trajectory.circle().angular_speed_rad_per_s(), 2.0);

    auto parsed_trajectory = createTestTrajectoryFromParams(test_trajectory);
    ASSERT_NE(parsed_trajectory, nullptr);
    EXPECT_NEAR(parsed_trajectory->getTotalTime(), circle.getTotalTime(), 1e-9);
    const Point parsed_position = parsed_trajectory->getPosition(0.25);
    const Point expected_position = circle.getPosition(0.25);
    EXPECT_NEAR(parsed_position.x(), expected_position.x(), 1e-9);
    EXPECT_NEAR(parsed_position.y(), expected_position.y(), 1e-9);
}

TEST_F(PrimitiveTest, test_create_square_test_trajectory_primitive)
{
    const SquareTrajectory square(
        Point(1, 2), 1.5, 1u, KinematicConstraints(2.0, 4.0, 4.0),
        TbotsProto::SquareTrajectory::TURN_90_DEGREES_AT_CORNERS);
    TestTrajectoryPrimitive primitive(square);

    EXPECT_GT(primitive.getEstimatedPrimitiveCost(), 0.0);

    auto [trajectory_path_opt, primitive_msg] =
        primitive.generatePrimitiveProtoMessage(*world, {}, {}, obstacle_factory);
    EXPECT_EQ(trajectory_path_opt, std::nullopt);
    ASSERT_TRUE(primitive_msg->has_test_trajectory());

    const auto& test_trajectory = primitive_msg->test_trajectory();
    ASSERT_TRUE(test_trajectory.has_square());
    EXPECT_EQ(test_trajectory.square().orientation_mode(),
              TbotsProto::SquareTrajectory::TURN_90_DEGREES_AT_CORNERS);
    EXPECT_EQ(test_trajectory.square().center().x_meters(), 1.0);
    EXPECT_EQ(test_trajectory.square().center().y_meters(), 2.0);
    EXPECT_EQ(test_trajectory.square().side_length_meters(), 1.5);
    EXPECT_EQ(test_trajectory.square().start_corner(), 1u);

    auto parsed_trajectory = createTestTrajectoryFromParams(test_trajectory);
    ASSERT_NE(parsed_trajectory, nullptr);
    EXPECT_NEAR(parsed_trajectory->getTotalTime(), square.getTotalTime(), 1e-9);
    const Point parsed_position = parsed_trajectory->getPosition(0.75);
    const Point expected_position = square.getPosition(0.75);
    EXPECT_NEAR(parsed_position.x(), expected_position.x(), 1e-9);
    EXPECT_NEAR(parsed_position.y(), expected_position.y(), 1e-9);
}

TEST_F(PrimitiveTest, test_create_figure_eight_test_trajectory_primitive)
{
    const FigureEightTrajectory figure_eight(
        Point(1, 2), 0.75, Angle::quarter(), 2.0, 1.0,
        TbotsProto::FigureEightTrajectory::FACE_DRIVING_DIRECTION);
    TestTrajectoryPrimitive primitive(figure_eight);

    EXPECT_GT(primitive.getEstimatedPrimitiveCost(), 0.0);

    auto [trajectory_path_opt, primitive_msg] =
        primitive.generatePrimitiveProtoMessage(*world, {}, {}, obstacle_factory);
    EXPECT_EQ(trajectory_path_opt, std::nullopt);
    ASSERT_TRUE(primitive_msg->has_test_trajectory());

    const auto& test_trajectory = primitive_msg->test_trajectory();
    ASSERT_TRUE(test_trajectory.has_figure_eight());
    EXPECT_EQ(test_trajectory.figure_eight().orientation_mode(),
              TbotsProto::FigureEightTrajectory::FACE_DRIVING_DIRECTION);
    EXPECT_EQ(test_trajectory.figure_eight().center().x_meters(), 1.0);
    EXPECT_EQ(test_trajectory.figure_eight().center().y_meters(), 2.0);
    EXPECT_EQ(test_trajectory.figure_eight().radius_meters(), 0.75);
    EXPECT_EQ(test_trajectory.figure_eight().start_angle().radians(),
              Angle::quarter().toRadians());

    auto parsed_trajectory = createTestTrajectoryFromParams(test_trajectory);
    ASSERT_NE(parsed_trajectory, nullptr);
    EXPECT_NEAR(parsed_trajectory->getTotalTime(), figure_eight.getTotalTime(), 1e-9);
    const Point parsed_position = parsed_trajectory->getPosition(0.25);
    const Point expected_position = figure_eight.getPosition(0.25);
    EXPECT_NEAR(parsed_position.x(), expected_position.x(), 1e-9);
    EXPECT_NEAR(parsed_position.y(), expected_position.y(), 1e-9);
}
