#include "software/ai/stp/tactic/pivot_kick/pivot_kick_fsm.h"

#include <gtest/gtest.h>

#include "software/test_util/test_util.h"

TEST(PivotKickFSMTest, test_transitions)
{
    std::shared_ptr<World> world = ::TestUtil::createBlankTestingWorld();
    Robot robot                  = ::TestUtil::createRobotAtPos(Point(-2, -3));
    PivotKickFSM::ControlParams control_params{
        .kick_origin       = Point(-2, 1.5),
        .kick_direction    = Angle::threeQuarter(),
        .auto_chip_or_kick = {AutoChipOrKickMode::AUTOKICK, 1.2}};

    FSM<PivotKickFSM> fsm{PivotKickFSM(std::make_shared<TbotsProto::AiConfig>()),
                          DribbleFSM(std::make_shared<TbotsProto::AiConfig>())};

    // Start in DribbleFSM
    EXPECT_TRUE(fsm.is(boost::sml::state<PivotKickFSM::StartState>));

    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    EXPECT_TRUE(fsm.is(boost::sml::state<DribbleFSM>));

    // Robot now has the ball at the right location and is pointing in the right direction
    robot.updateState(RobotState(Point(-2, 1.55), Vector(), Angle::threeQuarter(),
                                 AngularVelocity::zero()),
                      Timestamp::fromSeconds(123));
    ::TestUtil::setBallPosition(world, Point(-2, 1.5), Timestamp::fromSeconds(123));
    EXPECT_TRUE(robot.isNearDribbler(world->ball().position()));
    // it takes two ticks for the fsm to realize that it's in the kick state
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    // Transition to KickState
    EXPECT_TRUE(fsm.is(boost::sml::state<PivotKickFSM::KickState>));

    // Ball is now kicked
    robot = ::TestUtil::createRobotAtPos(Point(-2, 1.8));
    ::TestUtil::setBallVelocity(world, Vector(0, -2.1), Timestamp::fromSeconds(123));
    EXPECT_TRUE(world->ball().hasBallBeenKicked(Angle::threeQuarter()));

    // Tactic is done
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    EXPECT_TRUE(fsm.is(boost::sml::X));
}

TEST(PivotKickFSMTest, test_recover_from_lost_possession)
{
    std::shared_ptr<World> world = ::TestUtil::createBlankTestingWorld();
    Robot robot                  = ::TestUtil::createRobotAtPos(Point(-2, -3));
    PivotKickFSM::ControlParams control_params{
        .kick_origin       = Point(-2, 1.5),
        .kick_direction    = Angle::threeQuarter(),
        .auto_chip_or_kick = {AutoChipOrKickMode::AUTOKICK, 1.2}};

    FSM<PivotKickFSM> fsm{PivotKickFSM(std::make_shared<TbotsProto::AiConfig>()),
                          DribbleFSM(std::make_shared<TbotsProto::AiConfig>())};

    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    EXPECT_TRUE(fsm.is(boost::sml::state<DribbleFSM>));

    // Robot has the ball at the kick origin and is aligned to kick
    robot.updateState(RobotState(Point(-2, 1.55), Vector(), Angle::threeQuarter(),
                                 AngularVelocity::zero()),
                      Timestamp::fromSeconds(123));
    ::TestUtil::setBallPosition(world, Point(-2, 1.5), Timestamp::fromSeconds(123));
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    ASSERT_TRUE(fsm.is(boost::sml::state<PivotKickFSM::KickState>));

    // Ball is moved off the dribbler without being kicked
    ::TestUtil::setBallPosition(world, Point(-1, 1.5), Timestamp::fromSeconds(124));
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    EXPECT_TRUE(fsm.is(boost::sml::state<DribbleFSM>));
    EXPECT_TRUE(fsm.is<decltype(boost::sml::state<DribbleFSM>)>(
        boost::sml::state<DribbleFSM::GetPossession>));

    // Stays in DribbleFSM to regain possession
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    EXPECT_TRUE(fsm.is(boost::sml::state<DribbleFSM>));
    EXPECT_TRUE(fsm.is<decltype(boost::sml::state<DribbleFSM>)>(
        boost::sml::state<DribbleFSM::GetPossession>));
}

TEST(PivotKickFSMTest, test_recover_from_lost_alignment)
{
    std::shared_ptr<World> world = ::TestUtil::createBlankTestingWorld();
    Robot robot                  = ::TestUtil::createRobotAtPos(Point(-2, -3));
    PivotKickFSM::ControlParams control_params{
        .kick_origin       = Point(-2, 1.5),
        .kick_direction    = Angle::threeQuarter(),
        .auto_chip_or_kick = {AutoChipOrKickMode::AUTOKICK, 1.2}};

    FSM<PivotKickFSM> fsm{PivotKickFSM(std::make_shared<TbotsProto::AiConfig>()),
                          DribbleFSM(std::make_shared<TbotsProto::AiConfig>())};

    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    EXPECT_TRUE(fsm.is(boost::sml::state<DribbleFSM>));

    // Robot has the ball at the kick origin and is aligned to kick
    robot.updateState(RobotState(Point(-2, 1.55), Vector(), Angle::threeQuarter(),
                                 AngularVelocity::zero()),
                      Timestamp::fromSeconds(123));
    ::TestUtil::setBallPosition(world, Point(-2, 1.5), Timestamp::fromSeconds(123));
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    ASSERT_TRUE(fsm.is(boost::sml::state<PivotKickFSM::KickState>));

    // Rotate the robot off the kick direction while keeping the ball near the dribbler
    robot.updateState(RobotState(Point(-2, 1.55), Vector(),
                                 Angle::threeQuarter() + Angle::fromDegrees(20),
                                 AngularVelocity::zero()),
                      Timestamp::fromSeconds(124));
    ASSERT_TRUE(robot.isNearDribbler(world->ball().position()));
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    EXPECT_TRUE(fsm.is(boost::sml::state<DribbleFSM>));
    EXPECT_FALSE(fsm.is(boost::sml::state<PivotKickFSM::KickState>));

    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    EXPECT_TRUE(fsm.is(boost::sml::state<DribbleFSM>));
}

TEST(PivotKickFSMTest, test_chip_separation_completes_kick)
{
    std::shared_ptr<World> world = ::TestUtil::createBlankTestingWorld();
    Robot robot                  = ::TestUtil::createRobotAtPos(Point(-2, -3));
    PivotKickFSM::ControlParams control_params{
        .kick_origin       = Point(-2, 1.5),
        .kick_direction    = Angle::threeQuarter(),
        .auto_chip_or_kick = {AutoChipOrKickMode::AUTOCHIP, 1.2}};

    FSM<PivotKickFSM> fsm{PivotKickFSM(std::make_shared<TbotsProto::AiConfig>()),
                          DribbleFSM(std::make_shared<TbotsProto::AiConfig>())};

    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    EXPECT_TRUE(fsm.is(boost::sml::state<DribbleFSM>));

    // Robot has the ball at the kick origin and is aligned to chip
    robot.updateState(RobotState(Point(-2, 1.55), Vector(), Angle::threeQuarter(),
                                 AngularVelocity::zero()),
                      Timestamp::fromSeconds(123));
    ::TestUtil::setBallPosition(world, Point(-2, 1.5), Timestamp::fromSeconds(123));
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    ASSERT_TRUE(fsm.is(boost::sml::state<PivotKickFSM::KickState>));

    // Ball separating from the dribbler means the chip completed, not lost possession
    ::TestUtil::setBallPosition(world, Point(-2, 1.0), Timestamp::fromSeconds(124));
    ASSERT_FALSE(robot.isNearDribbler(world->ball().position(), ROBOT_MAX_RADIUS_METERS));
    fsm.process_event(PivotKickFSM::Update(
        control_params, TacticUpdate(robot, world, [](std::shared_ptr<Primitive>) {})));
    EXPECT_TRUE(fsm.is(boost::sml::X));
}
