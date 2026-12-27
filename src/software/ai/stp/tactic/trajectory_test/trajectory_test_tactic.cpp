#include "software/ai/stp/tactic/trajectory_test/trajectory_test_tactic.h"

CircleTrajectoryTactic::CircleTrajectoryTactic(
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
    : TacticBase<TrajectoryTestFSM<CircleTrajectoryControlParams>>(
          {RobotCapability::Move}, ai_config_ptr)
{
}

void CircleTrajectoryTactic::updateControlParams(
    const Point& center, double radius,
    TbotsProto::CircleTrajectory::OrientationMode orientation_mode)
{
    control_params.center           = center;
    control_params.radius           = radius;
    control_params.orientation_mode = orientation_mode;
}

void CircleTrajectoryTactic::accept(TacticVisitor& visitor) const
{
    visitor.visit(*this);
}

SquareTrajectoryTactic::SquareTrajectoryTactic(
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
    : TacticBase<TrajectoryTestFSM<SquareTrajectoryControlParams>>(
          {RobotCapability::Move}, ai_config_ptr)
{
}

void SquareTrajectoryTactic::updateControlParams(
    const Point& center, double side_length,
    TbotsProto::SquareTrajectory::OrientationMode orientation_mode)
{
    control_params.center           = center;
    control_params.side_length      = side_length;
    control_params.orientation_mode = orientation_mode;
}

void SquareTrajectoryTactic::accept(TacticVisitor& visitor) const
{
    visitor.visit(*this);
}

FigureEightTrajectoryTactic::FigureEightTrajectoryTactic(
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
    : TacticBase<TrajectoryTestFSM<FigureEightTrajectoryControlParams>>(
          {RobotCapability::Move}, ai_config_ptr)
{
}

void FigureEightTrajectoryTactic::updateControlParams(
    const Point& center, double radius,
    TbotsProto::FigureEightTrajectory::OrientationMode orientation_mode)
{
    control_params.center           = center;
    control_params.radius           = radius;
    control_params.orientation_mode = orientation_mode;
}

void FigureEightTrajectoryTactic::accept(TacticVisitor& visitor) const
{
    visitor.visit(*this);
}
