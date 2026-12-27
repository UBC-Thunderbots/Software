#pragma once

#include "software/ai/stp/tactic/tactic_base.hpp"
#include "software/ai/stp/tactic/trajectory_test/trajectory_test_fsm.h"

/**
 * A tactic that makes the assigned robot execute a predetermined circle test
 * trajectory. The trajectory is built once and then advanced forward without replanning.
 */
class CircleTrajectoryTactic
    : public TacticBase<TrajectoryTestFSM<CircleTrajectoryControlParams>>
{
   public:
    explicit CircleTrajectoryTactic(
        std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr);

    /**
     * Update the circle to execute
     *
     * @param center The center of the circle
     * @param radius The radius of the circle in meters
     * @param orientation_mode How the robot's orientation should follow the circle
     */
    void updateControlParams(
        const Point& center, double radius,
        TbotsProto::CircleTrajectory::OrientationMode orientation_mode);

    void accept(TacticVisitor& visitor) const override;
};

/**
 * A tactic that makes the assigned robot execute a predetermined square test
 * trajectory. The robot stops at each corner before accelerating along the next edge.
 */
class SquareTrajectoryTactic
    : public TacticBase<TrajectoryTestFSM<SquareTrajectoryControlParams>>
{
   public:
    explicit SquareTrajectoryTactic(
        std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr);

    /**
     * Update the square to execute
     *
     * @param center The center of the square
     * @param side_length The length of each side of the square in meters
     * @param orientation_mode How the robot's orientation should follow the square
     */
    void updateControlParams(
        const Point& center, double side_length,
        TbotsProto::SquareTrajectory::OrientationMode orientation_mode);

    void accept(TacticVisitor& visitor) const override;
};

/**
 * A tactic that makes the assigned robot execute a predetermined figure eight
 * (lemniscate) test trajectory.
 */
class FigureEightTrajectoryTactic
    : public TacticBase<TrajectoryTestFSM<FigureEightTrajectoryControlParams>>
{
   public:
    explicit FigureEightTrajectoryTactic(
        std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr);

    /**
     * Update the figure eight to execute
     *
     * @param center The center of the figure eight
     * @param radius The horizontal radius (half-width) of the figure eight in meters
     * @param orientation_mode How the robot's orientation should follow the figure eight
     */
    void updateControlParams(
        const Point& center, double radius,
        TbotsProto::FigureEightTrajectory::OrientationMode orientation_mode);

    void accept(TacticVisitor& visitor) const override;
};
