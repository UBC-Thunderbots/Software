#pragma once

#include <memory>
#include <type_traits>

#include "proto/primitive.pb.h"
#include "software/ai/navigator/trajectory/test_trajectories/test_trajectory.h"
#include "software/ai/stp/tactic/primitive.h"

/**
 * A primitive that executes a predetermined test trajectory. The trajectory is defined
 * analytically from its shape parameters rather than being planned by the navigator.
 */
class TestTrajectoryPrimitive : public Primitive
{
   public:
    /**
     * Create a TestTrajectoryPrimitive that executes any TestTrajectory.
     *
     * @param trajectory The test trajectory to execute
     */
    explicit TestTrajectoryPrimitive(
        std::shared_ptr<const TestTrajectory> trajectory);

    /**
     * Convenience constructor that copies a concrete test trajectory.
     *
     * @param trajectory The test trajectory to execute
     */
    template <typename TrajectoryT,
              typename = std::enable_if_t<std::is_base_of_v<TestTrajectory, TrajectoryT>>>
    explicit TestTrajectoryPrimitive(const TrajectoryT& trajectory)
        : TestTrajectoryPrimitive(std::make_shared<TrajectoryT>(trajectory))
    {
    }

    ~TestTrajectoryPrimitive() override = default;

    /**
     * Gets the primitive proto message
     *
     * @param world Current state of the world
     * @param motion_constraints Motion constraints to consider
     * @param robot_trajectories A map of all friendly robots' known trajectories
     * @param obstacle_factory Obstacle factory to use for generating obstacles
     * @return A pair of the found trajectory (always nullopt for test trajectories) and
     *         the primitive proto message
     */
    std::pair<std::optional<TrajectoryPath>, std::unique_ptr<TbotsProto::Primitive>>
    generatePrimitiveProtoMessage(
        const World& world,
        const std::set<TbotsProto::MotionConstraint>& motion_constraints,
        const std::map<RobotId, TrajectoryPath>& robot_trajectories,
        const RobotNavigationObstacleFactory& obstacle_factory) override;

    /**
     * Fill the path visualization with points sampled from the test trajectory
     *
     * @param obstacle_list_out Reference to the ObstacleList proto to add obstacles to
     * @param path_visualization_out Reference to the PathVisualization proto to add path
     */
    void getVisualizationProtos(
        TbotsProto::ObstacleList& obstacle_list_out,
        TbotsProto::PathVisualization& path_visualization_out) const override;

   private:
    std::shared_ptr<const TestTrajectory> trajectory_;

    constexpr static unsigned int NUM_TRAJECTORY_VISUALIZATION_POINTS = 50;
};
