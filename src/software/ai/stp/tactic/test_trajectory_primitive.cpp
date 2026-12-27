#include "software/ai/stp/tactic/test_trajectory_primitive.h"

#include "proto/message_translation/tbots_geometry.h"
#include "proto/message_translation/tbots_protobuf.h"

TestTrajectoryPrimitive::TestTrajectoryPrimitive(
    std::shared_ptr<const TestTrajectory> trajectory)
    : trajectory_(std::move(trajectory))
{
    estimated_cost = trajectory_->getTotalTime();
}

std::pair<std::optional<TrajectoryPath>, std::unique_ptr<TbotsProto::Primitive>>
TestTrajectoryPrimitive::generatePrimitiveProtoMessage(
    const World& world, const std::set<TbotsProto::MotionConstraint>& motion_constraints,
    const std::map<RobotId, TrajectoryPath>& robot_trajectories,
    const RobotNavigationObstacleFactory& obstacle_factory)
{
    auto primitive_proto        = std::make_unique<TbotsProto::Primitive>();
    auto* test_trajectory_proto = primitive_proto->mutable_test_trajectory();
    trajectory_->populateProto(*test_trajectory_proto);

    return std::make_pair(std::nullopt, std::move(primitive_proto));
}

void TestTrajectoryPrimitive::getVisualizationProtos(
    TbotsProto::ObstacleList& obstacle_list_out,
    TbotsProto::PathVisualization& path_visualization_out) const
{
    TbotsProto::Path path;
    const double total_time = trajectory_->getTotalTime();
    for (unsigned int i = 0; i < NUM_TRAJECTORY_VISUALIZATION_POINTS; ++i)
    {
        const double t =
            total_time * static_cast<double>(i) /
            static_cast<double>(NUM_TRAJECTORY_VISUALIZATION_POINTS - 1);
        *(path.add_points()) = *createPointProto(trajectory_->getPosition(t));
    }
    path_visualization_out.add_paths()->CopyFrom(path);
}
