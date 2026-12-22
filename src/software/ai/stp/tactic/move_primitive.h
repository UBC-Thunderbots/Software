#pragma once

#include <atomic>

#include "proto/primitive/primitive_types.h"
#include "software/ai/navigator/trajectory/bang_bang_trajectory_1d_angular.h"
#include "software/ai/navigator/trajectory/bang_bang_trajectory_2d.h"
#include "software/ai/navigator/trajectory/trajectory_planner.h"
#include "software/ai/stp/tactic/primitive.h"
#include "software/ai/stp/tactic/vis_proto_deduper.h"
#include "software/world/world.h"

class MovePrimitive : public Primitive
{
   public:
    /**
     * Create a Move Primitive Message
     *
     * @param robot Robot running this primitive
     * @param destination Destination position of the robot
     * @param final_angle Desired final orientation of the robot
     * @param max_allowed_speed_mode Max allowed speed the robot can move at
     * @param dribbler_mode Dribbler mode during this primitive
     * @param ball_collision_type Ball collision type specifying if collision with the
     * ball is allowed
     * @param auto_chip_or_kick Whether auto chip or kick is enabled and the target
     * distance/speed
     * @param cost_override optionally override the cost of the move primitive, defaults
     * to the total duration of reaching the destination (ignoring obstacles)
     */
    MovePrimitive(const Robot& robot, const Point& destination, const Angle& final_angle,
                  const TbotsProto::MaxAllowedSpeedMode& max_allowed_speed_mode,
                  const TbotsProto::ObstacleAvoidanceMode& obstacle_avoidance_mode,
                  const TbotsProto::DribblerMode& dribbler_mode,
                  const TbotsProto::BallCollisionType& ball_collision_type,
                  const AutoChipOrKick& auto_chip_or_kick,
                  std::optional<double> cost_override = std::nullopt);

    ~MovePrimitive() override = default;

    /**
     * Gets the primitive proto message
     *
     * @param world Current state of the world
     * @param motion_constraints Motion constraints to consider
     * @param robot_trajectories A map of the all friendly robots' known trajectories
     * @param obstacle_factory Obstacle factory to use for generating obstacles
     * @return A pair of the found trajectory (optional) and the primitive proto message
     */
    std::pair<std::optional<TrajectoryPath>, std::unique_ptr<TbotsProto::Primitive>>
    generatePrimitiveProtoMessage(
        const World& world,
        const std::set<TbotsProto::MotionConstraint>& motion_constraints,
        const std::map<RobotId, TrajectoryPath>& robot_trajectories,
        const RobotNavigationObstacleFactory& obstacle_factory) override;

    /**
     * Fill the obstacle list and path visualization with the obstacles and path
     * of this primitive
     *
     * @param obstacle_list_out Reference to the ObstacleList proto to add obstacles to
     * @param path_visualization_out Reference to the PathVisualization proto to add path
     */
    void getVisualizationProtos(
        TbotsProto::ObstacleList& obstacle_list_out,
        TbotsProto::PathVisualization& path_visualization_out) const override;

    /**
     * Globally enable/disable obstacle avoidance for all move primitives. When
     * disabled, no obstacles (field, virtual, robot or ball) are added and robots
     * path straight to their destination.
     *
     * @param disabled true to disable all obstacles
     */
    static void setObstaclesDisabled(bool disabled)
    {
        obstacles_disabled = disabled;
    }

   private:
    /**
     * Helper for filling the `obstacles` vector with the obstacles that the primitive
     * should avoid
     *
     * @param world Current state of the world
     * @param motion_constraints Motion constraints
     * @param robot_trajectories A map of the friendly robots' known trajectories
     * @param obstacle_factory Obstacle factory to use
     */
    void updateObstacles(const World& world,
                         const std::set<TbotsProto::MotionConstraint>& motion_constraints,
                         const std::map<RobotId, TrajectoryPath>& robot_trajectories,
                         const RobotNavigationObstacleFactory& obstacle_factory);

    Robot robot;
    Point destination;
    Angle final_angle;

    TbotsProto::DribblerMode dribbler_mode;
    AutoChipOrKick auto_chip_or_kick;

    TbotsProto::BallCollisionType ball_collision_type;
    TbotsProto::MaxAllowedSpeedMode max_allowed_speed_mode;
    TbotsProto::ObstacleAvoidanceMode obstacle_avoidance_mode;

    // List of all obstacles that the robot should avoid
    std::vector<ObstaclePtr> obstacles;
    // List of only the motion constraint obstacles that the robot should avoid
    std::vector<ObstaclePtr> field_obstacles;

    BangBangTrajectory2D trajectory;
    std::optional<TrajectoryPath> traj_path;
    BangBangTrajectory1DAngular angular_trajectory;
    TrajectoryPlanner planner;

    constexpr static unsigned int NUM_TRAJECTORY_VISUALIZATION_POINTS = 10;
    constexpr static unsigned int PROTO_DEDUPER_WINDOW_SIZE           = 5;

    inline static VisProtoDeduper vis_proto_deduper{PROTO_DEDUPER_WINDOW_SIZE};

    inline static std::atomic<bool> obstacles_disabled{false};
};
