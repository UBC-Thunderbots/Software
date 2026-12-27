#pragma once

#include <memory>
#include <optional>

#include "software/ai/navigator/trajectory/kinematic_constraints.h"
#include "software/ai/navigator/trajectory/test_trajectories/circle_trajectory.h"
#include "software/ai/navigator/trajectory/test_trajectories/figure_eight_trajectory.h"
#include "software/ai/navigator/trajectory/test_trajectories/square_trajectory.h"
#include "software/ai/navigator/trajectory/test_trajectories/test_trajectory.h"
#include "software/ai/stp/tactic/tactic_base.hpp"
#include "software/ai/stp/tactic/test_trajectory_primitive.h"

struct CircleTrajectoryControlParams
{
    // The center of the circle
    Point center;
    // The radius of the circle in meters
    double radius;
    // How the robot's orientation should follow the circle
    TbotsProto::CircleTrajectory::OrientationMode orientation_mode;

    bool operator==(const CircleTrajectoryControlParams&) const = default;

    std::shared_ptr<TestTrajectory> generate(
        const Point& start_position, const KinematicConstraints& constraints) const
    {
        return std::make_shared<CircleTrajectory>(center, radius, start_position,
                                                  constraints, orientation_mode);
    }
};

struct SquareTrajectoryControlParams
{
    // The center of the square
    Point center;
    // The length of each side of the square in meters
    double side_length;
    // How the robot's orientation should follow the square
    TbotsProto::SquareTrajectory::OrientationMode orientation_mode;

    bool operator==(const SquareTrajectoryControlParams&) const = default;

    std::shared_ptr<TestTrajectory> generate(
        const Point& start_position, const KinematicConstraints& constraints) const
    {
        return std::make_shared<SquareTrajectory>(center, side_length, start_position,
                                                  constraints, orientation_mode);
    }
};

struct FigureEightTrajectoryControlParams
{
    // The center of the figure eight
    Point center;
    // The horizontal radius (half-width) of the figure eight in meters
    double radius;
    // How the robot's orientation should follow the figure eight
    TbotsProto::FigureEightTrajectory::OrientationMode orientation_mode;

    bool operator==(const FigureEightTrajectoryControlParams&) const = default;

    std::shared_ptr<TestTrajectory> generate(
        const Point& start_position, const KinematicConstraints& constraints) const
    {
        return std::make_shared<FigureEightTrajectory>(
            center, radius, start_position, constraints, orientation_mode);
    }
};

/**
 * FSM for tactics that execute a predetermined test trajectory. The trajectory is
 * configured once from the robot's initial state (and the shape parameters) and is
 * reused across updates so the primitive executor keeps advancing the trajectory instead
 * of restarting it every tick.
 *
 * @tparam ControlParamsT The shape parameters for the test trajectory
 */
template <typename ControlParamsT>
struct TrajectoryTestFSM : TacticFSM<TrajectoryTestFSM<ControlParamsT>>
{
    using ControlParams = ControlParamsT;
    using Update        = typename TacticFSM<TrajectoryTestFSM<ControlParamsT>>::Update;

    class RunState;

    explicit TrajectoryTestFSM(std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
        : TacticFSM<TrajectoryTestFSM<ControlParamsT>>(ai_config_ptr)
    {
    }

    void updateTrajectory(const Update& event);

    auto operator()()
    {
        using namespace boost::sml;

        DEFINE_SML_STATE(RunState)
        DEFINE_SML_EVENT(Update)
        DEFINE_SML_ACTION(updateTrajectory)

        return make_transition_table(
            *RunState_S + Update_E / updateTrajectory_A = RunState_S,
            X + Update_E / updateTrajectory_A = X);
    }

   private:
    std::shared_ptr<TestTrajectory> trajectory_;
    std::optional<ControlParamsT> configured_params_;
};

template <typename ControlParamsT>
inline void TrajectoryTestFSM<ControlParamsT>::updateTrajectory(const Update& event)
{
    const auto& params = event.control_params;
    const Robot& robot = event.common.robot;

    if (!configured_params_.has_value() || !(*configured_params_ == params))
    {
        configured_params_ = params;

        const KinematicConstraints constraints(
            robot.robotConstants().robot_trajectory_max_speed_m_per_s,
            robot.robotConstants().robot_trajectory_max_acceleration_m_per_s_2,
            robot.robotConstants().robot_trajectory_max_deceleration_m_per_s_2);

        trajectory_ = params.generate(robot.position(), constraints);
    }

    event.common.set_primitive(
        std::make_unique<TestTrajectoryPrimitive>(trajectory_));
}
