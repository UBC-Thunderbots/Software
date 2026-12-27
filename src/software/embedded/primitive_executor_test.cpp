#include "software/embedded/primitive_executor.h"

#include <gtest/gtest.h>

#include "proto/message_translation/tbots_geometry.h"
#include "software/geom/angle.h"
#include "software/geom/point.h"
#include "software/geom/vector.h"
#include "software/time/duration.h"
#include "software/world/robot_state.h"

namespace
{
TbotsProto::Primitive makeCircleTestTrajectoryPrimitive(
    double angular_speed = 1.0,
    TbotsProto::CircleTrajectory::OrientationMode orientation_mode =
        TbotsProto::CircleTrajectory::FIXED_ORIENTATION)
{
    TbotsProto::Primitive primitive;
    auto* test_trajectory = primitive.mutable_test_trajectory();
    auto* circle = test_trajectory->mutable_circle();
    circle->set_orientation_mode(orientation_mode);
    *(circle->mutable_center()) = *createPointProto(Point(0, 0));
    circle->set_radius_meters(1.0);
    *(circle->mutable_start_angle()) = *createAngleProto(Angle::zero());
    circle->set_angular_speed_rad_per_s(angular_speed);
    circle->set_angular_acceleration_rad_per_s_2(0.0);
    return primitive;
}

double commandedSpeed(const TbotsProto::DirectControlPrimitive& command)
{
    const auto& velocity =
        command.motor_control().direct_velocity_control().velocity();
    return std::hypot(velocity.x_component_meters(), velocity.y_component_meters());
}
}  // namespace

TEST(PrimitiveExecutorTest, test_trajectory_command_is_executed)
{
    const auto robot_constants = robot_constants::createRobotConstants();
    PrimitiveExecutor executor(robot_constants, 0);
    const RobotState state(Point(1, 0), Vector(), Angle::zero(), AngularVelocity());
    executor.updateRobotState(state);

    TbotsProto::Primitive primitive = makeCircleTestTrajectoryPrimitive();
    TbotsProto::RobotStatus status;
    executor.updatePrimitive(primitive, status);
    const auto command = executor.stepPrimitive(status, Duration::fromSeconds(0.1));

    // The circle starts at (1, 0) and moves counter-clockwise, so after the small
    // execution delay the commanded velocity should point mostly in the +y direction
    // (after acceleration limiting).
    const auto& velocity = command.motor_control().direct_velocity_control().velocity();
    EXPECT_LT(velocity.x_component_meters(), 0.0);
    EXPECT_GT(velocity.y_component_meters(), 0.0);
    EXPECT_NEAR(commandedSpeed(command),
                robot_constants.robot_max_acceleration_m_per_s_2 * 0.1, 1e-6);
}

TEST(PrimitiveExecutorTest, same_trajectory_params_keeps_advancing_and_new_params_restart)
{
    const auto robot_constants = robot_constants::createRobotConstants();
    PrimitiveExecutor executor(robot_constants, 0);
    const RobotState state(Point(1, 0), Vector(), Angle::zero(), AngularVelocity());
    executor.updateRobotState(state);

    TbotsProto::RobotStatus status;
    TbotsProto::Primitive primitive = makeCircleTestTrajectoryPrimitive();

    // Advance past the end of the circle trajectory while keeping the same params.
    double speed_before_cycle_end = 0.0;
    for (int i = 0; i < 80; ++i)
    {
        executor.updatePrimitive(primitive, status);
        const auto command = executor.stepPrimitive(status, Duration::fromSeconds(0.1));
        if (i == 5)
        {
            speed_before_cycle_end = commandedSpeed(command);
        }
    }
    EXPECT_GT(speed_before_cycle_end, 0.0);

    // After the trajectory's total time, the robot should be stopped.
    executor.updatePrimitive(primitive, status);
    auto stopped_command = executor.stepPrimitive(status, Duration::fromSeconds(0.1));
    EXPECT_NEAR(commandedSpeed(stopped_command), 0.0, 1e-9);

    // New trajectory parameters restart the trajectory from the beginning.
    TbotsProto::Primitive new_primitive = makeCircleTestTrajectoryPrimitive(2.0);
    executor.updatePrimitive(new_primitive, status);
    auto restarted_command = executor.stepPrimitive(status, Duration::fromSeconds(0.1));
    EXPECT_GT(commandedSpeed(restarted_command), 0.0);
}

TEST(PrimitiveExecutorTest, test_trajectory_angular_command_follows_orientation_mode)
{
    const auto robot_constants = robot_constants::createRobotConstants();
    const RobotState state(Point(1, 0), Vector(), Angle::zero(), AngularVelocity());

    TbotsProto::RobotStatus fixed_status;
    PrimitiveExecutor fixed_executor(robot_constants, 0);
    fixed_executor.updateRobotState(state);
    TbotsProto::Primitive fixed_primitive = makeCircleTestTrajectoryPrimitive();
    fixed_executor.updatePrimitive(fixed_primitive, fixed_status);
    const auto fixed_command =
        fixed_executor.stepPrimitive(fixed_status, Duration::fromSeconds(0.1));
    EXPECT_NEAR(
        fixed_command.motor_control().direct_velocity_control().angular_velocity()
            .radians_per_second(),
        0.0, 1e-9);

    TbotsProto::RobotStatus facing_status;
    PrimitiveExecutor facing_executor(robot_constants, 0);
    facing_executor.updateRobotState(state);
    TbotsProto::Primitive facing_primitive = makeCircleTestTrajectoryPrimitive(
        1.0, TbotsProto::CircleTrajectory::FACE_DRIVING_DIRECTION);
    facing_executor.updatePrimitive(facing_primitive, facing_status);
    const auto facing_command =
        facing_executor.stepPrimitive(facing_status, Duration::fromSeconds(0.1));
    EXPECT_GT(
        facing_command.motor_control().direct_velocity_control().angular_velocity()
            .radians_per_second(),
        0.0);
}
