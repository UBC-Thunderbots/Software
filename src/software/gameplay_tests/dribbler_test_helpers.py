"""The motions that dribbler_test.py can run. Each one leaves the robot moving or
stopped with its dribbler still on; DribblerTestRunner.run() turns it all off.
"""

import math
import time

from software.gameplay_tests.dribbler_test_runner import (
    MOTOR_CONTROL_RESEND_PERIOD_S,
    ROBOT_CONSTANTS,
)
from software.logger.logger import create_logger

logger = create_logger(__name__)

# How long to spin up the dribbler before moving. The robot speeds the dribbler up
# by 10000 rpm every second
DRIBBLER_SPIN_UP_TIME_S = 1.5

# Pickup: how the robot turns towards the ball
TURN_GAIN_PER_S = 3.0
MAX_TURN_SPEED_RAD_PER_S = 2.0
TURN_TOLERANCE_RAD = math.radians(5)
TURN_TIMEOUT_S = 10.0
# Pickup: closer than this the robot drives straight instead of steering at the
# ball, and vision is allowed to lose the ball since the robot may be hiding it
BALL_CLOSE_DISTANCE_M = 0.25
# Pickup: how much further than the ball to drive before giving up
OVERSHOOT_DISTANCE_M = 0.3
# Pickup: how old vision and RobotStatus can be before it's unsafe to keep going
MAX_DATA_AGE_S = 0.5


def check_limit(name, value, limit):
    """Raise an error if a value is too much for the robot

    :param name: what the value is, for the error message
    :param value: the value, whose sign is ignored
    :param limit: the largest value allowed
    """
    if abs(value) > limit:
        raise ValueError(f"{name} would be {abs(value):.2f}, the limit is {limit:.2f}")


def start_run(runner, test_description, dribbler_speed_rpm):
    """Control the lowest-id connected robot, wait for the estop to be in PLAY,
    start recording, and spin up the dribbler.

    :param runner: the dribbler test runner
    :param test_description: the test and its settings, to label the CSV with
    :param dribbler_speed_rpm: dribbler speed
    """
    robot_id = min(runner.connected_robot_ids)
    logger.info(f"Running {test_description} on robot {robot_id}")
    runner.set_controlled_robots([robot_id])
    runner.wait_for_estop_play()
    runner.start_tracking(robot_id, test_description)
    runner.phase = "spin_up"
    runner.drive(
        duration_s=DRIBBLER_SPIN_UP_TIME_S, dribbler_speed_rpm=dribbler_speed_rpm
    )


def log_ball_held(runner):
    """Log how much of each phase the breakbeam detected the ball for"""
    for phase, readings in runner.breakbeam_readings.items():
        percent = 100 * sum(readings) / len(readings)
        logger.info(f"{phase}: ball in dribbler {percent:.0f}% of the time")


def speed_up(runner, x, y, w, duration_s, dribbler_speed_rpm):
    """Speed up steadily from rest to (x, y, w), reaching it after duration_s

    :param runner: the dribbler test runner
    :param x: final forward velocity in m/s
    :param y: final leftward velocity in m/s
    :param w: final angular velocity in rad/s, CCW positive
    :param duration_s: how long to speed up for
    :param dribbler_speed_rpm: dribbler speed
    """
    start_time = time.time()
    while (elapsed := time.time() - start_time) < duration_s:
        fraction = min(1.0, (elapsed + MOTOR_CONTROL_RESEND_PERIOD_S) / duration_s)
        runner.step(x * fraction, y * fraction, w * fraction, dribbler_speed_rpm)


def spin(runner, angular_acceleration_deg_per_s_2, duration_s, dribbler_speed_rpm):
    """Spin in place, speeding up for duration_s, then stop"""
    angular_acceleration = math.radians(angular_acceleration_deg_per_s_2)
    final_w = angular_acceleration * duration_s
    check_limit(
        "angular acceleration in deg/s^2",
        angular_acceleration_deg_per_s_2,
        math.degrees(ROBOT_CONSTANTS.robot_max_ang_acceleration_rad_per_s_2),
    )
    check_limit(
        "final spin speed in deg/s",
        math.degrees(final_w),
        math.degrees(ROBOT_CONSTANTS.robot_max_ang_speed_rad_per_s),
    )

    runner.phase = "speed_up"
    speed_up(runner, 0, 0, final_w, duration_s, dribbler_speed_rpm)
    runner.phase = "stop"
    runner.stop(dribbler_speed_rpm=dribbler_speed_rpm)


def linear(runner, angle_deg, acceleration_m_per_s_2, duration_s, dribbler_speed_rpm):
    """Drive in a straight line, speeding up for duration_s, then stop"""
    final_speed = acceleration_m_per_s_2 * duration_s
    check_limit(
        "acceleration in m/s^2",
        acceleration_m_per_s_2,
        ROBOT_CONSTANTS.robot_max_acceleration_m_per_s_2,
    )
    check_limit(
        "final speed in m/s", final_speed, ROBOT_CONSTANTS.robot_max_speed_m_per_s
    )

    angle = math.radians(angle_deg)
    runner.phase = "speed_up"
    speed_up(
        runner,
        final_speed * math.cos(angle),
        final_speed * math.sin(angle),
        0,
        duration_s,
        dribbler_speed_rpm,
    )
    runner.phase = "stop"
    runner.stop(dribbler_speed_rpm=dribbler_speed_rpm)


def brake(runner, angle_deg, speed_m_per_s, duration_s, dribbler_speed_rpm):
    """Drive in a straight line at a fixed speed, then stop as fast as possible"""
    check_limit("speed in m/s", speed_m_per_s, ROBOT_CONSTANTS.robot_max_speed_m_per_s)

    angle = math.radians(angle_deg)
    runner.phase = "drive"
    runner.drive(
        x_m_per_s=speed_m_per_s * math.cos(angle),
        y_m_per_s=speed_m_per_s * math.sin(angle),
        duration_s=duration_s,
        dribbler_speed_rpm=dribbler_speed_rpm,
    )
    runner.phase = "brake"
    runner.stop(dribbler_speed_rpm=dribbler_speed_rpm)


def get_ball_direction(runner):
    """Get where the ball is from the robot, checking that the data is recent

    :param runner: the dribbler test runner
    :return: (distance_m, angle_rad), where the angle is 0 straight ahead and CCW
        positive
    """
    now = time.time()
    if now - runner.robot_status_time > MAX_DATA_AGE_S:
        raise Exception("stopped receiving RobotStatus from the robot")
    if now - runner.robot_seen_time > MAX_DATA_AGE_S:
        raise Exception(
            "vision can't see the robot, check --vision_robot_id and --run_yellow"
        )
    if runner.ball_local_position is None:
        raise Exception("vision can't see the ball")
    x, y = runner.ball_local_position
    distance = math.hypot(x, y)
    if (
        distance > BALL_CLOSE_DISTANCE_M
        and now - runner.ball_seen_time > MAX_DATA_AGE_S
    ):
        raise Exception("vision lost sight of the ball")
    return distance, math.atan2(y, x)


def get_turn_speed(angle):
    """Get how fast to turn to face something

    :param angle: the angle to turn by in radians, CCW positive
    :return: the angular velocity in rad/s
    """
    return max(
        -MAX_TURN_SPEED_RAD_PER_S,
        min(MAX_TURN_SPEED_RAD_PER_S, TURN_GAIN_PER_S * angle),
    )


def pickup(runner, speed_m_per_s, dribbler_speed_rpm):
    """Turn to the ball, drive to it, and stop once the breakbeam detects it"""
    check_limit("speed in m/s", speed_m_per_s, ROBOT_CONSTANTS.robot_max_speed_m_per_s)

    distance, angle = get_ball_direction(runner)
    if runner.breakbeam_tripped:
        raise Exception(
            f"the breakbeam is already tripped with the ball {distance:.2f} m away. "
            "Move the ball away from the robot, or check the breakbeam"
        )

    runner.phase = "turn"
    deadline = time.time() + TURN_TIMEOUT_S
    while abs(angle) > TURN_TOLERANCE_RAD:
        if time.time() > deadline:
            raise Exception("couldn't turn to face the ball in time")
        runner.step(0, 0, get_turn_speed(angle), dribbler_speed_rpm)
        distance, angle = get_ball_direction(runner)

    runner.phase = "approach"
    # An extra second covers speeding up
    deadline = time.time() + (distance + OVERSHOOT_DISTANCE_M) / speed_m_per_s + 1.0
    while not runner.breakbeam_tripped:
        if time.time() > deadline:
            raise Exception("drove to the ball but the breakbeam never detected it")
        w = get_turn_speed(angle) if distance > BALL_CLOSE_DISTANCE_M else 0
        runner.step(speed_m_per_s, 0, w, dribbler_speed_rpm)
        distance, angle = get_ball_direction(runner)

    logger.info("Breakbeam detected the ball, stopping")
    runner.phase = "stop"
    runner.stop(dribbler_speed_rpm=dribbler_speed_rpm)
    if not runner.breakbeam_tripped:
        raise Exception("picked up the ball but lost it while stopping")
