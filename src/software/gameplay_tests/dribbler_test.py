# util must be imported first, since it preloads the Qt libs
from software.gameplay_tests.util import load_command_line_arguments, pytest_main

import pytest
from software.gameplay_tests.dribbler_test_helpers import (
    brake,
    linear,
    log_ball_held,
    pickup,
    spin,
    start_run,
)
from software.gameplay_tests.dribbler_test_runner import ROBOT_CONSTANTS

# These tests can only be run on the field, with one ball on it. Choose one with
# --test_type. For spin, linear and brake, put the ball against the dribbler first.
#
# Every command starts with your setup, for example:
#   bazel run //software/gameplay_tests:dribbler_test -- --interface enp8s0
#     --vision_interface wlp7s0 --run_yellow --vision_robot_id 6 --csv_name my_test
# followed by one of:
#
# Spin: speeds up to 90 deg/s over 2 s, turning about 90 degrees counterclockwise.
# Use -45 for clockwise.
#   --test_type spin --angular_acceleration_deg_per_s_2 45 --duration_s 2
#
# Linear: speeds up to 0.5 m/s over about 0.25 m. --angle_deg is the direction:
# 0 is forward, 90 is left, 180 is backward and 270 is right.
#   --test_type linear --angle_deg 0 --acceleration_m_per_s_2 0.5 --duration_s 1
#
# Brake: drives at 1 m/s for 1 s (about 1 m), then stops as fast as it can.
#   --test_type brake --speed_m_per_s 1 --duration_s 1
#
# Pickup: turns to the ball, drives to it at 0.3 m/s, and stops when it has it.
#   --test_type pickup --speed_m_per_s 0.3
#
# Results are saved in ~/Documents/dribbling_robot_testing if --csv_name is given.

# Negative pulls the ball in. This is -10000 rpm, the fastest the dribbler can spin
# without overheating. The most the robot allows is -12000
DRIBBLER_SPEED_RPM = ROBOT_CONSTANTS.indefinite_dribbler_speed_rpm

# Each test, and the arguments it needs
TESTS = {
    "spin": (spin, ["angular_acceleration_deg_per_s_2", "duration_s"]),
    "linear": (linear, ["angle_deg", "acceleration_m_per_s_2", "duration_s"]),
    "brake": (brake, ["angle_deg", "speed_m_per_s", "duration_s"]),
    "pickup": (pickup, ["speed_m_per_s"]),
}


def get_test_settings(args):
    """Get the settings of the chosen test, failing if any are missing or invalid

    :param args: the command line arguments
    :return: dict of argument name to value
    """
    if args.test_type is None:
        pytest.fail(f"--test_type is required, choose from: {', '.join(TESTS)}")

    settings = {name: getattr(args, name) for name in TESTS[args.test_type][1]}
    for name, value in settings.items():
        if value is None:
            pytest.fail(f"--test_type {args.test_type} needs --{name}")
        # Direction is set by the angle, or the sign of the angular acceleration
        if name in ("duration_s", "speed_m_per_s", "acceleration_m_per_s_2"):
            if value <= 0:
                pytest.fail(f"--{name} must be more than 0, got {value}")
    return settings


def test_dribbler(dribbler_test_runner):
    args = load_command_line_arguments()
    settings = get_test_settings(args)
    run_motion = TESTS[args.test_type][0]
    description = " ".join(
        [args.test_type, *(f"{name}={value}" for name, value in settings.items())]
    )

    def execute_test():
        start_run(dribbler_test_runner, description, DRIBBLER_SPEED_RPM)
        try:
            run_motion(
                dribbler_test_runner,
                **settings,
                dribbler_speed_rpm=DRIBBLER_SPEED_RPM,
            )
        finally:
            log_ball_held(dribbler_test_runner)

    dribbler_test_runner.run(execute_test)


if __name__ == "__main__":
    pytest_main(__file__)
