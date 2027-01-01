# Qt libs must be preloaded before any Qt binding is imported, so the imports
# below deliberately come after preload_bundled_qt_libs(). This is necessary
# for the Qt libs used in validation geometries.
# TODO: Place this in a more appropriate place that would also consistently
#       load before any Qt libs. Perhaps could be fixed by bazel changes.
# ruff: noqa: E402

from software.thunderscope.qt_dependency_bootstrap import preload_bundled_qt_libs

preload_bundled_qt_libs()

import argparse
import os
import sys

import pytest


def get_runtime_dir():
    """Gets the base runtime directory for the test execution.

    Creates a new persistent directory for each test so that tests
    running in parallel do not interfere with each other.

    :return: The path to the runtime directory.
    """
    import uuid

    runtime_dir = os.path.join("/tmp", f"tbots_{uuid.uuid4().hex[:8]}")
    os.makedirs(runtime_dir, exist_ok=True)
    return runtime_dir


def get_pytest_name():
    """Gets the name of the currently running pytest test.

    Sanitizes the test name by replacing square brackets with hyphens.

    :return: The sanitized test name.
    """
    current_test = os.environ.get("PYTEST_CURRENT_TEST").split(":")[-1].split(" ")[0]
    current_test = current_test.replace("]", "")
    current_test = current_test.replace("[", "-")
    return current_test


def get_pytest_path_name():
    """Gets the base test component name, truncated for filesystem compatibility.

    Extracts just the test name (before any parametrize suffix) and truncates
    to 25 characters to adhere to UNIX path length limits.

    :return: The truncated base test name.
    """
    # Truncate the test name to 25 characters for UNIX path length limits
    return get_pytest_name().split("-")[0][:25]


def load_command_line_arguments(allow_unrecognized: bool = False):
    """Load in command-line arguments using argparse

    NOTE: Pytest has its own built in argument parser (conftest.py, pytest_addoption)
    but it doesn't seem to play nicely with bazel. We just use argparse instead.

    :param allow_unrecognized: if true, does not raise an error for unrecognized arguments
    """
    RUNTIME_DIR = get_runtime_dir()

    parser = argparse.ArgumentParser(
        description="Run simulated or field gameplay tests"
    )

    general_group = parser.add_argument_group("General test arguments")
    general_group.add_argument(
        "--run_field_test",
        action="store_true",
        default=False,
        help="Runs test as a field test instead of a simulated test",
    )
    general_group.add_argument(
        "--test_filter",
        action="store",
        default="",
        help="The test filter, if not specified all tests will run. "
        + "See https://docs.pytest.org/en/latest/how-to/usage.html#specifying-tests-selecting-tests",
    )
    general_group.add_argument(
        "--blue_full_system_runtime_dir",
        type=str,
        help="Blue full_system runtime directory",
        default=os.path.join(RUNTIME_DIR, "blue"),
    )
    general_group.add_argument(
        "--yellow_full_system_runtime_dir",
        type=str,
        help="Yellow full_system runtime directory",
        default=os.path.join(RUNTIME_DIR, "yellow"),
    )
    general_group.add_argument(
        "--layout",
        action="store",
        help="Which layout to run, if not specified the last layout will run",
    )
    general_group.add_argument(
        "--debug_blue_full_system",
        action="store_true",
        default=False,
        help="Debug blue full_system",
    )
    general_group.add_argument(
        "--debug_yellow_full_system",
        action="store_true",
        default=False,
        help="Debug yellow full_system",
    )
    general_group.add_argument(
        "--show_gamecontroller_logs",
        action="store_true",
        default=False,
        help="Show gamecontroller logs",
    )

    simulated_group = parser.add_argument_group("Simulated test arguments")
    simulated_group.add_argument(
        "--ci_mode",
        action="store_true",
        default=False,
        help="Run simulator at faster speed",
    )
    simulated_group.add_argument(
        "--simulator_runtime_dir",
        type=str,
        help="Simulator runtime directory",
        default=RUNTIME_DIR,
    )
    simulated_group.add_argument(
        "--debug_simulator",
        action="store_true",
        default=False,
        help="Debug the simulator",
    )
    simulated_group.add_argument(
        "--enable_thunderscope", action="store_true", help="Enable thunderscope"
    )
    simulated_group.add_argument(
        "--enable_realism",
        action="store_true",
        default=False,
        help="Use realism in the simulator",
    )

    field_group = parser.add_argument_group("Field test arguments")
    field_group.add_argument(
        "--interface",
        action="store",
        type=str,
        default=None,
        help="Which interface to communicate over",
    )
    field_group.add_argument(
        "--vision_interface",
        action="store",
        type=str,
        default=None,
        help="Which interface to listen for SSL vision on, defaults to --interface "
        + "(open loop field tests only)",
    )
    field_group.add_argument(
        "--vision_robot_id",
        action="store",
        type=int,
        default=None,
        help="The id vision sees the tested robot as, if it differs from the "
        + "robot's id (open loop field tests only)",
    )
    field_group.add_argument(
        "--angle_deg",
        action="store",
        type=float,
        default=0.0,
        help="The local-frame heading to drive at in degrees, 0 is forward and "
        + "positive angles increase CCW (open loop angle field test, "
        + "and linear and brake dribbler tests)",
    )
    field_group.add_argument(
        "--test_type",
        action="store",
        choices=["spin", "linear", "brake", "pickup"],
        default=None,
        help="Which dribbler test to run, see dribbler_test.py for what each one "
        + "does and the arguments it needs (dribbler test only)",
    )
    field_group.add_argument(
        "--duration_s",
        action="store",
        type=float,
        default=None,
        help="How long to speed up for (spin and linear), or to drive for before "
        + "braking (brake), in seconds (dribbler test only)",
    )
    field_group.add_argument(
        "--speed_m_per_s",
        action="store",
        type=float,
        default=None,
        help="The speed to drive at (brake and pickup dribbler tests only)",
    )
    field_group.add_argument(
        "--acceleration_m_per_s_2",
        action="store",
        type=float,
        default=None,
        help="How quickly to speed up (linear dribbler test only)",
    )
    field_group.add_argument(
        "--angular_acceleration_deg_per_s_2",
        action="store",
        type=float,
        default=None,
        help="How quickly to speed up the spin, positive is CCW and negative is CW "
        + "(spin dribbler test only)",
    )
    field_group.add_argument(
        "--csv_name",
        action="store",
        type=str,
        default=None,
        help="Name of a CSV file in ~/Documents/open_loop_robot_testing or "
        + "~/Documents/dribbling_robot_testing to also log "
        + "the values sent to PlotJuggler to, appended to if it exists "
        + "(open loop field tests only)",
    )
    field_group.add_argument(
        "--channel",
        action="store",
        type=int,
        default=0,
        help="Which channel to communicate over",
    )
    field_group.add_argument(
        "--estop_baudrate",
        action="store",
        type=int,
        default=115200,
        help="Estop Baudrate",
    )
    field_group.add_argument(
        "--run_yellow",
        action="store_true",
        default=False,
        help="Run the test with friendly robots in yellow mode",
    )

    estop_group = field_group.add_mutually_exclusive_group()
    estop_group.add_argument(
        "--keyboard_estop",
        action="store_true",
        default=False,
        help="Allows the use of the spacebar as an estop instead of a physical one",
    )
    estop_group.add_argument(
        "--disable_communication",
        action="store_true",
        default=False,
        help="Disables checking for estop plugged in (ONLY USE FOR LOCAL TESTING)",
    )

    return parser.parse_known_args()[0] if allow_unrecognized else parser.parse_args()


def pytest_main(file):
    """Runs the pytest file

    :param file: The test file to run
    """
    args = load_command_line_arguments(allow_unrecognized=True)

    # Run the test, -s disables all capturing at -vv increases verbosity
    # -W ignore::DeprecationWarning ignores deprecation warnings that spam the output
    sys.exit(
        pytest.main(
            ["-svv", "-W ignore::DeprecationWarning", "-k", args.test_filter, file]
        )
    )
