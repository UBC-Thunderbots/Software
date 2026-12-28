# Qt libs must be preloaded before any Qt binding is imported, so the imports
# below deliberately come after preload_bundled_qt_libs(). This is necessary
# for the Qt libs used in validation geometries.
# TODO: Place this in a more appropriate place that would also consistently
#       load before any Qt libs. Perhaps could be fixed by bazel changes.
# ruff: noqa: E402

from software.thunderscope.qt_dependency_bootstrap import prepare

prepare()

import argparse
import ast
import logging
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
    try:
        os.makedirs(runtime_dir)
    except OSError:
        # Retry if there is conflict
        return get_runtime_dir()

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
        "--blue_fullsystem_runtime_dir",
        type=str,
        help="Blue Fullsystem runtime directory",
        default=os.path.join(RUNTIME_DIR, "blue"),
    )
    general_group.add_argument(
        "--yellow_fullsystem_runtime_dir",
        type=str,
        help="Yellow Fullsystem runtime directory",
        default=os.path.join(RUNTIME_DIR, "yellow"),
    )
    general_group.add_argument(
        "--layout",
        action="store",
        help="Which layout to run, if not specified the last layout will run",
    )
    general_group.add_argument(
        "--debug_blue_fullsystem",
        action="store_true",
        default=False,
        help="Debug blue Fullsystem",
    )
    general_group.add_argument(
        "--debug_yellow_fullsystem",
        action="store_true",
        default=False,
        help="Debug yellow Fullsystem",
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


def _file_has_gameplay_test(path: str) -> bool:
    """Returns whether a Python file defines a test using gameplay_test_runner.

    Parses the file and looks for a test function with gameplay_test_runner as a parameter.

    :param path: absolute path to the Python file to inspect.
    :return: True if the file contains a gameplay_test_runner test.
    """
    try:
        with open(path) as test_file:
            tree = ast.parse(test_file.read(), filename=path)
    except (OSError, SyntaxError):
        return False

    for node in ast.walk(tree):
        if not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            continue
        if not node.name.startswith("test"):
            continue
        arg_names = {
            arg.arg
            for arg in node.args.posonlyargs + node.args.args + node.args.kwonlyargs
        }
        if "gameplay_test_runner" in arg_names:
            return True
    return False


def discover_tests() -> list[tuple[str, str]]:
    """Discovers gameplay tests from the workspace source tree.

    Returns every test file containing a test that uses the gameplay_test_runner fixture.

    :return: list of (display_name, absolute_path) tuples, sorted by name.
    """
    workspace = os.environ.get("BUILD_WORKSPACE_DIRECTORY")
    if not workspace:
        logging.warning("BUILD_WORKSPACE_DIRECTORY is not set; cannot discover tests")
        return []

    software_dir = os.path.join(workspace, "software")
    tests = []
    for root, _, files in os.walk(software_dir):
        for name in files:
            if not name.endswith("_test.py"):
                continue

            path = os.path.join(root, name)
            if _file_has_gameplay_test(path):
                tests.append((os.path.relpath(path, software_dir), path))

    return sorted(tests)
