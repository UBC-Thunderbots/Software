from typing import Callable

import software.python_bindings as tbots_cpp

import software.ai.stp.play.defense.defense_play_test as defense_play_test
from software.gameplay_tests.fixture import simulated_test_runner
from software.gameplay_tests.simulated_test_runner import SimulatedTestRunner
from software.gameplay_tests.util import load_command_line_arguments, pytest_main


def assert_deterministic_test(
    test_scenario: Callable[[SimulatedTestRunner], None],
    iterations,
) -> None:
    """Runs a simulated gameplay test multiple times and checks the simulator logs match.

    :param test: Function that runs the scenario against a test runner
    :param iterations: Number of times to test the scenario
    """
    args = load_command_line_arguments(allow_unrecognized=True)

    simulator_state_logs = []

    for replay_index in range(iterations):
        runner_generator = simulated_test_runner(args)
        try:
            runner = next(runner_generator)
            test_scenario(runner)
            simulator_state_logs.append(runner.simulator_state_log)
        finally:
            runner_generator.close()

    # Make sure all simulator states in all logs are exactly equal
    first_log = simulator_state_logs.pop()
    for log in simulator_state_logs:
        assert len(log) == len(first_log)
        for i in range(len(log)):
            assert first_log[i] == log[i]

    print(f"All {len(first_log)} ticks of {iterations} iterations are the same.")


def test_defense_play_determinism():
    assert_deterministic_test(
        lambda runner: defense_play_test.test_defense_play(
            runner,
            [
                tbots_cpp.Point(-3, 1.5),
                tbots_cpp.Point(-3, 0.5),
                tbots_cpp.Point(-3, -0.5),
                tbots_cpp.Point(-3, -1.5),
                tbots_cpp.Point(-3, 1),
                tbots_cpp.Point(-3, 0.75),
            ],
            [
                tbots_cpp.Point(1, -0.25),
                tbots_cpp.Point(1, -1.25),
                tbots_cpp.Point(2, -0.25),
                tbots_cpp.Point(2, -1.25),
                tbots_cpp.Point(2, -1),
            ],
        ),
        iterations=2,
    )


if __name__ == "__main__":
    pytest_main(__file__)
