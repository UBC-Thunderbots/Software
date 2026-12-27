import time
from typing import override

import proto.import_all_protos as protos
from extlibs.er_force_sim.src.protobuf.world_pb2 import SimulatorState
from software.gameplay_tests.tbots_test_runner import TbotsTestRunner
from software.gameplay_tests.validation import validation
from software.logger.logger import create_logger
from software.py_constants import (
    DEFAULT_SIMULATOR_TICK_RATE_SECONDS_PER_TICK,
    MILLISECONDS_PER_SECOND,
)
from software.thunderscope.thread_safe_buffer import ThreadSafeBuffer

logger = create_logger(__name__)

TICK_DURATION_S = DEFAULT_SIMULATOR_TICK_RATE_SECONDS_PER_TICK


class SimulatedTestRunner(TbotsTestRunner):
    """Run a simulated test"""

    def __init__(
        self,
        test_name,
        thunderscope,
        simulator_proto_unix_io,
        blue_fullsystem_proto_unix_io,
        yellow_fullsystem_proto_unix_io,
        gamecontroller,
        ci_mode=False,
        owns_thunderscope=True,
    ):
        """Initialize the SimulatorTestRunner

        :param test_name: The name of the test to run
        :param thunderscope: The Thunderscope to use, None if not used
        :param simulator_proto_unix_io: The simulator proto unix io to use
        :param blue_fullsystem_proto_unix_io: The blue Fullsystem proto unix io to use
        :param yellow_fullsystem_proto_unix_io: The yellow Fullsystem proto unix io to use
        :param gamecontroller: The gamecontroller context managed instance
        :param ci_mode: Run test as fast as possible
        :param owns_thunderscope: Whether this runner controls the Thunderscope
            lifecycle (False when binding to an open Thunderscope in test mode)
        """
        super(SimulatedTestRunner, self).__init__(
            test_name,
            thunderscope,
            blue_fullsystem_proto_unix_io,
            yellow_fullsystem_proto_unix_io,
            gamecontroller,
            owns_thunderscope=owns_thunderscope,
        )
        self.simulator_proto_unix_io = simulator_proto_unix_io
        self.simulator_state_buffer = ThreadSafeBuffer(1, SimulatorState)
        self.ci_mode = ci_mode
        self.simulator_state_log = []

        simulator_proto_unix_io.register_observer(
            SimulatorState, self.simulator_state_buffer
        )

    @override
    def set_world_state(self, worldstate: protos.WorldState):
        """Sets the simulation worldstate

        :param worldstate: proto containing the desired worldstate
        """
        self.simulator_proto_unix_io.send_proto(protos.WorldState, worldstate)

    @override
    def _pre_run_setup(self, setup: (lambda: None)):
        """Run setup and wait until simulator has received game state

        :param setup: Function that sets up the world state
        """
        world_state_received_buffer = ThreadSafeBuffer(
            1, protos.WorldStateReceivedTrigger
        )
        self.simulator_proto_unix_io.register_observer(
            protos.WorldStateReceivedTrigger, world_state_received_buffer
        )

        setup()

        world_state_received_buffer.get(block=True, timeout=None, return_cached=False)

    @override
    def _runner(
        self,
        always_validation_sequence_set,
        eventually_validation_sequence_set,
        test_timeout_s,
        gc_cmd_with_delay,
    ):
        time_elapsed_s = 0

        while time_elapsed_s < test_timeout_s:
            processing_start_time = time.time()

            # Send scheduled GC commands
            for delay, cmd, team in gc_cmd_with_delay:
                if delay <= time_elapsed_s:
                    self.gamecontroller.send_gc_command(gc_command=cmd, team=team)
                    gc_cmd_with_delay.remove((delay, cmd, team))

            tick = protos.SimulatorTick(
                milliseconds=TICK_DURATION_S * MILLISECONDS_PER_SECOND
            )
            self.simulator_proto_unix_io.send_proto(protos.SimulatorTick, tick)
            time_elapsed_s += TICK_DURATION_S

            world = self.world_buffer.get(block=True, timeout=None, return_cached=False)

            # We block until the simulator finishes a tick.
            sim_state = self.simulator_state_buffer.get(
                block=True, timeout=None, return_cached=False
            )

            self.simulator_state_log.append(sim_state)

            # get the time difference after we get the primitive (after any blocking that happened)
            processing_time = time.time() - processing_start_time

            # if the time we have blocked is less than a tick, sleep for the remaining time (for Thunderscope only)
            if (
                self.thunderscope
                and not self.ci_mode
                and TICK_DURATION_S > processing_time
            ):
                time.sleep(TICK_DURATION_S - processing_time)

            # Validate
            (
                eventually_validation_proto_set,
                always_validation_proto_set,
            ) = validation.run_validation_sequence_sets(
                world,
                eventually_validation_sequence_set,
                always_validation_sequence_set,
            )

            # Set the test name
            eventually_validation_proto_set.test_name = self.test_name
            always_validation_proto_set.test_name = self.test_name

            # Send out the validation proto to Fullsystem
            # for visualization and logging for replays.
            if self.is_yellow_friendly:
                self.yellow_fullsystem_proto_unix_io.send_proto(
                    protos.ValidationProtoSet, eventually_validation_proto_set
                )
                self.yellow_fullsystem_proto_unix_io.send_proto(
                    protos.ValidationProtoSet, always_validation_proto_set
                )
            else:
                self.blue_fullsystem_proto_unix_io.send_proto(
                    protos.ValidationProtoSet, eventually_validation_proto_set
                )
                self.blue_fullsystem_proto_unix_io.send_proto(
                    protos.ValidationProtoSet, always_validation_proto_set
                )

            if any(len(seq) > 0 for seq in always_validation_sequence_set):
                # Check that all always validations are always valid
                validation.check_validation(always_validation_proto_set)
            else:
                # If there are no always validations, check eventually validations to end test early
                try:
                    validation.check_validation(eventually_validation_proto_set)
                    break
                except AssertionError:
                    pass

        # Check that all eventually validations are eventually valid
        validation.check_validation(eventually_validation_proto_set)

        self._stopper()
