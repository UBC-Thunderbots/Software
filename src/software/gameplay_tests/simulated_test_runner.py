from __future__ import annotations

import queue
import time
from collections.abc import Callable
from typing import TYPE_CHECKING, override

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

if TYPE_CHECKING:
    from proto.ssl_gc_common_pb2 import Team as SslTeam
    from software.gameplay_tests.validation.validation import Validation
    from software.thunderscope.binary_context_managers.game_controller import (
        Gamecontroller,
    )
    from software.thunderscope.proto_unix_io import ProtoUnixIO
    from software.thunderscope.thunderscope import Thunderscope

logger = create_logger(__name__)

TICK_DURATION_S = DEFAULT_SIMULATOR_TICK_RATE_SECONDS_PER_TICK


class SimulatedTestRunner(TbotsTestRunner):
    """Run a simulated test"""

    def __init__(
        self,
        test_name: str,
        thunderscope: Thunderscope | None,
        simulator_proto_unix_io: ProtoUnixIO,
        blue_fullsystem_proto_unix_io: ProtoUnixIO,
        yellow_fullsystem_proto_unix_io: ProtoUnixIO,
        gamecontroller: Gamecontroller,
        ci_mode: bool = False,
        owns_thunderscope: bool = True,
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

        self._register_observer(
            simulator_proto_unix_io, SimulatorState, self.simulator_state_buffer
        )

    @override
    def set_world_state(self, worldstate: protos.WorldState):
        """Sets the simulation worldstate

        :param worldstate: proto containing the desired worldstate
        """
        self.simulator_proto_unix_io.send_proto(protos.WorldState, worldstate)

    @override
    def _pre_run_setup(self, setup: Callable[[], None]):
        """Run setup and wait until simulator has received game state

        :param setup: Function that sets up the world state
        """
        if self._is_cancelled():
            return

        world_state_received_buffer = ThreadSafeBuffer(
            1, protos.WorldStateReceivedTrigger
        )
        self._register_observer(
            self.simulator_proto_unix_io,
            protos.WorldStateReceivedTrigger,
            world_state_received_buffer,
        )

        setup()

        while not self._is_cancelled():
            try:
                world_state_received_buffer.get(
                    block=True, timeout=0.1, return_cached=False
                )
                return
            except queue.Empty:
                continue

    def _get_buffer_or_cancelled(self, buffer: ThreadSafeBuffer):
        """Wait for a new message, returning None if the run is cancelled.

        :param buffer: The ThreadSafeBuffer to read from
        :return: The next message, or None if the run was cancelled
        """
        while not self._is_cancelled():
            try:
                return buffer.get(block=True, timeout=0.1, return_cached=False)
            except queue.Empty:
                continue
        return None

    @override
    def _runner(
        self,
        always_validation_sequence_set: list[list[Validation]],
        eventually_validation_sequence_set: list[list[Validation]],
        test_timeout_s: float,
        gc_cmd_with_delay: list[tuple[float, protos.Command.Type, SslTeam]],
    ):
        time_elapsed_s = 0
        eventually_validation_proto_set = None
        has_eventually_validations = any(
            len(seq) > 0 for seq in eventually_validation_sequence_set
        )

        while time_elapsed_s < test_timeout_s and not self._is_cancelled():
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

            world = self._get_buffer_or_cancelled(self.world_buffer)
            if world is None:
                break

            # We block until the simulator finishes a tick.
            sim_state = self._get_buffer_or_cancelled(self.simulator_state_buffer)
            if sim_state is None or self._is_cancelled():
                break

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
            elif has_eventually_validations:
                # If there are eventually validations, check them to end the test early
                try:
                    validation.check_validation(eventually_validation_proto_set)
                    break
                except AssertionError:
                    pass

        # Check that all eventually validations are eventually valid unless
        # the run was cancelled before completing.
        if eventually_validation_proto_set is not None and not self._is_cancelled():
            validation.check_validation(eventually_validation_proto_set)

        self._stopper()
