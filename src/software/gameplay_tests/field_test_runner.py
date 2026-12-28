from __future__ import annotations

import queue
import threading
import time
from collections.abc import Callable
from typing import TYPE_CHECKING, override

import proto.import_all_protos as protos
from proto.import_all_protos import ValidationProtoSet, WorldState
from software.gameplay_tests.tbots_test_runner import TbotsTestRunner
from software.gameplay_tests.validation import validation
from software.logger.logger import create_logger

if TYPE_CHECKING:
    from proto.ssl_gc_common_pb2 import Team as SslTeam
    from software.gameplay_tests.validation.validation import Validation
    from software.thunderscope.binary_context_managers.game_controller import (
        Gamecontroller,
    )
    from software.thunderscope.proto_unix_io import ProtoUnixIO
    from software.thunderscope.robot_communication import RobotCommunication
    from software.thunderscope.thunderscope import Thunderscope

logger = create_logger(__name__)

WORLD_BUFFER_TIMEOUT = 5.0


class FieldTestRunner(TbotsTestRunner):
    """Run a field test"""

    def __init__(
        self,
        test_name: str,
        thunderscope: Thunderscope | None,
        blue_fullsystem_proto_unix_io: ProtoUnixIO,
        yellow_fullsystem_proto_unix_io: ProtoUnixIO,
        gamecontroller: Gamecontroller,
        robot_communication: RobotCommunication,
        is_yellow_friendly: bool = False,
        owns_thunderscope: bool = True,
        cancel_event: threading.Event | None = None,
    ):
        """Initialize the FieldTestRunner

        :param test_name: The name of the test to run
        :param thunderscope: The Thunderscope to use, None if not used
        :param blue_fullsystem_proto_unix_io: The blue Fullsystem proto unix io to use
        :param yellow_fullsystem_proto_unix_io: The yellow Fullsystem proto unix io to use
        :param gamecontroller: The gamecontroller context managed instance
        :param robot_communication: The robot communication instance
        :param is_yellow_friendly: if yellow is the friendly team
        :param owns_thunderscope: Whether this runner controls the Thunderscope
            lifecycle (False when binding to an open Thunderscope in test mode)
        :param cancel_event: Optional event that signals the test was cancelled
        """
        super(FieldTestRunner, self).__init__(
            test_name,
            thunderscope,
            blue_fullsystem_proto_unix_io,
            yellow_fullsystem_proto_unix_io,
            gamecontroller,
            is_yellow_friendly,
            owns_thunderscope=owns_thunderscope,
        )
        self.is_yellow_friendly = is_yellow_friendly
        self.robot_communication = robot_communication
        self.cancel_event = cancel_event

        self._survey_field_robots()

    @override
    def set_world_state(self, world_state: WorldState):
        # TODO (#3369): add visualization for setup instead of just logging warning
        logger.warning(
            "set_world_state called in field test: "
            "assuming robots are initialized according to the given parameters"
        )

    @override
    def _pre_run_setup(self, setup: Callable[[], None]):
        """Wait for estop to be in play state before running setup

        :param setup: Function that sets up the world state
        """
        self._wait_for_estop_play()
        if self._is_cancelled():
            return
        setup()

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

            # Check for new GC commands at this time step
            for delay, cmd, team in gc_cmd_with_delay:
                # If delay matches time
                if delay <= time_elapsed_s:
                    # send command
                    self.gamecontroller.send_gc_command(gc_command=cmd, team=team)
                    # remove command from the list
                    gc_cmd_with_delay.remove((delay, cmd, team))

            # Try to get the world; if can't receive for timeout,
            # something went wrong with either Fullsystem or SSL Vision
            world = None
            world_wait_start = time.time()
            while not self._is_cancelled():
                try:
                    world = self.world_buffer.get(
                        block=True, timeout=0.1, return_cached=False
                    )
                    break
                except queue.Empty:
                    if time.time() - world_wait_start >= WORLD_BUFFER_TIMEOUT:
                        raise Exception(
                            f"No World was received for {WORLD_BUFFER_TIMEOUT} seconds. Ending test early."
                        )
            if world is None:
                break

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

            if self.is_yellow_friendly:
                self.yellow_fullsystem_proto_unix_io.send_proto(
                    ValidationProtoSet, eventually_validation_proto_set
                )
                self.yellow_fullsystem_proto_unix_io.send_proto(
                    ValidationProtoSet, always_validation_proto_set
                )
            else:
                self.blue_fullsystem_proto_unix_io.send_proto(
                    ValidationProtoSet, eventually_validation_proto_set
                )
                self.blue_fullsystem_proto_unix_io.send_proto(
                    ValidationProtoSet, always_validation_proto_set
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

            time_elapsed_s += time.time() - processing_start_time

        # Check that all eventually validations are eventually valid unless
        # the run was cancelled before completing.
        if eventually_validation_proto_set is not None and not self._is_cancelled():
            validation.check_validation(eventually_validation_proto_set)

        self._stopper()

    def _wait_for_estop_play(self):
        """Blocks until the estop is in the PLAY state, or the run is cancelled."""
        if self.robot_communication.estop_is_playing:
            return

        logger.info("\x1b[33m" + "Waiting for Estop to be in PLAY state..." + "\x1b[0m")
        while not self.robot_communication.estop_is_playing:
            if self._is_cancelled():
                return
            time.sleep(0.1)
        logger.info(
            "\x1b[32m" + "Estop is in PLAY state. Proceeding with test." + "\x1b[0m"
        )

    def _survey_field_robots(self):
        logger.info("determining robots on field")
        # survey field for available robot ids
        survey_start_time = time.time()
        self.friendly_robot_ids_field = []
        while (
            time.time() - survey_start_time < WORLD_BUFFER_TIMEOUT
            and not self._is_cancelled()
        ):
            try:
                world = self.world_buffer.get(
                    block=True, timeout=0.1, return_cached=False
                )
                self.initial_world = world
                self.friendly_robot_ids_field = [
                    robot.id for robot in world.friendly_team.team_robots
                ]

                if len(self.friendly_robot_ids_field) > 0:
                    logger.info(f"friendly team ids {self.friendly_robot_ids_field}")
                    break
            except queue.Empty:
                continue

        if self._is_cancelled():
            return
        if len(self.friendly_robot_ids_field) == 0:
            raise Exception("no friendly robots found on field within timeout")
