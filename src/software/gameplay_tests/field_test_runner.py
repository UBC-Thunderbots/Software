import queue
import time
from typing import override

from proto.import_all_protos import ThunderbotsConfig, ValidationProtoSet, WorldState
from pyqtgraph.Qt import QtWidgets
from software.gameplay_tests.tbots_test_runner import TbotsTestRunner
from software.gameplay_tests.validation import validation
from software.logger.logger import create_logger
from software.thunderscope.thread_safe_buffer import ThreadSafeBuffer

logger = create_logger(__name__)

WORLD_BUFFER_TIMEOUT = 5.0

# Thunderscope sends its initial config 5 seconds after its widgets are created
INITIAL_CONFIG_TIMEOUT_S = 15.0
# Time for the AI to apply the config, which it does on its next World update
CONFIG_APPLY_DELAY_S = 0.5


class FieldTestRunner(TbotsTestRunner):
    """Run a field test"""

    def __init__(
        self,
        test_name,
        thunderscope,
        blue_fullsystem_proto_unix_io,
        yellow_fullsystem_proto_unix_io,
        gamecontroller,
        robot_communication,
        is_yellow_friendly=False,
    ):
        """Initialize the FieldTestRunner

        :param test_name: The name of the test to run
        :param thunderscope: The Thunderscope to use, None if not used
        :param blue_fullsystem_proto_unix_io: The blue Fullsystem proto unix io to use
        :param yellow_fullsystem_proto_unix_io: The yellow Fullsystem proto unix io to use
        :param gamecontroller: The gamecontroller context managed instance
        :param robot_communication: The robot communication instance
        :param: is_yellow_friendly: if yellow is the friendly team
        """
        super(FieldTestRunner, self).__init__(
            test_name,
            thunderscope,
            blue_fullsystem_proto_unix_io,
            yellow_fullsystem_proto_unix_io,
            gamecontroller,
            is_yellow_friendly,
        )
        self.is_yellow_friendly = is_yellow_friendly
        self.robot_communication = robot_communication

        self.config_buffer = ThreadSafeBuffer(
            buffer_size=1, protobuf_type=ThunderbotsConfig
        )
        friendly_proto_unix_io = (
            yellow_fullsystem_proto_unix_io
            if is_yellow_friendly
            else blue_fullsystem_proto_unix_io
        )
        friendly_proto_unix_io.register_observer(ThunderbotsConfig, self.config_buffer)

        self._survey_field_robots()

    @override
    def set_world_state(self, world_state: WorldState):
        # TODO (#3369): add visualization for setup instead of just logging warning
        logger.warning(
            "set_world_state called in field test: "
            "assuming robots are initialized according to the given parameters"
        )

    @override
    def _pre_run_setup(self, setup: (lambda: None)):
        """Wait for the initial config to be applied and for estop to be in play
        state before running setup

        :param setup: Function that sets up the world state
        """
        self._wait_for_initial_config()
        self._wait_for_estop_play()
        setup()

    @override
    def _runner(
        self,
        always_validation_sequence_set,
        eventually_validation_sequence_set,
        test_timeout_s,
        gc_cmd_with_delay,
    ):
        time_elapsed_s = 0
        has_eventually_validations = any(
            len(seq) > 0 for seq in eventually_validation_sequence_set
        )

        while time_elapsed_s < test_timeout_s:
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
            try:
                world = self.world_buffer.get(block=True, timeout=WORLD_BUFFER_TIMEOUT)
            except queue.Empty:
                raise Exception(
                    f"No World was received for {WORLD_BUFFER_TIMEOUT} seconds. Ending test early."
                )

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

        # Check that all eventually validations are eventually valid
        validation.check_validation(eventually_validation_proto_set)

        self._stopper()

    def _wait_for_initial_config(self):
        """Blocks until Thunderscope has sent its initial config to Fullsystem.

        The AI clears any play/tactic override when it receives a config, so if the
        config arrived after setup, the tactics under test would be replaced by
        HaltPlay partway through the test.
        """
        if not self.thunderscope:
            return

        logger.info("Waiting for initial config to be sent to Fullsystem...")
        deadline = time.time() + INITIAL_CONFIG_TIMEOUT_S
        while self.config_buffer.get(block=False, return_cached=False) is None:
            if time.time() > deadline:
                raise Exception(
                    f"Initial config was not sent within {INITIAL_CONFIG_TIMEOUT_S} seconds"
                )
            # The config is sent by a Qt timer, but the Qt event loop does not start
            # until Thunderscope is shown, so we need to process events ourselves
            QtWidgets.QApplication.processEvents()
            time.sleep(0.01)

        time.sleep(CONFIG_APPLY_DELAY_S)

    def _wait_for_estop_play(self):
        """Blocks until the estop is in the PLAY state"""
        if self.robot_communication.estop_is_playing:
            return

        logger.info("\x1b[33m" + "Waiting for Estop to be in PLAY state..." + "\x1b[0m")
        while not self.robot_communication.estop_is_playing:
            time.sleep(0.1)
        logger.info(
            "\x1b[32m" + "Estop is in PLAY state. Proceeding with test." + "\x1b[0m"
        )

    def _survey_field_robots(self):
        logger.info("determining robots on field")
        # survey field for available robot ids
        survey_start_time = time.time()
        self.friendly_robot_ids_field = []
        while time.time() - survey_start_time < WORLD_BUFFER_TIMEOUT:
            try:
                world = self.world_buffer.get(block=True, timeout=0.1)
                self.initial_world = world
                self.friendly_robot_ids_field = [
                    robot.id for robot in world.friendly_team.team_robots
                ]

                if len(self.friendly_robot_ids_field) > 0:
                    logger.info(f"friendly team ids {self.friendly_robot_ids_field}")
                    break
            except queue.Empty:
                continue

        if len(self.friendly_robot_ids_field) == 0:
            raise Exception("no friendly robots found on field within timeout")
