from __future__ import annotations

import fcntl
import itertools
import logging
import os
import queue
import random
import select
import socket
import threading
import time
from subprocess import Popen
from typing import Any, Final

import netifaces
import proto.import_all_protos as protos
import software.python_bindings as tbots_cpp
from proto.message_translation.tbots_protobuf import create_default_world_state
from proto.ssl_gc_common_pb2 import Team as SslTeam
from python.runfiles import runfiles
from software.networking.ssl_proto_communication import (
    SslSocket,
    SslSocketProtoParseException,
)
from software.py_constants import (
    DIV_B_NUM_ROBOTS,
    SECONDS_PER_NANOSECOND,
    SSL_REFEREE_PORT,
)
from software.thunderscope.binary_context_managers.util import kill_cmd_if_running
from software.thunderscope.common.thread_safe_circular_buffer import (
    ThreadSafeCircularBuffer,
)
from software.thunderscope.field_frame import rotate_pose_180
from software.thunderscope.proto_unix_io import ProtoUnixIO
from software.thunderscope.thread_safe_buffer import ThreadSafeBuffer
from software.thunderscope.time_provider import time_provider_instance
from software.thunderscope.util import is_current_platform_macos


class Gamecontroller:
    """Gamecontroller Context Manager"""

    CI_MODE_LAUNCH_DELAY_S = 0.3
    CI_MODE_OUTPUT_RECEIVE_BUFFER_SIZE = 9000
    REFEREE_IP = "224.5.23.1"
    RESET_MATCH_DELAY_S = 1
    NO_GAME_PROGRESS_DURATION_S = 120
    REFEREE_COMMAND_TIMEOUT_S = 5.0
    CI_RESPONSE_TIMEOUT_S = 5.0
    REFEREE_ACK_BUFFER_SIZE = 1000

    GC_PORT_LOCK = "/tmp/tbots_gc_port.lock"
    GC_PORT_STATE = "/tmp/tbots_gc_last_port.txt"

    # Bazel stages the Gamecontroller binary at this path
    GAMECONTROLLER_RUNFILES_PATH: Final = (
        "_main/software/thunderscope/binary_context_managers/gamecontroller"
    )

    def __init__(
        self,
        suppress_logs: bool = False,
        use_conventional_port: bool = False,
        automate_referee: bool = False,
        parallelized: bool = False,
    ) -> None:
        """Run Gamecontroller

        :param suppress_logs: True if logs should be suppressed
        :param use_conventional_port: True when using static referee port. False for dynamic port assignments.
        :param automate_referee: True if referee commands should be automated.
        :param parallelized: True when this is one of many Gamecontrollers running at once.
        """
        self.suppress_logs = suppress_logs
        self.automate_referee = automate_referee
        self.parallelized = parallelized

        self.use_conventional_port = use_conventional_port
        self.referee_port = None
        self.ci_port = None
        # this allows gamecontroller to listen to override commands
        self.command_override_buffer = ThreadSafeBuffer(
            buffer_size=2, protobuf_type=protos.ManualGCCommand
        )

        self.simulator_proto_unix_io = None
        self.blue_team_world_buffer = ThreadSafeCircularBuffer(
            buffer_size=1, protobuf_type=protos.World
        )
        self.latest_world = None
        self.blue_removed_robot_ids = queue.Queue()
        self.yellow_removed_robot_ids = queue.Queue()
        self.processed_event_ids = set()
        self.last_stage_time_left = None
        self.pause_start_timestamp = None

        # Synchronization to wait until the referee message corresponding to a
        # sent command has been received by the active full systems
        self._referee_ack_condition = threading.Condition()
        self._referee_ack_buffers: dict[str, ThreadSafeBuffer] = {}
        self._received_referee_acks: dict[str, set[tuple[int, int]]] = {}
        self._referee_ack_threads: list[threading.Thread] = []
        self._stop_referee_ack_threads = threading.Event()
        self._referee_callback_thread = threading.local()
        self._referee_listener_ready = False
        self._last_referee_command_counter = 0
        self._ci_socket_lock = threading.Lock()

    def get_referee_port(self) -> int:
        """Sometimes, the port that we are using changes depending on context.
        We want a getter function that returns the port we are using.

        :return: the port that the game controller is currently using!
        """
        return self.referee_port

    def __enter__(self) -> Gamecontroller:
        """Enter the gamecontroller context manager.

        :return: gamecontroller context managed instance
        """
        command = [self.__get_gamecontroller_path(), "--timeAcquisitionMode", "ci"]

        lock_fd = None
        if not self.use_conventional_port:
            # Acquire mutex for port assignments over IPC as they are critical sections
            lock_fd = open(Gamecontroller.GC_PORT_LOCK, "w")
            fcntl.flock(lock_fd, fcntl.LOCK_EX)

        try:
            if self.use_conventional_port:
                kill_cmd_if_running(command)
                if not self.is_valid_port(SSL_REFEREE_PORT):
                    raise OSError(
                        f"Cannot use port {SSL_REFEREE_PORT} for Gamecontroller"
                    )
                self.referee_port = SSL_REFEREE_PORT
                self.ci_port = self.next_free_port(Gamecontroller.GC_PORT_STATE)
            else:
                self.referee_port = self.next_free_port(Gamecontroller.GC_PORT_STATE)
                self.ci_port = self.next_free_port(Gamecontroller.GC_PORT_STATE)

            command += ["-publishAddress", f"{self.REFEREE_IP}:{self.referee_port}"]
            command += ["-ciAddress", f"localhost:{self.ci_port}"]
            if self.parallelized:
                # One of many GCs running at once: no web UI and all-dynamic ports so
                # instances don't collide on the fixed UI / autoref ports.
                command += [
                    "-address",
                    "localhost:0",
                    "-autorefAddress",
                    "localhost:0",
                    "-remoteControlAddress",
                    "localhost:0",
                    "-teamAddress",
                    "localhost:0",
                    "-backendOnly",
                ]

            if self.suppress_logs:
                with open(os.devnull, "w") as fp:
                    self.gamecontroller_proc = Popen(command, stdout=fp, stderr=fp)
            else:
                self.gamecontroller_proc = Popen(command)

            time.sleep(Gamecontroller.CI_MODE_LAUNCH_DELAY_S)
        finally:
            if lock_fd is not None:
                fcntl.flock(lock_fd, fcntl.LOCK_UN)
                lock_fd.close()

        self.ci_socket = SslSocket(self.ci_port)

        return self

    def __exit__(self, type, value, traceback) -> None:
        """Exit the gamecontroller context manager.

        :param type: The type of exception that was raised
        :param value: The exception that was raised
        :param traceback: The traceback of the exception
        """
        self._stop_referee_ack_threads.set()
        self.gamecontroller_proc.terminate()
        self.gamecontroller_proc.wait()
        self.ci_socket.close()

    def refresh(self):
        """Gets any manual gamecontroller commands from the buffer and executes them"""
        manual_command = self.command_override_buffer.get(return_cached=False)

        while manual_command is not None:
            self.send_gc_command(
                gc_command=manual_command.manual_command.type,
                team=manual_command.manual_command.for_team,
                final_ball_placement_point=(
                    tbots_cpp.Point(
                        manual_command.final_ball_placement_point.x,
                        manual_command.final_ball_placement_point.y,
                    )
                    # HasField checks if the field was manually set by us
                    # as opposed to if a value exists (since a default value always exists)
                    if manual_command.HasField("final_ball_placement_point")
                    else None
                ),
            )
            manual_command = self.command_override_buffer.get(return_cached=False)

    def is_valid_port(self, port):
        """Determine whether or not a given port is valid

        :param port: the port we are checking
        :return: True if a port is valid False otherwise
        """
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)

        try:
            sock.bind(("", port))
            sock.close()
            return True
        except OSError:
            return False

    def next_free_port(
        self, port_counter_path: str, start_port: int = 40000, max_port: int = 65535
    ) -> int:
        """Find and claims the next free port using a file-backed counter to avoid race conditions.
        Ports are assigned monotonically and tracked in port_counter_path.
        Wraps to start_port, when max_port is reached.

        :param port_counter_path: The shared data location for IPC of port assignments
        :param start_port: The port to start looking from
        :param max_port: The maximum port to look up to
        :return: The next free port
        """
        assert start_port < max_port

        try:
            with open(port_counter_path, "r") as f:
                last_port = int(f.read().strip())
        except (FileNotFoundError, ValueError):
            last_port = random.randint(start_port, max_port)

        port = last_port + 1
        if port > max_port:
            port = start_port

        while not self.is_valid_port(port):
            port += 1
            if port > max_port:
                port = start_port

        with open(port_counter_path, "w") as f:
            f.write(str(port))

        return port

    def setup_proto_unix_io(
        self,
        blue_full_system_proto_unix_io: ProtoUnixIO,
        yellow_full_system_proto_unix_io: ProtoUnixIO,
        autoref_proto_unix_io: ProtoUnixIO = None,
        simulator_proto_unix_io: ProtoUnixIO = None,
    ) -> None:
        """Setup gamecontroller io

        :param blue_full_system_proto_unix_io: The proto unix io of the blue full system.
        :param yellow_full_system_proto_unix_io: The proto unix io of the yellow full system.
        :param autoref_proto_unix_io: The proto unix io for the autoref
        :param simulator_proto_unix_io: The socket for the Gamecontroller to interact with the simulator
        """

        full_system_proto_unix_ios = {
            "blue": blue_full_system_proto_unix_io,
            "yellow": yellow_full_system_proto_unix_io,
        }

        def __has_referee_ack_listener(proto_unix_io: ProtoUnixIO) -> bool:
            """Check whether a full system has its referee ack listener attached.

            :param proto_unix_io: The proto unix io of a full system
            :return: True if a referee ack listener is attached
            """
            try:
                return (
                    protos.RefereeAck.DESCRIPTOR.full_name
                    in proto_unix_io.unix_listeners
                )
            except (AttributeError, TypeError):
                return False

        # Only full systems with a RefereeAck listener are actually attached.
        # For example, field tests only run one of the two full systems.
        active_system_names = [
            system_name
            for system_name, proto_unix_io in full_system_proto_unix_ios.items()
            if __has_referee_ack_listener(proto_unix_io)
        ]

        for system_name in active_system_names:
            ack_buffer = ThreadSafeBuffer(
                Gamecontroller.REFEREE_ACK_BUFFER_SIZE, protos.RefereeAck
            )
            self._referee_ack_buffers[system_name] = ack_buffer
            self._received_referee_acks[system_name] = set()
            full_system_proto_unix_ios[system_name].register_observer(
                protos.RefereeAck, ack_buffer
            )
            ack_thread = threading.Thread(
                target=self.__record_referee_acks,
                args=(system_name, ack_buffer),
                daemon=True,
                name=f"referee-ack-{system_name}",
            )
            self._referee_ack_threads.append(ack_thread)
            ack_thread.start()

        def __send_referee_command(data: protos.Referee) -> None:
            """Send a referee command from the gamecontroller to both full
            systems.

            :param data: The referee command to send
            """
            self.__record_referee_command_counter(data.command_counter)
            self._referee_callback_thread.active = True
            try:
                self.__handle_referee(data)
                blue_full_system_proto_unix_io.send_proto(protos.Referee, data)
                yellow_full_system_proto_unix_io.send_proto(protos.Referee, data)
                if autoref_proto_unix_io is not None:
                    autoref_proto_unix_io.send_proto(protos.Referee, data)
            finally:
                self._referee_callback_thread.active = False

        self.receive_referee_command = tbots_cpp.SSLRefereeProtoListener(
            Gamecontroller.REFEREE_IP,
            self.referee_port,
            self.__get_referee_multicast_interface(),
            __send_referee_command,
            True,
        )
        self._referee_listener_ready = True

        blue_full_system_proto_unix_io.register_observer(
            protos.ManualGCCommand, self.command_override_buffer
        )
        yellow_full_system_proto_unix_io.register_observer(
            protos.ManualGCCommand, self.command_override_buffer
        )
        blue_full_system_proto_unix_io.register_observer(
            protos.World, self.blue_team_world_buffer
        )
        self.simulator_proto_unix_io = simulator_proto_unix_io

    def send_gc_command(
        self,
        gc_command: protos.Command,
        team: SslTeam,
        final_ball_placement_point: tbots_cpp.Point = None,
    ) -> Any:
        """Send a ci input to the gamecontroller.

        CiInput -> Input -> Change ->  NewCommand -> Command -> (Type, Team)

        More info here:
        https://github.com/RoboCup-SSL/ssl-game-controller/blob/master/cmd/ssl-ci-test-client/README.md

        :param gc_command: The gc command to send
        :param team: The team to send the command to
        :param final_ball_placement_point: ball placement point for BallPlacement messages
        :return: The response CiOutput containing 1 or more refree msgs
        """
        ci_input = protos.CiInput(timestamp=int(time.time_ns()))
        api_input = protos.Input()
        change = protos.Change()
        new_command = protos.Change.NewCommand()
        command = protos.Command(type=gc_command, for_team=team)

        new_command.command.CopyFrom(command)
        change.new_command_change.CopyFrom(new_command)
        api_input.change.CopyFrom(change)
        ci_input.api_inputs.append(api_input)

        # Do this only if ball placement pos is specified
        if final_ball_placement_point:
            # Set position
            ball_placement_pos = protos.Change.SetBallPlacementPos()
            ball_placement_pos.pos.CopyFrom(
                protos.Vector2(
                    x=float(final_ball_placement_point.x()),
                    y=float(final_ball_placement_point.y()),
                )
            )
            change = protos.Change()
            api_input = protos.Input()
            change.set_ball_placement_pos_change.CopyFrom(ball_placement_pos)
            api_input.change.CopyFrom(change)
            ci_input.api_inputs.append(api_input)

            # Start Placement
            api_input = protos.Input()
            start_placement = protos.ContinueAction()
            start_placement.type = protos.ContinueAction.Type.BALL_PLACEMENT_START
            start_placement.for_team = team
            api_input.continue_action.CopyFrom(start_placement)
            ci_input.api_inputs.append(api_input)

        ci_output_list, referee_msg = self.__send_ci_input(
            ci_input, wait_for_new_referee_command=True
        )
        if referee_msg is not None:
            self.__wait_for_referee_command(referee_msg)

        return ci_output_list

    def __record_referee_command_counter(self, command_counter: int) -> None:
        """Record the latest observed referee command counter.

        Gamecontroller increments the command counter whenever a new command (or
        a GOAL event) is published. This lets us distinguish the referee message
        for a newly issued command from leftover messages for older commands.

        :param command_counter: The command counter of a received referee message
        """
        with self._referee_ack_condition:
            if command_counter > self._last_referee_command_counter:
                self._last_referee_command_counter = command_counter

    def __get_last_referee_command_counter(self) -> int:
        """Get the latest observed referee command counter.

        :return: The latest observed command counter
        """
        with self._referee_ack_condition:
            return self._last_referee_command_counter

    def __record_ci_outputs(self, ci_output_list: list[protos.CiOutput]) -> None:
        """Record referee command counters from received CI outputs.

        :param ci_output_list: CiOutput messages received from the Gamecontroller
        """
        for ci_output in ci_output_list:
            if ci_output.HasField("referee_msg"):
                self.__record_referee_command_counter(
                    ci_output.referee_msg.command_counter
                )

    def __drain_pending_ci_outputs(self) -> None:
        """Discard any already-received CiOutput messages on the CI socket.

        Gamecontroller sends asynchronous outputs for each input (for example, one
        for the state change and one for the tick triggered by the input timestamp).
        Draining before sending ensures the response we read belongs to the new
        input rather than a leftover message from a previous input.
        """
        ci_socket = getattr(self, "ci_socket", None)
        raw_socket = getattr(ci_socket, "socket", None)
        if not isinstance(raw_socket, socket.socket):
            return

        while True:
            try:
                readable, _, _ = select.select([raw_socket], [], [], 0)
            except (OSError, ValueError):
                return
            if not readable:
                return
            try:
                outputs = ci_socket.receive(protos.CiOutput)
            except SslSocketProtoParseException:
                continue
            except OSError:
                return
            if not outputs:
                return
            self.__record_ci_outputs(outputs)

    def __find_new_referee_command(
        self, ci_output_list: list[protos.CiOutput], previous_command_counter: int
    ) -> protos.Referee | None:
        """Find the referee message for a newly issued command in CI outputs.

        :param ci_output_list: CiOutput messages received from the Gamecontroller
        :param previous_command_counter: Last command counter observed before sending
        :return: The newest referee message with a higher command counter, if any
        """
        new_referee_msgs = [
            ci_output.referee_msg
            for ci_output in ci_output_list
            if ci_output.HasField("referee_msg")
            and ci_output.referee_msg.command_counter > previous_command_counter
        ]
        if not new_referee_msgs:
            return None
        return max(
            new_referee_msgs,
            key=lambda referee: (referee.command_counter, referee.command_timestamp),
        )

    def __receive_ci_outputs(self, timeout_s: float) -> list[protos.CiOutput]:
        """Receive the next batch of CiOutputs with a timeout.

        :param timeout_s: Maximum seconds to wait for the next batch
        :return: A list of received CiOutput messages
        :raises TimeoutError: If no output is received within the timeout
        """
        ci_socket = self.ci_socket
        raw_socket = getattr(ci_socket, "socket", None)
        if isinstance(raw_socket, socket.socket):
            readable, _, _ = select.select([raw_socket], [], [], timeout_s)
            if not readable:
                raise TimeoutError(
                    "Timed out waiting for the gamecontroller to broadcast the "
                    "new referee command"
                )
        while True:
            try:
                return ci_socket.receive(protos.CiOutput)
            except SslSocketProtoParseException as parse_err:
                logging.info(
                    "error receiving CiOutput proto from the gamecontroller: "
                    f"{parse_err.args}"
                )

    def __send_ci_input(
        self,
        ci_input: protos.CiInput,
        wait_for_new_referee_command: bool = False,
    ) -> tuple[list[protos.CiOutput], protos.Referee | None]:
        """Send a CiInput and optionally wait for the new command's referee message.

        :param ci_input: The proto to send to the Gamecontroller
        :param wait_for_new_referee_command: Wait for a referee message with a new
            command counter before returning
        :return: Tuple of all received CiOutputs and the new referee message (if any)
        """
        with self._ci_socket_lock:
            self.__drain_pending_ci_outputs()
            previous_command_counter = self.__get_last_referee_command_counter()

            ci_output_list = list()
            while True:
                try:
                    self.ci_socket.send(ci_input)
                    ci_output_list.extend(self.ci_socket.receive(protos.CiOutput))
                    break
                except SslSocketProtoParseException as parse_err:
                    logging.info(
                        "error receiving CiOutput proto from the gamecontroller: "
                        f"{parse_err.args}"
                    )

            self.__record_ci_outputs(ci_output_list)
            if not wait_for_new_referee_command:
                return ci_output_list, None

            deadline = time.monotonic() + Gamecontroller.CI_RESPONSE_TIMEOUT_S
            new_referee = self.__find_new_referee_command(
                ci_output_list, previous_command_counter
            )
            while new_referee is None:
                remaining_s = deadline - time.monotonic()
                if remaining_s <= 0:
                    raise TimeoutError(
                        "Timed out waiting for the gamecontroller to broadcast the "
                        "new referee command"
                    )
                more_outputs = self.__receive_ci_outputs(remaining_s)
                ci_output_list.extend(more_outputs)
                self.__record_ci_outputs(more_outputs)
                new_referee = self.__find_new_referee_command(
                    ci_output_list, previous_command_counter
                )

            return ci_output_list, new_referee

    def __record_referee_acks(
        self, system_name: str, ack_buffer: ThreadSafeBuffer
    ) -> None:
        """Record referee acknowledgements received from a full system.

        :param system_name: A name identifying the full system
        :param ack_buffer: The buffer receiving referee acknowledgements
        """
        while not self._stop_referee_ack_threads.is_set():
            try:
                ack = ack_buffer.get(block=True, timeout=0.1, return_cached=False)
            except queue.Empty:
                continue
            with self._referee_ack_condition:
                self._received_referee_acks[system_name].add(
                    (ack.command_counter, ack.command_timestamp)
                )
                self._referee_ack_condition.notify_all()

    def __wait_for_referee_command(self, referee: protos.Referee) -> None:
        """Wait until the referee message for the given command has been received by
        all active full systems.

        Does nothing if the referee listener has not been set up yet, if no full
        systems are active, or if called from the referee listener callback itself
        (waiting there would deadlock the listener).

        :param referee: The referee message to wait for
        :raises TimeoutError: If the referee message is not received by the full systems
            within the timeout
        """
        if not self._referee_listener_ready:
            return
        if getattr(self._referee_callback_thread, "active", False):
            return

        system_names = sorted(self._referee_ack_buffers)
        if not system_names:
            return

        target = (referee.command_counter, referee.command_timestamp)
        with self._referee_ack_condition:
            received = self._referee_ack_condition.wait_for(
                lambda: all(
                    target in self._received_referee_acks[system_name]
                    for system_name in system_names
                ),
                timeout=Gamecontroller.REFEREE_COMMAND_TIMEOUT_S,
            )
            if not received:
                missing_systems = [
                    system_name
                    for system_name in system_names
                    if target not in self._received_referee_acks[system_name]
                ]
                raise TimeoutError(
                    "Timed out waiting for referee message with command counter "
                    f"{referee.command_counter} and timestamp "
                    f"{referee.command_timestamp} to be received by full systems: "
                    f"{', '.join(missing_systems)}"
                )

    def send_ci_input(self, ci_input: protos.CiInput) -> list[protos.CiOutput]:
        """Send CiInput proto to the Gamecontroller. Retries if the Gamecontroller output isn't parseable as a CiOutput proto

        :param CiInput proto to send to the Gamecontroller

        :return: a list of CiOutput protos received from the Gamecontroller
        """
        ci_output_list, _ = self.__send_ci_input(ci_input)
        return ci_output_list

    def reset_match(self) -> list[protos.CiOutput]:
        """Sends a message to the Gamecontroller to reset match information to our defaults.

        :return: a list of CiOutput protos from the Gamecontroller
        """
        ci_input = protos.CiInput(timestamp=int(time.time_ns()))

        input_reset_match = protos.Input()
        input_reset_match.reset_match = True

        input_set_match_config = protos.Input()
        input_set_match_config.change.update_config_change.division = (
            protos.Division.DIV_B
        )
        input_set_match_config.change.update_config_change.match_type = (
            protos.MatchType.FRIENDLY
        )

        ci_input.api_inputs.append(input_reset_match)
        ci_input.api_inputs.append(input_set_match_config)

        return self.send_ci_input(ci_input)

    def update_game_engine_config(self, config: protos.Config) -> list[protos.CiOutput]:
        """Sends a game engine config update.

        :param config: the new SSL game engine config

        :return: a list of CiOutput protos from the Gamecontroller
        """
        ci_input = protos.CiInput(timestamp=int(time.time_ns()))

        game_config_input = protos.Input()
        game_config_input.config_delta.CopyFrom(config)

        ci_input.api_inputs.append(game_config_input)

        return self.send_ci_input(ci_input)

    def __handle_referee(self, referee: protos.Referee) -> None:
        """Updates the world state based on the referee message
        :param referee: the referee protobuf message
        """
        # Check that we are running with the simulator and have access to its
        # proto unix io
        if self.simulator_proto_unix_io is None:
            return

        # Convert the latest blue world into a WorldState we can send to the simulator and update the robots
        self.latest_world = self.blue_team_world_buffer.get(
            block=False, return_cached=True
        )

        if self.automate_referee:
            self.__automate_referee(referee)

        # TODO: uhh fix later, maybe don't want this running during sim tests
        # if (
        #     len(self.latest_world.friendly_team.team_robots)
        #     != referee.blue.max_allowed_bots
        #     or len(self.latest_world.enemy_team.team_robots)
        #     != referee.yellow.max_allowed_bots
        # ):
        #     self.__update_max_allowed_robots(referee)

    def __automate_referee(self, referee: protos.Referee) -> None:
        """Automate referee events by handling possible goals, ball placement failures,
        game stage changes, starting new game, and resetting when there is no game progress.

        :param referee: the referee protobuf message
        """
        self.__handle_game_no_progress(referee)

        if referee.stage_time_left < 0:
            self.__handle_game_stage_change(referee.stage)

        possible_goal_events = self.__find_unprocessed_events(
            referee, protos.GameEvent.Type.POSSIBLE_GOAL
        )
        placement_failed_events = self.__find_unprocessed_events(
            referee, protos.GameEvent.Type.PLACEMENT_FAILED
        )

        if len(possible_goal_events) >= 1:
            self.__handle_possible_goal(possible_goal_events[0].possible_goal.by_team)
            self.processed_event_ids.add(possible_goal_events[0].id)

        if len(placement_failed_events) >= 2:
            self.__handle_placement_failed()
            self.processed_event_ids.add(placement_failed_events[0].id)
            self.processed_event_ids.add(placement_failed_events[1].id)

    def __handle_game_no_progress(self, referee: protos.Referee) -> None:
        """Handle game stalling by ending early if there is no progress in game stage time for too long.

        :param referee: the referee protobuf message
        """
        is_game_progressing = referee.stage_time_left != self.last_stage_time_left
        self.last_stage_time_left = referee.stage_time_left

        if is_game_progressing:
            self.pause_start_timestamp = None
            return

        # First referee message after being paused
        if self.pause_start_timestamp is None:
            self.pause_start_timestamp = time_provider_instance.elapsed_time_ns()

        pause_duration_s = (
            time_provider_instance.elapsed_time_ns() - self.pause_start_timestamp
        ) * SECONDS_PER_NANOSECOND

        if pause_duration_s >= self.NO_GAME_PROGRESS_DURATION_S:
            logging.warning(
                f"Gamecontroller: Ending game early due unknown issue halting "
                f"game progress for {self.NO_GAME_PROGRESS_DURATION_S} seconds"
            )
            self.__handle_game_stage_change(protos.Referee.Stage.NORMAL_SECOND_HALF)
            self.pause_start_timestamp = None

    def __handle_game_stage_change(self, game_stage: protos.Referee.Stage) -> None:
        """Handle game stage change by advancing to the next half once first half is over
        and starting a new game once the second half is over.

        :param game_stage: The current game stage from the referee message
        """
        if game_stage == protos.Referee.Stage.NORMAL_FIRST_HALF:
            # skip to pre second half
            self.__set_game_stage(protos.Referee.Stage.NORMAL_SECOND_HALF_PRE)
        else:
            # end game
            self.__set_game_stage(protos.Referee.Stage.POST_GAME)

            # Race condition where events don't get resolved before setting new match settings
            time.sleep(self.RESET_MATCH_DELAY_S)

            # start new game
            self.reset_match()

        self.__reset_world_state()

    def __set_game_stage(self, new_stage: protos.Referee.Stage) -> None:
        ci_input = protos.CiInput(timestamp=int(time.time_ns()))
        api_input = protos.Input()
        change = protos.Change()
        change.change_stage_change.new_stage = new_stage
        api_input.change.CopyFrom(change)
        ci_input.api_inputs.append(api_input)
        self.send_ci_input(ci_input)

    def __find_unprocessed_events(
        self, referee: protos.Referee, event_type: protos.GameEvent.Type
    ) -> list[protos.GameEvent]:
        """Find unprocessed game events of the specified type.

        :param referee: the referee protobuf message
        :param event_type: the type of game event to search for
        :return: list of unprocessed events of the given type
        """
        return [
            event
            for event in referee.game_events
            if event.type == event_type and event.id not in self.processed_event_ids
        ]

    def __handle_possible_goal(self, scoring_team: SslTeam) -> None:
        """Handle a possible goal event by approving the goal and resetting world state.

        :param scoring_team: the team that scored the goal
        """
        ci_input = protos.CiInput(timestamp=int(time.time_ns()))
        api_input = protos.Input()
        change = protos.Change()

        # Send goal game event to resolve the possible goal
        game_event = protos.GameEvent(
            type=protos.GameEvent.Type.GOAL,
            origin=[
                "Majority"
            ],  # Required or else ssl-gamecontroller will convert game event to proposal
            goal=protos.GameEvent.Goal(by_team=scoring_team),
        )

        change.add_game_event_change.game_event.CopyFrom(game_event)
        api_input.change.CopyFrom(change)
        ci_input.api_inputs.append(api_input)
        self.send_ci_input(ci_input)

        self.__reset_world_state()

    def __handle_placement_failed(self) -> None:
        """Handle a placement failed event by moving the ball to the placement point."""
        world_state = protos.WorldState()
        world_state.ball_state.global_position.CopyFrom(
            self.latest_world.game_state.ball_placement_point
        )
        self.simulator_proto_unix_io.send_proto(protos.WorldState, world_state)

    def __reset_world_state(self) -> None:
        """Resets the robot and ball positions"""
        self.simulator_proto_unix_io.send_proto(
            protos.WorldState, create_default_world_state(num_robots=DIV_B_NUM_ROBOTS)
        )
        self.send_gc_command(gc_command=protos.Command.Type.STOP, team=SslTeam.UNKNOWN)

    def __update_max_allowed_robots(self, referee: protos.Referee) -> None:
        """Update the world state by adding or removing robots for each team to match
        their maximum allowed number of robots.

        :param referee: the referee protobuf message
        """
        world_state = protos.WorldState()
        field_edge_y_meters: Final[int] = (
            self.latest_world.field.field_y_length
            - self.latest_world.field.boundary_buffer_size
        )

        self.__update_robot_count(
            world_state.blue_robots.robot_states,
            self.latest_world.friendly_team,
            referee.blue.max_allowed_bots,
            self.blue_removed_robot_ids,
            field_edge_y_meters,
        )
        self.__update_robot_count(
            world_state.yellow_robots.robot_states,
            self.latest_world.enemy_team,
            referee.yellow.max_allowed_bots,
            self.yellow_removed_robot_ids,
            -field_edge_y_meters,
        )

        # Check if we need to invert the world state
        if referee.blue_team_on_positive_half:
            for robot in itertools.chain(
                world_state.blue_robots.robot_states,
                world_state.yellow_robots.robot_states,
            ):
                state = robot.current_state

                x, y, angle = rotate_pose_180(
                    state.global_position.x_meters,
                    state.global_position.y_meters,
                    state.global_orientation.radians,
                )

                state.global_position.x_meters = x
                state.global_position.y_meters = y
                state.global_orientation.radians = angle

        # Send out updated world state
        self.simulator_proto_unix_io.send_proto(protos.WorldState, world_state)

    @staticmethod
    def __update_robot_count(
        robot_states,
        team: protos.Team,
        max_robots: int,
        removed_robot_ids: queue.Queue[int],
        field_edge_y_meters: float,
    ) -> None:
        """Static method for updating the number of robots in the world state (i.e. robot_states) for a given Team.
        This method is team & side agnostic.

        :param robot_states: WorldState <Robot ID, RobotState> map protobuf to be updated.
        :param team: the Team of robots currently in play
        :param max_robots: The number of robots we should have on the field. Must be >= 0
        :param removed_robot_ids: The robots (IDs) which have been removed already and can safely be re-added
        :param field_edge_y_meters: Places new robots at this y position along the centerline
        :return:
        """
        # build the robot state for placing robots at the edge of field
        place_state = protos.RobotState(
            global_position=protos.Point(x_meters=0, y_meters=field_edge_y_meters)
        )
        # Remove robots, as we have too many. Set robot velocities to zero to avoid any drift
        for count, robot in enumerate(team.team_robots, start=1):
            if count <= max_robots:
                robot_states[robot.id].CopyFrom(robot.current_state)
                velocity = robot_states[robot.id].global_velocity
                velocity.x_component_meters = 0
                velocity.y_component_meters = 0
            else:
                removed_robot_ids.put(robot.id)
        # Add robots, since we are missing some
        robots_diff: int = max_robots - len(team.team_robots)
        if robots_diff <= 0:
            return
        for _ in range(robots_diff):
            try:
                robot_states[removed_robot_ids.get_nowait()].CopyFrom(place_state)
            except queue.Empty:
                return

    @staticmethod
    def __get_referee_multicast_interface() -> str:
        """Determine the network interface to join the referee multicast group on.

        :return: the name of the interface to receive referee multicast on
        """
        if not is_current_platform_macos():
            return "lo"

        default = netifaces.gateways().get("default", {}).get(netifaces.AF_INET)
        if default:
            gateway_ip, interface_name = default
            return interface_name

        raise RuntimeError("Could not determine the default network interface on macOS")

    def __get_gamecontroller_path(self) -> str:
        """Locate the SSL Gamecontroller binary in the Bazel runfiles.

        :return: path to the SSL Gamecontroller binary
        """
        runfiles_instance = runfiles.Create()
        return runfiles_instance.Rlocation(self.GAMECONTROLLER_RUNFILES_PATH)
