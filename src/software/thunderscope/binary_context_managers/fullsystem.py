from __future__ import annotations

import logging
import os
import re
import subprocess
import threading
import time
from subprocess import Popen, TimeoutExpired
from types import TracebackType

import proto.import_all_protos as protos
from extlibs.er_force_sim.src.protobuf.world_pb2 import SimulatorState
from software.py_constants import (
    DYNAMIC_PARAMETER_UPDATE_REQUEST_PATH,
    MAX_TIME_TO_EXIT_FULLSYSTEM_SEC,
    PLAY_OVERRIDE_PATH,
    PRIMITIVE_PATH,
    REPLAY_BOOKMARK_PATH,
    ROBOT_CRASH_PATH,
    ROBOT_LOG_PATH,
    ROBOT_STATUS_PATH,
    SENSOR_PROTO_PATH,
    SIMULATOR_STATE_PATH,
    SSL_REFEREE_PATH,
    SSL_WRAPPER_PATH,
    TACTIC_OVERRIDE_PATH,
    VALIDATION_PROTO_SET_PATH,
    VIRTUAL_OBSTACLES_UNIX_PATH,
    WORLD_PATH,
)
from software.thunderscope.binary_context_managers.util import (
    clear_ready_marker,
    is_cmd_running,
    kill_cmd_if_running,
    wait_for_ready,
)
from software.thunderscope.constants import LogLevels
from software.thunderscope.proto_unix_io import ProtoUnixIO


class Fullsystem:
    """Fullsystem Binary Context Manager"""

    def __init__(
        self,
        path_to_binary: str,
        fullsystem_runtime_dir: os.PathLike | None = None,
        debug_fullsystem: bool = False,
        friendly_colour_yellow: bool = False,
        should_restart_on_crash: bool = True,
        run_sudo: bool = False,
        running_in_realtime: bool = True,
        log_level: LogLevels = LogLevels.DEBUG,
    ) -> None:
        """Run Fullsystem

        :param path_to_binary: The path of the binary used for this unix Fullsystem
        :param fullsystem_runtime_dir: The directory to run the blue Fullsystem in
        :param debug_fullsystem: Whether to run the Fullsystem in debug mode
        :param friendly_color_yellow: a argument passed into the fullsystem_main binary (--friendly_colour_yellow)
        :param should_restart_on_crash: whether or not to restart the program after it has been crashed
        :param run_sudo: true if we should run Fullsystem under sudo
        :param running_in_realtime: True if we are running Fullsystem in realtime, else False
        :param log_level: Minimum g3log level that will be printed (DEBUG|INFO|WARNING|FATAL)
        """
        self.path_to_binary = path_to_binary
        self.fullsystem_runtime_dir = fullsystem_runtime_dir
        self.generic_command = [
            # We keep the path relative to match processes that might have been
            # started in different working directories, but keep the runtime dir
            # the same as this one so we don't kill other Fullsystems
            self.path_to_binary,
            "--runtime_dir={}".format(self.fullsystem_runtime_dir),
        ]
        self.debug_fullsystem = debug_fullsystem
        self.friendly_colour_yellow = friendly_colour_yellow
        self.fullsystem_proc = None
        self.should_restart_on_crash = should_restart_on_crash
        self.should_run_under_sudo = run_sudo
        self.running_in_realtime = running_in_realtime
        self.log_level = log_level
        self.thread = threading.Thread(target=self._restart_on_crash_loop, daemon=True)

    def discover_supported_flags(self, path_to_binary: str) -> set[str]:
        """Discover what binary flags are supported by provided binary

        :param path_to_binary path to specific binary
        :return a set of supported flags
        """
        try:
            result = subprocess.run(
                [path_to_binary, "--help"], capture_output=True, text=True, timeout=3
            )
            flags = re.findall(r"--(\w+)", result.stdout)
            return set(flags)
        except (subprocess.TimeoutExpired, FileNotFoundError, PermissionError):
            return set()

    def __enter__(self) -> Fullsystem:
        """Enter the Fullsystem context manager.

        If the debug mode is enabled then the binary is _not_ run and the
        command to debug under gdb is printed. The  context manager will then
        wait for the binary to be launched before continuing.

        :return: Fullsystem context managed instance

        """
        # Setup unix socket directory
        try:
            os.makedirs(self.fullsystem_runtime_dir)
        except OSError:
            pass
        clear_ready_marker(self.fullsystem_runtime_dir)

        supported_flags = self.discover_supported_flags(self.path_to_binary)

        self.fullsystem_cmd = self.generic_command

        # Optional flags - only add if supported
        if self.friendly_colour_yellow and "friendly_colour_yellow" in supported_flags:
            self.fullsystem_cmd.append("--friendly_colour_yellow")
        if not self.running_in_realtime and "ci" in supported_flags:
            self.fullsystem_cmd.append("--ci")
        if "log_level" in supported_flags:
            self.fullsystem_cmd.append("--log_level={}".format(self.log_level.value))

        # Log supported flags info based on importance level
        if supported_flags:
            logging.debug("Binary support flags: {}".format(supported_flags))
        else:
            logging.warning(
                "Could not discover flags for path: '{}'. Continuing...".format(
                    self.path_to_binary
                )
            )

        if self.should_run_under_sudo:
            if not is_cmd_running(self.generic_command):
                logging.info(
                    (
                        f"""
Run Fullsystem under sudo ==============
1. Build Fullsystem:

./tbots.py build fullsystem_main

2. Run the following binaries from src to run under sudo:

sudo bazel-bin/{" ".join(self.fullsystem_cmd)}

3. Rerun this binary once the Fullsystem is running
"""
                    )
                )
            else:
                # Wait for the user to exit and restart the binary
                while True:
                    time.sleep(1)

        elif self.debug_fullsystem:
            # We don't want to check the exact command because this binary could
            # be debugged from clion or somewhere other than gdb
            if not is_cmd_running(self.generic_command):
                logging.info(
                    (
                        f"""

Debugging Fullsystem ==============
1. Build Fullsystem in debug mode:

./tbots.py -d build fullsystem_main

2. Run the following binaries from src to debug Fullsystem:

gdb --args bazel-bin/{" ".join(self.fullsystem_cmd)}

3. Rerun this binary once the gdb instance is setup
"""
                    )
                )

                # Wait for the user to exit and restart the binary
                while True:
                    time.sleep(1)

        else:
            kill_cmd_if_running(self.generic_command)
            self.fullsystem_proc = Popen(self.fullsystem_cmd)
            if self.should_restart_on_crash:
                self.thread.start()

        return self

    def restart(self) -> None:
        """Kill and relaunch the fullsystem process at the same runtime dir."""
        kill_cmd_if_running(self.generic_command)
        clear_ready_marker(self.fullsystem_runtime_dir)
        self.fullsystem_proc = Popen(self.fullsystem_cmd)

    def _restart_on_crash_loop(self) -> None:
        """Background loop that relaunches fullsystem if it crashes."""
        while self.should_restart_on_crash:
            if not is_cmd_running(self.generic_command):
                self.fullsystem_proc = Popen(self.fullsystem_cmd)
                logging.info("Fullsystem has restarted.")

            time.sleep(1)

    def __exit__(
        self,
        type: type[BaseException] | None,
        value: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        """Exit the Fullsystem context manager.

        :param type: The type of exception that was raised
        :param value: The exception that was raised
        :param traceback: The traceback of the exception
        """
        self.should_restart_on_crash = False

        if self.fullsystem_proc:
            # It's important to terminate Fullsystem instead of killing
            # it to allow it to clean up its resources.
            self.fullsystem_proc.terminate()

            # Kill the process if it doesn't exit in the given time plus some buffer.
            try:
                self.fullsystem_proc.wait(timeout=MAX_TIME_TO_EXIT_FULLSYSTEM_SEC + 0.1)
            except TimeoutExpired:
                self.fullsystem_proc.kill()

    def wait_until_ready(self, cancel_event: threading.Event | None = None) -> bool:
        """Wait until full system has bound all sockets and wired up its observers

        :param cancel_event: Optional event that stops waiting early when set
        :return: True if the fullsystem became ready, False if cancelled
        """
        return wait_for_ready(self.fullsystem_runtime_dir, cancel_event=cancel_event)

    def setup_proto_unix_io(self, proto_unix_io: ProtoUnixIO) -> None:
        """Helper to run Fullsystem and attach the appropriate unix senders/listeners

        :param proto_unix_io: The unix io to setup for this Fullsystem instance
        """
        # Setup LOG(VISUALIZE) handling from Fullsystem. We set from_log_visualize
        # to true to decode from base64.
        for proto_class in [
            protos.PathVisualization,
            protos.PassVisualization,
            protos.AttackerVisualization,
            protos.CostVisualization,
            protos.NamedValue,
            protos.PlayInfo,
            protos.ObstacleList,
            protos.DebugShapes,
            protos.BallPlacementVisualization,
        ]:
            proto_unix_io.attach_unix_receiver(
                runtime_dir=self.fullsystem_runtime_dir,
                proto_class=proto_class,
                from_log_visualize=True,
            )

        proto_unix_io.attach_unix_receiver(
            self.fullsystem_runtime_dir, "/log", protos.RobotLog
        )

        # Outputs from Fullsystem
        proto_unix_io.attach_unix_receiver(
            self.fullsystem_runtime_dir, WORLD_PATH, protos.World
        )
        proto_unix_io.attach_unix_receiver(
            self.fullsystem_runtime_dir, PRIMITIVE_PATH, protos.PrimitiveSet
        )

        # Inputs to Fullsystem
        for arg in [
            (ROBOT_STATUS_PATH, protos.RobotStatus),
            (SSL_WRAPPER_PATH, protos.SSL_WrapperPacket),
            (SSL_REFEREE_PATH, protos.Referee),
            (SENSOR_PROTO_PATH, protos.SensorProto),
            (TACTIC_OVERRIDE_PATH, protos.AssignedTacticPlayControlParams),
            (PLAY_OVERRIDE_PATH, protos.Play),
            (DYNAMIC_PARAMETER_UPDATE_REQUEST_PATH, protos.ThunderbotsConfig),
            (VALIDATION_PROTO_SET_PATH, protos.ValidationProtoSet),
            (ROBOT_LOG_PATH, protos.RobotLog),
            (ROBOT_CRASH_PATH, protos.RobotCrash),
            (VIRTUAL_OBSTACLES_UNIX_PATH, protos.VirtualObstacles),
            (REPLAY_BOOKMARK_PATH, protos.ReplayBookmark),
            (SIMULATOR_STATE_PATH, SimulatorState),
        ]:
            proto_unix_io.attach_unix_sender(self.fullsystem_runtime_dir, *arg)
