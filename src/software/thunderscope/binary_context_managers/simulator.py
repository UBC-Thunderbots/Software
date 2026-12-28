from __future__ import annotations

import logging
import os
import time
from subprocess import Popen
from threading import Event, Thread
from types import TracebackType

import proto.import_all_protos as protos
from extlibs.er_force_sim.src.protobuf.world_pb2 import SimulatorState
from software.py_constants import (
    BLUE_PRIMITIVE_SET,
    BLUE_ROBOT_STATUS_PATH,
    BLUE_SENSOR_PROTO_PATH,
    BLUE_WORLD_PATH,
    SIMULATION_TICK_PATH,
    SIMULATOR_STATE_PATH,
    SSL_WRAPPER_PATH,
    WORLD_STATE_PATH,
    WORLD_STATE_RECEIVED_TRIGGER_PATH,
    YELLOW_PRIMITIVE_SET,
    YELLOW_ROBOT_STATUS_PATH,
    YELLOW_SENSOR_PROTO_PATH,
    YELLOW_WORLD_PATH,
)
from software.thunderscope.binary_context_managers.util import (
    clear_ready_marker,
    is_cmd_running,
    kill_cmd_if_running,
    wait_for_ready,
)
from software.thunderscope.proto_unix_io import ProtoUnixIO
from software.thunderscope.thread_safe_buffer import ThreadSafeBuffer


class Simulator:
    """Simulator Context Manager"""

    SIMULATOR_STATE_FORWARD_BUFFER_SIZE = 5

    def __init__(
        self,
        simulator_runtime_dir: os.PathLike = None,
        debug_simulator: bool = False,
        enable_realism: bool = False,
    ) -> None:
        """Run Simulator

        NOTE: If any of the runtime directories are None, the corresponding binary
              will not be launched.

        :param simulator_runtime_dir: The directory to run the simulator in
        :param debug_simulator: Whether to run the simulator in debug mode
        :param enable_realism: a argument (--enable_realism) that is going to be passed to er_force_simulator_main binary
        """
        self.simulator_runtime_dir = simulator_runtime_dir
        self.generic_command = [
            # We keep the path relative to match processes that might have been
            # started in different working directories, but keep the runtime dir
            # the same as this one so we don't kill other force simulators
            "er_force_simulator_main",
            "--runtime_dir={}".format(self.simulator_runtime_dir),
        ]
        self.debug_simulator = debug_simulator
        self.er_force_simulator_proc = None
        self.enable_realism = enable_realism

    def __enter__(self) -> Simulator:
        """Enter the simulator context manager.

        If the debug mode is enabled then the binary is _not_ run and the
        command to debug under gdb is printed.

        :return: simulator context managed instance
        """
        # Setup unix socket directory
        try:
            os.makedirs(self.simulator_runtime_dir)
        except OSError:
            pass
        clear_ready_marker(self.simulator_runtime_dir)

        simulator_command = "software/er_force_simulator_main --runtime_dir={}".format(
            self.simulator_runtime_dir
        )

        if self.enable_realism:
            simulator_command += " --enable_realism"

        # Stored so the process can be relaunched via restart()
        self.simulator_command = simulator_command

        if self.debug_simulator:
            # We don't want to check the exact command because this binary could
            # be debugged from clion or somewhere other than gdb
            if not is_cmd_running(
                self.generic_command
            ):  # used generic_command instead of hardcoding the array here
                logging.info(
                    (
                        f"""
Debugging Simulator ==============
1. Build the simulator in debug mode:

./tbots.py -d build er_force_simulator_main

2. Run the following binary from src to debug the simulator:

gdb --args bazel-bin/{simulator_command}

3. Rerun this binary once the gdb instance is setup
"""
                    )
                )

                # Wait for the user to exit and restart the binary
                while True:
                    time.sleep(1)
        else:
            kill_cmd_if_running(self.generic_command)
            self.er_force_simulator_proc = Popen(simulator_command.split(" "))

        return self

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
        if self.er_force_simulator_proc:
            self.er_force_simulator_proc.kill()
            self.er_force_simulator_proc.wait()

    def restart(self) -> None:
        """Kill and relaunch the simulator process at the same runtime dir."""
        kill_cmd_if_running(self.generic_command)
        clear_ready_marker(self.simulator_runtime_dir)
        self.er_force_simulator_proc = Popen(self.simulator_command.split(" "))

    def wait_until_ready(self, cancel_event: Event | None = None) -> bool:
        """Wait until simulator has bound all sockets and wired up its observers

        :param cancel_event: Optional event that stops waiting early when set
        :return: True if the simulator became ready, False if cancelled
        """
        return wait_for_ready(self.simulator_runtime_dir, cancel_event=cancel_event)

    def setup_proto_unix_io(
        self,
        simulator_proto_unix_io: ProtoUnixIO,
        blue_fullsystem_proto_unix_io: ProtoUnixIO,
        yellow_fullsystem_proto_unix_io: ProtoUnixIO,
        autoref_proto_unix_io: ProtoUnixIO = None,
    ) -> None:
        """Setup the proto unix io for the simulator

        :param simulator_proto_unix_io: The proto unix io of the simulator.
        :param blue_fullsystem_proto_unix_io: The proto unix io of the blue Fullsystem.
        :param yellow_fullsystem_proto_unix_io: The proto unix io of the yellow Fullsystem.
        :param autoref_proto_unix_io: the proto unix io for the autoref
        """
        # inputs to er_force_simulator_main
        for arg in [
            (SIMULATION_TICK_PATH, protos.SimulatorTick),
            (WORLD_STATE_PATH, protos.WorldState),
        ]:
            simulator_proto_unix_io.attach_unix_sender(self.simulator_runtime_dir, *arg)

        simulator_proto_unix_io.attach_unix_receiver(
            self.simulator_runtime_dir,
            WORLD_STATE_RECEIVED_TRIGGER_PATH,
            protos.WorldStateReceivedTrigger,
        )

        # setup blue Fullsystem unix io
        for arg in [
            (BLUE_WORLD_PATH, protos.World),
            (BLUE_PRIMITIVE_SET, protos.PrimitiveSet),
        ]:
            blue_fullsystem_proto_unix_io.attach_unix_sender(
                self.simulator_runtime_dir, *arg
            )

        for arg in [
            (BLUE_SENSOR_PROTO_PATH, protos.SensorProto),
            (BLUE_ROBOT_STATUS_PATH, protos.RobotStatus),
        ]:
            blue_fullsystem_proto_unix_io.attach_unix_receiver(
                self.simulator_runtime_dir, *arg
            )

        # setup yellow Fullsystem unix io
        for arg in [
            (YELLOW_WORLD_PATH, protos.World),
            (YELLOW_PRIMITIVE_SET, protos.PrimitiveSet),
        ]:
            yellow_fullsystem_proto_unix_io.attach_unix_sender(
                self.simulator_runtime_dir, *arg
            )

        for arg in [
            (YELLOW_SENSOR_PROTO_PATH, protos.SensorProto),
            (YELLOW_ROBOT_STATUS_PATH, protos.RobotStatus),
        ]:
            yellow_fullsystem_proto_unix_io.attach_unix_receiver(
                self.simulator_runtime_dir, *arg
            )

        simulator_proto_unix_io.attach_unix_receiver(
            self.simulator_runtime_dir, SIMULATOR_STATE_PATH, SimulatorState
        )

        forward_buffer = ThreadSafeBuffer(
            self.SIMULATOR_STATE_FORWARD_BUFFER_SIZE, SimulatorState
        )
        simulator_proto_unix_io.register_observer(SimulatorState, forward_buffer)

        # TODO(#4053): Drop this thread once Simulator has the Fullsystem runtime dirs.
        def forward_simulator_state() -> None:
            while True:
                msg = forward_buffer.get(block=True, return_cached=False)
                blue_fullsystem_proto_unix_io.send_proto(SimulatorState, msg)
                yellow_fullsystem_proto_unix_io.send_proto(SimulatorState, msg)

        Thread(target=forward_simulator_state, daemon=True).start()

        autoref_proto_unix_io.attach_unix_receiver(
            self.simulator_runtime_dir, SSL_WRAPPER_PATH, protos.SSL_WrapperPacket
        )
