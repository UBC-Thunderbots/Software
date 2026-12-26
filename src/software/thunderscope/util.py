import logging
import platform
from typing import TYPE_CHECKING, Callable, NoReturn

if TYPE_CHECKING:
    from software.thunderscope.thunderscope import Thunderscope

import queue
import time

import proto.import_all_protos as protos
from extlibs.er_force_sim.src.protobuf.world_pb2 import SimulatorState
import software.python_bindings as tbots_cpp
from proto.message_translation import tbots_protobuf
from pyqtgraph.Qt import QtGui
from software.py_constants import (
    NANOSECONDS_PER_MILLISECOND,
    SECONDS_PER_MILLISECOND,
)
from software.thunderscope.constants import ProtoUnixIOTypes
from software.thunderscope.proto_unix_io import ProtoUnixIO
from software.thunderscope.thread_safe_buffer import ThreadSafeBuffer
from software.thunderscope.time_provider import time_provider_instance


def exit_poller(
    exit_duration_s: float,
    on_exit: Callable[[], None],
    poll_duration_s: float = 0.5,
) -> NoReturn:
    """Calls the on_exit callback once the elapsed exit_duration has passed from the start of this function call,
    polling every poll_duration using system time

    :param exit_duration_s: how long to poll from the start of this program before exiting
    :param on_exit:         callback once the exit_duration time has elapsed
    :param poll_duration_s: interval between polling the time_provider for the current timestamp
    """
    start_time_s = time.time()
    while time.time() <= start_time_s + exit_duration_s:
        time.sleep(poll_duration_s)

    on_exit()


def async_sim_ticker(
    tick_rate_ms: int,
    blue_proto_unix_io: ProtoUnixIO,
    yellow_proto_unix_io: ProtoUnixIO,
    sim_proto_unix_io: ProtoUnixIO,
    tscope: "Thunderscope",
    buffer_timeout_s: int = 1,
) -> None:
    """Tick simulation as fast as possible, waiting for the Blue and Yellow AIs to process the vision packet before ticking next.

    :param tick_rate_ms:            the interval between consequent ticks (ms)
    :param blue_proto_unix_io:      ProtoUnixIO for the Blue Fullsystem
    :param yellow_proto_unix_io:    ProtoUnixIO for the Yellow Fullsystem
    :param sim_proto_unix_io:       ProtoUnixIO for the Simulation
    :param tscope:                  Thunderscope instance that is tied to the simulation ticking
    :param buffer_timeout_s:        How long to wait for a response from the AI before assuming that the AI missed the
                                    SSL Vision packet
    """
    blue_primitive_set_buffer = ThreadSafeBuffer(
        buffer_size=1, protobuf_type=protos.PrimitiveSet
    )
    yellow_primitive_set_buffer = ThreadSafeBuffer(
        buffer_size=1, protobuf_type=protos.PrimitiveSet
    )

    blue_proto_unix_io.register_observer(protos.PrimitiveSet, blue_primitive_set_buffer)
    yellow_proto_unix_io.register_observer(
        protos.PrimitiveSet, yellow_primitive_set_buffer
    )

    while tscope.is_open():
        # flush primitive set buffers before sending the next tick
        while (
            blue_primitive_set_buffer.get(block=False, return_cached=False) is not None
            or yellow_primitive_set_buffer.get(block=False, return_cached=False)
            is not None
        ):
            pass

        # Tick simulation
        tick = protos.SimulatorTick(milliseconds=tick_rate_ms)
        sim_proto_unix_io.send_proto(protos.SimulatorTick, tick)
        time_provider_instance.tick_ns(tick_rate_ms * NANOSECONDS_PER_MILLISECOND)

        while True:
            try:
                blue_primitive_set_buffer.get(block=True, timeout=buffer_timeout_s)
                break
            except queue.Empty:
                sim_proto_unix_io.send_proto(protos.SimulatorTick, tick)
                time_provider_instance.tick_ns(
                    tick_rate_ms * NANOSECONDS_PER_MILLISECOND
                )

        while True:
            try:
                yellow_primitive_set_buffer.get(block=True, timeout=buffer_timeout_s)
                break
            except queue.Empty:
                sim_proto_unix_io.send_proto(protos.SimulatorTick, tick)
                time_provider_instance.tick_ns(
                    tick_rate_ms * NANOSECONDS_PER_MILLISECOND
                )


def realtime_sim_ticker(
    tick_rate_ms: int, sim_proto_unix_io: ProtoUnixIO, tscope: "Thunderscope"
) -> None:
    """Tick simulation in real-time. Requires Thunderscope to be open.

    :param tick_rate_ms:        the interval between consequent ticks (ms) and delay between sending Vision messages
    :param sim_proto_unix_io:   ProtoUnixIO for the Simulation
    :param tscope:              Thunderscope instance that is tied to the simulation ticking
    """
    simulation_state_buffer = ThreadSafeBuffer(5, protos.SimulationState)
    sim_proto_unix_io.register_observer(protos.SimulationState, simulation_state_buffer)

    simulator_state_buffer = ThreadSafeBuffer(1, SimulatorState)
    sim_proto_unix_io.register_observer(SimulatorState, simulator_state_buffer)

    # Tick simulation if Thunderscope is open
    while tscope.is_open():
        start = time.monotonic()

        simulation_state = simulation_state_buffer.get()

        if simulation_state.is_playing:
            tick_duration_ms = tick_rate_ms * simulation_state.simulation_speed
            sim_proto_unix_io.send_proto(
                protos.SimulatorTick,
                protos.SimulatorTick(milliseconds=tick_duration_ms),
            )
            time_provider_instance.tick_ns(
                tick_duration_ms * NANOSECONDS_PER_MILLISECOND
            )
            simulator_state_buffer.get(block=True, return_cached=False)

        elapsed = time.monotonic() - start

        if elapsed < tick_rate_ms * SECONDS_PER_MILLISECOND:
            time.sleep(tick_rate_ms * SECONDS_PER_MILLISECOND - elapsed)
        else:
            logging.warning("Simulation running slower than real-time")


def sync_simulation(
    tscope: "Thunderscope", num_robots: int, timeout_s: float = 0.1
) -> None:
    """Ensure that simulator has synchronized with the default world state.

    :param tscope:              Thunderscope instance that is tied to this instance of the simulation
    :param num_robots:          Number of robots to initialize the simulator with
    :param timeout_s:           How long to wait before we retry our attempt to synchronize with the simulator
    """
    sim_proto_unix_io = tscope.proto_unix_io_map[ProtoUnixIOTypes.SIM]
    world_state_received_buffer = ThreadSafeBuffer(1, protos.WorldStateReceivedTrigger)
    sim_proto_unix_io.register_observer(
        protos.WorldStateReceivedTrigger, world_state_received_buffer
    )
    world_state = tbots_protobuf.create_default_world_state(num_robots)

    sim_proto_unix_io.send_proto(protos.WorldState, world_state)
    world_state_received_buffer.get(block=True, return_cached=False)

    # Wait for Thunderscope to launch
    while not tscope.is_open():
        time.sleep(timeout_s)


def color_from_gradient(
    x: float,
    t_range: list[float],
    r_range: list[int],
    g_range: list[int],
    b_range: list[int],
    a_range: list[int],
):
    """Returns a color interpolated from a gradient defined by the point along a sigmoid curve.
    :param x: value to interpolate
    :param t_range: the thresholds for each section in the gradient
    :param r_range: the r values at each threshold
    :param g_range: the g values at each threshold
    :param b_range: the b values at each threshold
    :param a_range: the a values at each threshold
    :return: a color according to the gradient
    """
    if not (
        len(t_range) == len(r_range) == len(g_range) == len(b_range) == len(a_range)
    ):
        return QtGui.QColor(255, 255, 255, 255)
    else:
        if x < t_range[0]:
            return QtGui.QColor(r_range[0], g_range[0], b_range[0], a_range[0])
        elif x > t_range[-1]:
            return QtGui.QColor(r_range[-1], g_range[-1], b_range[-1], a_range[-1])
        else:
            for i in range(len(t_range) - 1):
                if t_range[i] <= x < t_range[i + 1]:
                    sig_val = tbots_cpp.sigmoid(
                        x,
                        (t_range[i] + t_range[i + 1]) / 2,
                        t_range[i + 1] - t_range[i],
                    )
                    return QtGui.QColor(
                        int(r_range[i] + (r_range[i + 1] - r_range[i]) * sig_val),
                        int(g_range[i] + (g_range[i + 1] - g_range[i]) * sig_val),
                        int(b_range[i] + (b_range[i + 1] - b_range[i]) * sig_val),
                        int(a_range[i] + (a_range[i + 1] - a_range[i]) * sig_val),
                    )


def is_current_platform_macos() -> bool:
    """Return True if the current process is running on macOS.
    Uses platform.system(), which should reliably return 'Darwin' on macOS.
    """
    return platform.system().lower() == "darwin"
