"""Shared startup for live Thunderscope sessions."""

from contextlib import nullcontext

from google.protobuf.internal import api_implementation
from software.py_constants import SSL_REFEREE_PORT, getRobotMulticastChannel
from software.thunderscope.binary_context_managers.full_system import FullSystem
from software.thunderscope.binary_context_managers.game_controller import Gamecontroller
from software.thunderscope.binary_context_managers.runtime_manager import (
    runtime_manager_instance,
)
from software.thunderscope.constants import EstopMode, LogLevels, ProtoUnixIOTypes
from software.thunderscope.estop_helpers import get_estop_config
from software.thunderscope.robot_communication import RobotCommunication
from software.thunderscope.thunderscope import Thunderscope
from software.thunderscope.thunderscope_config import (
    configure_ai_or_diagnostics,
    connect_robot_view_to_robot_communication,
)
from software.thunderscope.wifi_communication_manager import WifiCommunicationManager

DEFAULT_ROBOT_CHANNEL = 0
DEFAULT_VISUALIZATION_BUFFER_SIZE = 5
DEFAULT_BLUE_RUNTIME_DIR = "/tmp/tbots/blue"
DEFAULT_YELLOW_RUNTIME_DIR = "/tmp/tbots/yellow"


def run_robot_session(
    *,
    run_blue: bool = False,
    run_yellow: bool = False,
    run_diagnostics: bool = True,
    interface: str | None = None,
    channel: int = DEFAULT_ROBOT_CHANNEL,
    keyboard_estop: bool = False,
    disable_communication: bool = False,
    layout_path: str | None = None,
    visualization_buffer_size: int = DEFAULT_VISUALIZATION_BUFFER_SIZE,
    enable_field_movement: bool = False,
    blue_runtime_dir: str = DEFAULT_BLUE_RUNTIME_DIR,
    yellow_runtime_dir: str = DEFAULT_YELLOW_RUNTIME_DIR,
    debug_blue: bool = False,
    debug_yellow: bool = False,
    launch_gc: bool = False,
    verbose: bool = False,
    run_sudo: bool = False,
    log_level: LogLevels = LogLevels.DEBUG,
) -> None:
    """Run the selected live views and release communications when the window closes."""
    if api_implementation.Type() != "upb":
        raise RuntimeError("Thunderscope requires the upb protobuf implementation.")

    multicast_channel = getRobotMulticastChannel(channel)
    estop_mode, estop_path = get_estop_config(keyboard_estop, disable_communication)
    run_full_system = run_blue or run_yellow

    if run_full_system:
        runtime_config = runtime_manager_instance.fetch_runtime_config()
        full_system_context = FullSystem(
            path_to_binary=(
                runtime_config.get_yellow_runtime_path()
                if run_yellow
                else runtime_config.get_blue_runtime_path()
            ),
            full_system_runtime_dir=yellow_runtime_dir
            if run_yellow
            else blue_runtime_dir,
            debug_full_system=debug_yellow if run_yellow else debug_blue,
            friendly_colour_yellow=run_yellow,
            should_restart_on_crash=True,
            run_sudo=run_sudo,
            log_level=log_level,
        )
    else:
        full_system_context = nullcontext()

    config, robot_view = configure_ai_or_diagnostics(
        run_blue,
        run_yellow,
        run_diagnostics,
        visualization_buffer_size,
        enable_field_movement=enable_field_movement,
    )
    thunderscope = Thunderscope(config=config, layout_path=layout_path)
    current_io = thunderscope.proto_unix_io_map[ProtoUnixIOTypes.CURRENT]

    try:
        with (
            (
                Gamecontroller(suppress_logs=not verbose, use_conventional_port=False)
                if launch_gc
                else nullcontext()
            ) as gamecontroller,
            WifiCommunicationManager(
                current_proto_unix_io=current_io,
                multicast_channel=multicast_channel,
                should_setup_full_system=run_full_system,
                interface=interface,
                referee_port=(
                    gamecontroller.get_referee_port()
                    if gamecontroller
                    else SSL_REFEREE_PORT
                ),
            ) as communication_manager,
            RobotCommunication(
                current_proto_unix_io=current_io,
                communication_manager=communication_manager,
                estop_mode=estop_mode,
                estop_path=estop_path,
            ) as robot_communication,
        ):
            if estop_mode == EstopMode.KEYBOARD_ESTOP:
                thunderscope.keyboard_estop_shortcut.activated.connect(
                    robot_communication.toggle_keyboard_estop
                )
            connect_robot_view_to_robot_communication(robot_view, robot_communication)
            with full_system_context as full_system:
                if full_system is not None:
                    full_system.setup_proto_unix_io(current_io)
                thunderscope.show()
    finally:
        thunderscope.window.deleteLater()
