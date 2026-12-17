# Qt libs must be preloaded before any Qt binding is imported, so the imports
# below deliberately come after preload_bundled_qt_libs().
# ruff: noqa: E402

from software.thunderscope.qt_dependency_bootstrap import prepare

# Must run before importing any Qt bindings (see qt_dependency_bootstrap).
prepare()

import argparse
import contextlib
import logging
import os
import sys
import threading

import google.protobuf
import software.thunderscope.thunderscope_config as config
from google.protobuf.internal import api_implementation
from software.py_constants import (
    DEFAULT_SIMULATOR_TICK_RATE_MILLISECONDS_PER_TICK,
    DIV_B_NUM_ROBOTS,
    SECONDS_PER_MINUTE,
)
from software.stats.loggers.stats_logger import StatsLogger
from software.thunderscope.binary_context_managers.full_system import FullSystem
from software.thunderscope.binary_context_managers.game_controller import Gamecontroller
from software.thunderscope.binary_context_managers.runtime_manager import (
    runtime_manager_instance,
)
from software.thunderscope.binary_context_managers.simulator import Simulator
from software.thunderscope.binary_context_managers.tigers_autoref import TigersAutoref
from software.thunderscope.constants import (
    CI_DURATION_S,
    LogLevels,
    ProtoUnixIOTypes,
)
from software.thunderscope.proto_unix_io import ProtoUnixIO
from software.thunderscope.robot_session import (
    DEFAULT_BLUE_RUNTIME_DIR,
    DEFAULT_ROBOT_CHANNEL,
    DEFAULT_VISUALIZATION_BUFFER_SIZE,
    DEFAULT_YELLOW_RUNTIME_DIR,
    run_robot_session,
)
from software.thunderscope.thunderscope import Thunderscope
from software.thunderscope.util import (
    async_sim_ticker,
    exit_poller,
    realtime_sim_ticker,
    sync_simulation,
)

protobuf_impl_type = api_implementation.Type()
assert protobuf_impl_type == "upb", (
    f"Trying to use the {protobuf_impl_type} protobuf implementation. "
    "Please use the upb implementation, available in python protobuf version 4.21.0 and above."
    f"The current version of protobuf is {google.protobuf.__version__}"
)

###########################################################################
#                         Thunderscope Main                               #
###########################################################################

if __name__ == "__main__":
    logging.getLogger().setLevel(logging.INFO)

    # Setup parser
    parser = argparse.ArgumentParser(
        description="Thunderscope: Run with no arguments to run AI vs AI"
    )

    parser.add_argument(
        "--layout",
        action="store",
        help="Which layout to run, if not specified the last layout will run",
    )

    # Runtime directories
    parser.add_argument(
        "--simulator_runtime_dir",
        type=str,
        help="simulator runtime directory",
        default="/tmp/tbots/sim",
    )
    parser.add_argument(
        "--blue_full_system_runtime_dir",
        type=str,
        help="blue full_system runtime directory",
        default=DEFAULT_BLUE_RUNTIME_DIR,
    )
    parser.add_argument(
        "--yellow_full_system_runtime_dir",
        type=str,
        help="yellow full_system runtime directory",
        default=DEFAULT_YELLOW_RUNTIME_DIR,
    )

    # Debugging
    parser.add_argument(
        "--debug_blue_full_system",
        action="store_true",
        default=False,
        help="Debug blue full_system",
    )
    parser.add_argument(
        "--debug_yellow_full_system",
        action="store_true",
        default=False,
        help="Debug yellow full_system",
    )
    parser.add_argument(
        "--debug_simulator",
        action="store_true",
        default=False,
        help="Debug the simulator",
    )
    parser.add_argument(
        "--log_level",
        action="store",
        help="Minimum g3log level for full_system logs",
        choices=[level for level in LogLevels],
        default=LogLevels.DEBUG,
        type=LogLevels,
    )
    parser.add_argument(
        "--blue_log",
        action="store",
        help="Replay folder for the blue full_system",
        default=None,
        type=os.path.abspath,
    )
    parser.add_argument(
        "--yellow_log",
        action="store",
        help="Replay folder for the yellow full_system",
        default=None,
    )

    parser.add_argument(
        "--verbose",
        action="store_true",
        default=False,
        help="Include logs from the Gamecontroller and Autoref",
    )

    # Run blue or yellow full system over WiFi
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--run_blue",
        action="store_true",
        help="Run full system as the blue team, over WiFi; estop required",
    )
    group.add_argument(
        "--run_yellow",
        action="store_true",
        help="Run full system as the yellow team, over WiFi; estop required",
    )

    parser.add_argument(
        "--run_diagnostics",
        action="store_true",
        help="Run robots diagnostics for Manual or Xbox control; estop required",
    )
    parser.add_argument(
        "--interface",
        action="store",
        type=str,
        default=None,
        help="Which interface to communicate over",
    )
    parser.add_argument(
        "--channel",
        action="store",
        type=int,
        default=DEFAULT_ROBOT_CHANNEL,
        help="Which channel to communicate over",
    )

    parser.add_argument(
        "--visualization_buffer_size",
        action="store",
        type=int,
        default=DEFAULT_VISUALIZATION_BUFFER_SIZE,
        help="How many packets to buffer while rendering",
    )
    parser.add_argument(
        "--enable_realism",
        action="store_true",
        default=False,
        help="set realism flag to use realistic config",
    )
    parser.add_argument(
        "--estop_baudrate",
        action="store",
        type=int,
        default=115200,
        help="Estop Baudrate",
    )
    parser.add_argument(
        "--ci_mode",
        action="store_true",
        default=False,
        help="Runs the simulation with sped-up time",
    )
    parser.add_argument(
        "--enable_autogc",
        action="store_true",
        default=False,
        help="Automatically handles gamecontroller referee events",
    )
    parser.add_argument(
        "--enable_autoref", action="store_true", default=False, help="Enable autoref"
    )
    parser.add_argument(
        "--show_autoref_gui",
        action="store_true",
        default=False,
        help="Show TigersAutoref GUI",
    )
    parser.add_argument(
        "--sudo",
        action="store_true",
        default=False,
        help="Run unix_full_system under sudo",
    )

    estop_group = parser.add_mutually_exclusive_group()
    estop_group.add_argument(
        "--keyboard_estop",
        action="store_true",
        default=False,
        help="Allows the use of the spacebar as an estop instead of a physical one",
    )
    estop_group.add_argument(
        "--disable_communication",
        action="store_true",
        default=False,
        help="Disables checking for estop plugged in (ONLY USE FOR LOCAL TESTING)",
    )

    parser.add_argument(
        "--empty",
        action="store_true",
        default=False,
        help="Whether to populate with default robot positions (False) or start with an empty field (True) for AI vs AI",
    )

    parser.add_argument(
        "--launch_gc",
        action="store_true",
        default=False,
        help="whether or not to launch the gamecontroller when --run_blue or --run_yellow is ran",
    )

    parser.add_argument(
        "--record_stats",
        action="store",
        type=int,
        default=0,
        help="Record stats about fullsystem performance (during AI vs AI) for a set amount of time in minutes",
    )

    args = parser.parse_args()

    # we only have --launch_gc parameter but not args.run_yellow and args.run_blue
    if not args.run_blue and not args.run_yellow and args.launch_gc:
        parser.error(
            "--launch_gc has to be ran with --run_blue or --run_yellow argument"
        )

    elif args.run_blue or args.run_yellow or args.run_diagnostics:
        run_robot_session(
            run_blue=args.run_blue,
            run_yellow=args.run_yellow,
            run_diagnostics=args.run_diagnostics,
            interface=args.interface,
            channel=args.channel,
            keyboard_estop=args.keyboard_estop,
            disable_communication=args.disable_communication,
            layout_path=args.layout,
            visualization_buffer_size=args.visualization_buffer_size,
            blue_runtime_dir=args.blue_full_system_runtime_dir,
            yellow_runtime_dir=args.yellow_full_system_runtime_dir,
            debug_blue=args.debug_blue_full_system,
            debug_yellow=args.debug_yellow_full_system,
            launch_gc=args.launch_gc,
            verbose=args.verbose,
            run_sudo=args.sudo,
            log_level=args.log_level,
        )

    ###########################################################################
    #                              Replay                                     #
    ###########################################################################
    #
    # Don't start any binaries and just replay a log.
    elif args.blue_log or args.yellow_log:
        tscope = Thunderscope(
            config=config.configure_replay_view(
                args.blue_log,
                args.yellow_log,
                args.visualization_buffer_size,
            ),
            layout_path=args.layout,
        )
        tscope.show()

    ###########################################################################
    #           Blue AI vs Yellow AI + Simulator + Gamecontroller             #
    ###########################################################################
    #
    # Run two AIs against each other with the er-force simulator. We also run
    # the gamecontroller which can be accessed from http://localhost:8081
    #
    # The async sim ticket ticks the simulator at a fixed rate.
    else:
        tscope = Thunderscope(
            config=config.configure_two_ai_gamecontroller_view(
                args.visualization_buffer_size
            ),
            layout_path=args.layout,
        )

        if args.record_stats:
            args.ci_mode = True
            args.enable_autogc = True
            args.enable_autoref = True

        def __ticker(tick_rate_ms: int) -> None:
            """Setup the world and tick simulation forever

            :param tick_rate_ms: The tick rate of the simulation

            """
            sync_simulation(
                tscope,
                0 if args.empty else DIV_B_NUM_ROBOTS,
            )

            if args.ci_mode:
                async_sim_ticker(
                    tick_rate_ms,
                    tscope.proto_unix_io_map[ProtoUnixIOTypes.BLUE],
                    tscope.proto_unix_io_map[ProtoUnixIOTypes.YELLOW],
                    tscope.proto_unix_io_map[ProtoUnixIOTypes.SIM],
                    tscope,
                )
            else:
                realtime_sim_ticker(
                    tick_rate_ms, tscope.proto_unix_io_map[ProtoUnixIOTypes.SIM], tscope
                )

        # Fetch the AI runtime/backends
        runtime_config = runtime_manager_instance.fetch_runtime_config()

        # Launch all binaries
        with (
            Simulator(
                args.simulator_runtime_dir, args.debug_simulator, args.enable_realism
            ) as simulator,
            FullSystem(
                path_to_binary=runtime_config.get_blue_runtime_path(),
                full_system_runtime_dir=args.blue_full_system_runtime_dir,
                debug_full_system=args.debug_blue_full_system,
                friendly_colour_yellow=False,
                should_restart_on_crash=False,
                run_sudo=args.sudo,
                running_in_realtime=(not args.ci_mode),
                log_level=args.log_level,
            ) as blue_fs,
            FullSystem(
                path_to_binary=runtime_config.get_yellow_runtime_path(),
                full_system_runtime_dir=args.yellow_full_system_runtime_dir,
                debug_full_system=args.debug_yellow_full_system,
                friendly_colour_yellow=True,
                should_restart_on_crash=False,
                run_sudo=args.sudo,
                running_in_realtime=(not args.ci_mode),
                log_level=args.log_level,
            ) as yellow_fs,
            Gamecontroller(
                suppress_logs=(not args.verbose),
                automate_referee=args.enable_autogc,
            ) as gamecontroller,
            (
                # Here we only initialize autoref if the --enable_autoref flag is requested.
                # To avoid nested Python withs, the autoref is initialized as None when this flag doesn't exist.
                # All calls to autoref should be guarded with args.enable_autoref
                TigersAutoref(
                    ci_mode=True,
                    gc=gamecontroller,
                    suppress_logs=(not args.verbose),
                    tick_rate_ms=DEFAULT_SIMULATOR_TICK_RATE_MILLISECONDS_PER_TICK,
                    show_gui=args.show_autoref_gui,
                )
                if args.enable_autoref
                else contextlib.nullcontext()
            ) as autoref,
            (
                StatsLogger(
                    proto_unix_io=tscope.proto_unix_io_map[ProtoUnixIOTypes.BLUE],
                    record_enemy_stats=True,
                    friendly_colour_yellow=False,
                )
                if args.record_stats
                else contextlib.nullcontext()
            ) as blue_stats_logger,
            (
                StatsLogger(
                    proto_unix_io=tscope.proto_unix_io_map[ProtoUnixIOTypes.YELLOW],
                    friendly_colour_yellow=True,
                )
                if args.record_stats
                else contextlib.nullcontext()
            ) as yellow_stats_logger,
        ):
            tscope.register_refresh_function(gamecontroller.refresh)

            autoref_proto_unix_io = ProtoUnixIO()

            blue_fs.setup_proto_unix_io(tscope.proto_unix_io_map[ProtoUnixIOTypes.BLUE])

            yellow_fs.setup_proto_unix_io(
                tscope.proto_unix_io_map[ProtoUnixIOTypes.YELLOW]
            )

            if args.record_stats and blue_stats_logger and yellow_stats_logger:
                tscope.register_refresh_function(blue_stats_logger.refresh)
                tscope.register_refresh_function(yellow_stats_logger.refresh)

            simulator.setup_proto_unix_io(
                tscope.proto_unix_io_map[ProtoUnixIOTypes.SIM],
                tscope.proto_unix_io_map[ProtoUnixIOTypes.BLUE],
                tscope.proto_unix_io_map[ProtoUnixIOTypes.YELLOW],
                autoref_proto_unix_io,
            )
            gamecontroller.setup_proto_unix_io(
                blue_full_system_proto_unix_io=tscope.proto_unix_io_map[
                    ProtoUnixIOTypes.BLUE
                ],
                yellow_full_system_proto_unix_io=tscope.proto_unix_io_map[
                    ProtoUnixIOTypes.YELLOW
                ],
                autoref_proto_unix_io=autoref_proto_unix_io,
                simulator_proto_unix_io=tscope.proto_unix_io_map[ProtoUnixIOTypes.SIM],
            )
            if args.enable_autoref:
                autoref.setup_ssl_wrapper_packets(
                    autoref_proto_unix_io,
                )

            # Start the simulator
            sim_ticker_thread = threading.Thread(
                target=__ticker,
                args=(DEFAULT_SIMULATOR_TICK_RATE_MILLISECONDS_PER_TICK,),
                daemon=True,
            )

            if args.enable_autoref and args.ci_mode:
                # In CI mode, we want AI vs AI to end automatically after a given time (CI_DURATION_S). The exiter
                # thread is passed an exit handler that will close the Thunderscope window
                # This exit handler is necessary because Qt runs on the main thread, so tscope.show() is a blocking
                # call so we need to somehow close it before doing our resource cleanup
                exiter_thread = threading.Thread(
                    target=exit_poller,
                    args=(
                        (args.record_stats * SECONDS_PER_MINUTE)
                        if args.record_stats
                        else CI_DURATION_S,
                        lambda: tscope.close(),
                    ),
                    daemon=True,
                )

                exiter_thread.start()  # start the exit countdown
                sim_ticker_thread.start()  # start the simulation ticking

                tscope.show()  # blocking!

                # these resource cleanups occur after tscope.close() is called by the exiter_thread
                exiter_thread.join()
                sim_ticker_thread.join()

                sys.exit(0)
            else:
                sim_ticker_thread.start()  # start the simulation ticking
                tscope.show()  # blocking!

                # resource cleanup occurs after Thunderscope is closed by the user
                sim_ticker_thread.join()
