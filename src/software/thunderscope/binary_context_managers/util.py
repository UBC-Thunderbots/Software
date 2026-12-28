import logging
import os
import threading
import time
from collections.abc import Iterator

import psutil
from software.py_constants import BINARY_READY_MARKER_PATH


def _find_cmd(command: list[str]) -> Iterator[psutil.Process]:
    """Iterate over running processes that were launched with the given command.

    :param command: Command to match against. List of strings.
    :yield: Processes that match the given command.
    """
    for proc in psutil.process_iter(["cmdline"]):
        try:
            cmdline = proc.info["cmdline"]
            if not cmdline:
                continue

            command_found = " ".join(cmdline)
            for string in command:
                if string not in command_found:
                    break
            else:
                yield proc
        except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
            pass


def is_cmd_running(command: list[str]) -> bool:
    """Check if there is any running process that was launched with the given command.

    :param command: Command to match against. List of strings.
    :return: whether there is a running process that was launched with the given command
    """
    for _ in _find_cmd(command):
        return True
    return False


def kill_cmd_if_running(command: list[str]) -> None:
    """Kill (not terminate) all running processes that was launched with the given command.

    :param command: Command to match against. List of strings.
    """
    for proc in _find_cmd(command):
        try:
            logging.info(f"Killing existing {command[0]} process PID={proc.pid}")
            proc.kill()
            proc.wait(timeout=3)
        except (psutil.NoSuchProcess, psutil.TimeoutExpired):
            pass


def clear_ready_marker(runtime_dir: os.PathLike) -> None:
    """Remove any stale ready marker left in the runtime directory by a previous
    process, so wait_for_ready does not return before the new process is ready.

    :param runtime_dir: The runtime directory shared with the process
    """
    try:
        os.remove(_ready_marker_path(runtime_dir))
    except FileNotFoundError:
        pass


def wait_for_ready(
    runtime_dir: os.PathLike,
    timeout_s: float = 30.0,
    cancel_event: threading.Event | None = None,
) -> bool:
    """Block until the process running in the given runtime directory signals that
    it has bound all of its sockets and wired up its observers.

    :param runtime_dir: The runtime directory shared with the process
    :param timeout_s: How long to wait before giving up
    :param cancel_event: Optional event that stops waiting early when set
    :return: True if the process became ready, False if waiting was cancelled
    :raises TimeoutError: If the process does not become ready in time
    """
    ready_marker = _ready_marker_path(runtime_dir)
    deadline = time.monotonic() + timeout_s
    while not os.path.exists(ready_marker):
        if cancel_event is not None and cancel_event.is_set():
            return False
        if time.monotonic() >= deadline:
            raise TimeoutError(
                f"Timed out after {timeout_s}s waiting for process in "
                f"{runtime_dir} to become ready"
            )
        time.sleep(0.01)
    return True


def _ready_marker_path(runtime_dir: os.PathLike) -> str:
    """Get the path of the ready marker in the given runtime directory

    :param runtime_dir: The runtime directory shared with the process
    :return: The path to the ready marker file
    """
    return os.path.join(runtime_dir, BINARY_READY_MARKER_PATH.lstrip("/"))
