"""Configure the selected robot over SSH before starting Thunderscope."""

import os
import shlex
import uuid
from pathlib import Path

from dotenv import dotenv_values
from paramiko import SSHClient
from tomlkit import dumps, parse

ROBOT_DEFAULT_IDS = {
    "piedpiper": 0,
    "bruhbot": 1,
    "snowbot": 2,
    "robert": 3,
    "swolebot": 4,
    "killit": 5,
    "aimbot": 6,
    "balle": 7,
}
ROBOT_INTERFACES = ("eth0", "tbotswifi5", "tbotswifi6")
CONFIG_PATH = "/opt/tbotspython/robot_config.toml"


def _run(client: SSHClient, command: str, password: str | None = None) -> None:
    """Run a remote command and report failures; send sudo credentials via stdin."""
    if password is not None:
        command = "sudo -S -p '' -- " + command
    stdin, stdout, stderr = client.exec_command(command, timeout=45)
    try:
        if password is not None:
            stdin.write(password + "\n")
            stdin.flush()
        stdin.channel.shutdown_write()
    except OSError:
        if not stdout.channel.exit_status_ready():
            raise
    stdout.read()
    error = stderr.read().decode(errors="replace").strip()
    if stdout.channel.recv_exit_status() != 0:
        if password:
            error = error.replace(password, "[redacted]")
        raise RuntimeError(error or f"Remote command failed: {command}")


def set_up_robot(robot: str, robot_id: int, channel: int, interface: str) -> None:
    """Use the physical robot name for SSH, independently of its logical ID."""
    if robot not in ROBOT_DEFAULT_IDS or interface not in ROBOT_INTERFACES:
        raise ValueError("Unknown robot or robot interface.")
    if not 0 <= robot_id < 8 or not 0 <= channel < 16:
        raise ValueError("Invalid robot ID or channel.")
    password = os.environ.get("PASSWORD") or dotenv_values(Path("../.env")).get(
        "PASSWORD"
    )
    if not password or "\n" in password or "\r" in password:
        raise RuntimeError("Set a valid PASSWORD in the repository's .env file.")

    upload = f"/tmp/tbots-config-{uuid.uuid4().hex}.toml"
    with SSHClient() as client:
        client.load_system_host_keys()
        client.connect(
            f"{robot}.local", username="robot", password=password,
            look_for_keys=False, allow_agent=False,
            timeout=10, auth_timeout=10, banner_timeout=10,
        )
        # Check before stopping the service. The name comes from a fixed dropdown.
        _run(client, f"test -d /sys/class/net/{interface}")
        with client.open_sftp() as sftp:
            sftp.get_channel().settimeout(45)
            # Thunderloop can write this file, so read it after stopping the service.
            _run(client, "systemctl stop thunderloop", password)
            try:
                with sftp.open(CONFIG_PATH, "r") as config:
                    document = parse(config.read().decode())
                document["robot_id"] = str(robot_id)
                document["channel_id"] = str(channel)
                document["network_interface"] = interface
                with sftp.open(upload, "wx") as temp:
                    sftp.chmod(upload, 0o600)
                    temp.write(dumps(document).encode())
                # Replace atomically in the destination directory, preserving permissions.
                script = (
                    'set -eu; dest="$1"; staged=$(mktemp "${dest}.XXXXXX"); '
                    'trap \'rm -f -- "$staged"\' EXIT; '
                    'cat "$2" > "$staged"; chown --reference="$dest" "$staged"; '
                    'chmod --reference="$dest" "$staged"; mv -f -- "$staged" "$dest"'
                )
                _run(
                    client, shlex.join(["sh", "-c", script, "sh", CONFIG_PATH, upload]), password
                )
                _run(client, "systemctl start thunderloop", password)
                _run(client, "systemctl is-active --quiet thunderloop")
            except Exception as error:
                raise RuntimeError(
                    "Configuration failed after stopping Thunderloop. "
                    f"Check the robot before retrying: {error}"
                ) from error
            finally:
                try:
                    sftp.remove(upload)
                except OSError:
                    pass
