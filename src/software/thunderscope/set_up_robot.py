from os import getenv

from dotenv import load_dotenv
from paramiko import AutoAddPolicy, SSHClient
from tomlkit import dumps, parse, TOMLDocument

def set_up_robot(robot_id: int, robot_network_interface: str) -> None:
    """Connects to and sets up the robot's configuration details

    :param robot_id: The robot's ID; a number from 0 to 7, inclusive.
    :param robot_network_interface: The network interface the robot will use.

    :raises RuntimeError: PASSWORD is not set in the .env or the commands failed to execute.
    """

    load_dotenv()

    password: str | None = getenv('PASSWORD')
    if password is None:
        raise RuntimeError("PASSWORD is not set; add it in a .env file.")

    ip_to_name: dict[int, str] = {
        0: "piedpiper",
        1: "bruhbot",
        2: "snowbot",
        3: "robert",
        4: "swolebot",
        5: "killit",
        6: "aimbot",
        7: "balle",
    }

    config_file_path: str = "/opt/tbotspython/robot_config.toml"
    temp_file_path: str = "/tmp/robot_config.toml"
    config_key_network_interface: str = "network_interface"
    config_key_robot_id: str = "robot_id"
    read_mode: str = "r"
    sudo: str = f"echo {password} | sudo -S"
    username: str = "robot"
    write_mode: str = "w"

    host: str = ip_to_name[robot_id] + ".local"

    with SSHClient() as client:
        client.set_missing_host_key_policy(AutoAddPolicy())

        client.connect(host, username=username, password=password)

        with client.open_sftp() as sftp:
            with sftp.open(config_file_path, read_mode) as file:
                data: bytes = file.read()

            document: TOMLDocument = parse(data.decode())

            document[config_key_network_interface] = robot_network_interface
            document[config_key_robot_id] = str(robot_id)

            with sftp.open(temp_file_path, write_mode) as file:
                file.write(dumps(document))

        copy_file: str = f"{sudo} cp {temp_file_path} {config_file_path}"
        remove_temp_file: str = f"echo {password} | sudo -S rm {temp_file_path}"
        restart_thunderloop: str = "restart"

        _, stdout, stderr = client.exec_command(" && ".join([copy_file, remove_temp_file, restart_thunderloop]))
        if stdout.channel.recv_exit_status() != 0:
            raise RuntimeError(stderr.read().decode())
