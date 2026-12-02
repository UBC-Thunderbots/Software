from os import getenv

from dotenv import load_dotenv
from paramiko import AutoAddPolicy, SSHClient
from tomlkit import dumps, parse, TOMLDocument

# Remember to delete local .venv !!!

def set_up_robot(robot_id: str, robot_network_interface: str) -> None:
    """toienwafote
    """

    ip_to_name: dict = {
        0: "foo",
        1: "foo",
        2: "snow",
        3: "foo",
        4: "swole",
        5: "foo",
        6: "aim",
        7: "foo",
    }

    config_file_path: str = "/opt/tbotspython/robot_config.toml"
    temporary_file_path: str = "/tmp/robot_config.toml"
    config_key_network_interface: str = "network_interface"
    config_key_robot_id: str = "robot_id"
    password: str = "foo"
    read_mode: str = "r"
    username: str = "robot"
    write_mode: str = "w"

    host: str = ip_to_name[robot_id] + "bot.local"

    with SSHClient() as client:
        client.set_missing_host_key_policy(AutoAddPolicy())

        client.connect(host, username=username, password=password)

        with client.open_sftp() as sftp:
            with sftp.open(config_file_path, read_mode) as file:
                data: bytes = file.read()

            document: TOMLDocument = parse(data.decode())

            document[config_key_network_interface] = robot_network_interface
            document[config_key_robot_id] = robot_id

            with sftp.open(temporary_file_path, write_mode) as file:
                file.write(dumps(document))

        copy_file: str = f"echo {password} | sudo -S cp {temporary_file_path} {config_file_path}"
        remove_temporary_file: str = f"echo {password} | sudo -S rm {temporary_file_path}"
        restart_thunderloop: str = "restart"

        _, stdout, stderr = client.exec_command(" && ".join([copy_file, remove_temporary_file, restart_thunderloop]))
        # !!!
