"""Desktop launcher for Thunderscope Diagnostics."""

# The Bazel Qt wheels must be set up before importing Qt.
# ruff: noqa: E402
from software.thunderscope.qt_dependency_bootstrap import prepare

prepare()

import logging
import sys
from ipaddress import IPv4Address
from pathlib import Path

import netifaces
from PyQt6 import QtCore, QtGui, QtWidgets
from software.py_constants import ROBOT_MULTICAST_CHANNELS
from software.thunderscope.estop_helpers import get_estop_path
from software.thunderscope.robot_session import DEFAULT_ROBOT_CHANNEL, run_robot_session
from software.thunderscope.thunderscope_config import initialize_application

HELP_URL = (
    "https://github.com/UBC-Thunderbots/Software/blob/master/"
    "docs/working_with_hardware/useful-robot-commands.md#robot-diagnostics"
)
LAST_INTERFACE_KEY = "last_laptop_interface"
logger = logging.getLogger(__name__)


def laptop_interfaces() -> dict[str, str]:
    """Return adapters with a usable IPv4 address for robot discovery."""
    interfaces = {}
    for name in sorted(netifaces.interfaces()):
        try:
            addresses = netifaces.ifaddresses(name).get(netifaces.AF_INET, [])
        except (OSError, ValueError):
            continue
        for entry in addresses:
            address = IPv4Address(entry["addr"])
            if not (address.is_loopback or address.is_unspecified):
                interfaces[name] = str(address)
                break
    return interfaces


class DiagnosticsLauncher(QtWidgets.QDialog):
    """Collect startup settings without taking control of a robot."""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("Thunderscope Diagnostics")
        self.setWindowIcon(
            QtGui.QIcon(str(Path(__file__).with_name("thunderscope-logo.png")))
        )
        self.settings = QtCore.QSettings("Thunderbots", "Thunderscope Diagnostics")

        self.interface = QtWidgets.QComboBox()
        self.interface.setPlaceholderText("Choose an interface")
        refresh = QtWidgets.QPushButton("&Refresh")
        refresh.setAutoDefault(False)
        refresh.clicked.connect(self.refresh_interfaces)
        network_row = QtWidgets.QHBoxLayout()
        network_row.addWidget(self.interface, 1)
        network_row.addWidget(refresh)

        self.estop = QtWidgets.QComboBox()
        self.estop.addItem("Physical (USB)", False)
        self.estop.addItem("Keyboard (Space in Thunderscope)", True)

        self.point_and_click = QtWidgets.QCheckBox("Enable &point-and-click driving")
        self.point_and_click.setToolTip("Requires field vision and starts FullSystem.")
        self.team_colour = QtWidgets.QComboBox()
        self.team_colour.addItems(["Blue", "Yellow"])
        team_label = QtWidgets.QLabel("&Team colour")
        team_label.setBuddy(self.team_colour)
        for widget in (team_label, self.team_colour):
            widget.setEnabled(False)
            self.point_and_click.toggled.connect(widget.setEnabled)

        self.channel = QtWidgets.QComboBox()
        for channel in sorted(ROBOT_MULTICAST_CHANNELS):
            self.channel.addItem(str(channel), channel)
        self.channel.setMinimumContentsLength(6)
        self.channel.setCurrentIndex(self.channel.findData(DEFAULT_ROBOT_CHANNEL))
        self.channel.setToolTip("Match the robot's configured channel.")

        advanced = QtWidgets.QToolButton()
        advanced.setText("Advanced")
        advanced.setCheckable(True)
        advanced.setToolButtonStyle(QtCore.Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        advanced.setArrowType(QtCore.Qt.ArrowType.RightArrow)
        advanced_panel = QtWidgets.QFrame()
        advanced_panel.setFrameShape(QtWidgets.QFrame.Shape.StyledPanel)
        advanced_form = QtWidgets.QFormLayout(advanced_panel)
        advanced_form.addRow("Robot network &channel", self.channel)
        advanced_form.addRow(QtWidgets.QLabel("Match the robot's configured channel."))
        advanced_panel.hide()
        advanced.toggled.connect(advanced_panel.setVisible)
        advanced_form.setFieldGrowthPolicy(
            QtWidgets.QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow
        )
        advanced.toggled.connect(
            lambda expanded: advanced.setArrowType(
                QtCore.Qt.ArrowType.DownArrow
                if expanded
                else QtCore.Qt.ArrowType.RightArrow
            )
        )

        self.status = QtWidgets.QLabel()
        self.status.setWordWrap(True)
        self.status.setTextFormat(QtCore.Qt.TextFormat.PlainText)
        self.status.hide()

        help_button = QtWidgets.QPushButton("&Help")
        help_button.setAutoDefault(False)
        help_button.clicked.connect(self.open_help)
        robot_setup = QtWidgets.QPushButton("Configure robot network")
        robot_setup.setEnabled(False)
        robot_setup.setToolTip("Available when robot network setup is integrated.")
        self.start = QtWidgets.QPushButton("&Start Diagnostics")
        self.start.setDefault(True)
        self.start.clicked.connect(self.validate_and_start)
        footer = QtWidgets.QHBoxLayout()
        footer.addWidget(help_button)
        footer.addStretch()
        footer.addWidget(robot_setup)
        footer.addWidget(self.start)

        form = QtWidgets.QFormLayout()
        interface_label = QtWidgets.QLabel("&Laptop network interface")
        interface_label.setBuddy(self.interface)
        form.addRow(interface_label, network_row)
        form.addRow("&E-stop", self.estop)
        form.addRow(self.point_and_click)
        form.addRow(team_label, self.team_colour)
        form.setFieldGrowthPolicy(
            QtWidgets.QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow
        )

        layout = QtWidgets.QVBoxLayout(self)
        layout.addLayout(form)
        layout.addWidget(advanced, alignment=QtCore.Qt.AlignmentFlag.AlignLeft)
        layout.addWidget(advanced_panel)
        layout.addWidget(self.status)
        layout.addLayout(footer)

        self.interface.currentIndexChanged.connect(self.interface_changed)
        self.refresh_interfaces()

    def set_status(self, message: str = "") -> None:
        self.status.setText(message)
        self.status.setVisible(bool(message))

    def interface_changed(self, index: int) -> None:
        self.start.setEnabled(index >= 0)
        if index >= 0:
            self.set_status()

    def refresh_interfaces(self) -> None:
        previous = self.interface.currentData() or self.settings.value(
            LAST_INTERFACE_KEY
        )
        self.interface.clear()
        self.start.setEnabled(False)
        try:
            interfaces = laptop_interfaces()
        except OSError:
            logger.exception("Could not list laptop network interfaces")
            self.set_status("Could not list laptop interfaces. Click Refresh to retry.")
            return

        for name, address in interfaces.items():
            self.interface.addItem(f"{name}  ({address})", name)

        index = self.interface.findData(previous) if previous else -1
        if index == -1 and len(interfaces) == 1:
            index = 0
        self.interface.setCurrentIndex(index)
        if not interfaces:
            self.set_status("Connect to the robot network, then click Refresh.")
        elif index == -1:
            self.set_status(
                "Choose the laptop interface connected to the robot network."
            )

    def validate_and_start(self) -> None:
        try:
            interface_available = self.interface.currentData() in laptop_interfaces()
        except OSError:
            logger.exception("Could not check the selected laptop network interface")
            self.set_status(
                "Could not check the laptop interface. Click Refresh to retry."
            )
            return
        if not interface_available:
            self.refresh_interfaces()
            self.set_status(
                "The selected interface is unavailable. Check the connection."
            )
            return

        try:
            estop_available = self.estop.currentData() or get_estop_path()
        except OSError:
            logger.exception("Could not check the USB E-stop")
            self.set_status(
                "Could not check the USB E-stop. Reconnect it and try again."
            )
            return
        if not estop_available:
            self.set_status("Plug in the USB E-stop and try again.")
            return

        self.set_status()
        self.accept()

    def open_help(self) -> None:
        if not QtGui.QDesktopServices.openUrl(QtCore.QUrl(HELP_URL)):
            self.set_status(f"Could not open the browser. Guide: {HELP_URL}")
            self.status.setTextInteractionFlags(
                QtCore.Qt.TextInteractionFlag.TextSelectableByMouse
            )

    def run_diagnostics(self) -> None:
        point_and_click = self.point_and_click.isChecked()
        run_robot_session(
            interface=self.interface.currentData(),
            channel=self.channel.currentData(),
            keyboard_estop=self.estop.currentData(),
            run_blue=point_and_click and self.team_colour.currentText() == "Blue",
            run_yellow=point_and_click and self.team_colour.currentText() == "Yellow",
            enable_field_movement=point_and_click,
        )
        self.settings.setValue(LAST_INTERFACE_KEY, self.interface.currentData())


def main() -> int:
    """Show the launcher and return to it if a session fails to start."""
    logging.basicConfig(level=logging.INFO)
    initialize_application()
    launcher = DiagnosticsLauncher()
    while launcher.exec() == QtWidgets.QDialog.DialogCode.Accepted:
        try:
            launcher.run_diagnostics()
        except Exception as error:
            logger.exception("Could not start Thunderscope Diagnostics")
            launcher.set_status(f"Could not start Diagnostics. {error}")
        else:
            break
    return 0


if __name__ == "__main__":
    sys.exit(main())
