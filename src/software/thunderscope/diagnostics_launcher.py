"""Collect robot settings and launch the existing Thunderscope CLI."""

# ruff: noqa: E402
import json
import os
import re
import subprocess
import sys
from ipaddress import IPv4Address
from pathlib import Path

from software.thunderscope.qt_dependency_bootstrap import prepare

# prepare() re-executes Python with modified Qt library paths. Keep the original
# values so a separate Bazel invocation can bootstrap its own Qt environment.
QT_ENV = "TBOTS_LAUNCHER_QT_ENV"
if QT_ENV not in os.environ:
    os.environ[QT_ENV] = json.dumps(
        {
            key: os.environ.get(key)
            for key in ("LD_LIBRARY_PATH", "DYLD_FRAMEWORK_PATH", "QT_PLUGIN_PATH")
        }
    )
prepare()

import netifaces
import qdarktheme
from PyQt6 import QtCore, QtGui, QtWidgets
from software.thunderscope.set_up_robot import (
    ROBOT_DEFAULT_IDS,
    ROBOT_INTERFACES,
    set_up_robot,
)

HELP_URL = (
    "https://github.com/UBC-Thunderbots/Software/blob/master/"
    "docs/working_with_hardware/useful-robot-commands.md#robot-diagnostics"
)


class RobotSetupWorker(QtCore.QThread):
    """Keep SSH off the GUI thread."""

    def __init__(self, robot, robot_id, channel, interface, parent):
        super().__init__(parent)
        self.args = (robot, robot_id, channel, interface)
        self.error = None

    def run(self) -> None:
        try:
            set_up_robot(*self.args)
        except Exception as error:
            self.error = str(error) or type(error).__name__


class DiagnosticsLauncher(QtWidgets.QDialog):
    """Configure the robot, then hand off to the CLI."""

    def __init__(self):
        super().__init__()
        self.worker = None
        self.command = []
        self.setWindowTitle("Thunderscope Diagnostics")
        self.setWindowIcon(
            QtGui.QIcon(str(Path(__file__).with_name("thunderscope-logo.png")))
        )
        self.preferences = QtCore.QSettings("Thunderbots", "Thunderscope Diagnostics")

        self.robot = QtWidgets.QComboBox()
        self.robot.addItems(list(ROBOT_DEFAULT_IDS))
        self.laptop = QtWidgets.QComboBox()
        self.laptop.setMinimumContentsLength(22)
        self.laptop.setSizeAdjustPolicy(
            QtWidgets.QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
        )
        refresh = QtWidgets.QPushButton("&Refresh")
        refresh.clicked.connect(self.refresh_interfaces)
        network_row = QtWidgets.QHBoxLayout()
        network_row.addWidget(self.laptop, 1)
        network_row.addWidget(refresh)

        self.remote = QtWidgets.QComboBox()
        self.remote.addItems(ROBOT_INTERFACES)
        self.remote.setCurrentText("tbotswifi5")
        self.estop = QtWidgets.QComboBox()
        self.estop.addItem("Physical (USB)", False)
        self.estop.addItem("Keyboard (Space in Thunderscope)", True)
        self.diagnostics = QtWidgets.QCheckBox("Run robot diagnostics")
        self.diagnostics.setChecked(True)
        self.team = QtWidgets.QComboBox()
        self.team.addItem("None (manual diagnostics)", None)
        self.team.addItem("Blue", "blue")
        self.team.addItem("Yellow", "yellow")
        self.team.setToolTip("FullSystem requires field vision.")
        self.channel = QtWidgets.QComboBox()
        self.channel.addItems([str(i) for i in range(16)])
        self.robot_id = QtWidgets.QComboBox()
        self.robot_id.addItems([str(i) for i in range(8)])
        self.robot.currentTextChanged.connect(
            lambda name: self.robot_id.setCurrentText(str(ROBOT_DEFAULT_IDS[name]))
        )
        self.robot_id.setCurrentText(str(ROBOT_DEFAULT_IDS[self.robot.currentText()]))

        form = QtWidgets.QFormLayout()
        form.setFieldGrowthPolicy(
            QtWidgets.QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow
        )
        form.addRow("Robot name", self.robot)
        form.addRow("Laptop network interface", network_row)
        form.addRow("Robot network interface", self.remote)
        form.addRow("Network channel", self.channel)
        form.addRow("E-stop", self.estop)
        form.addRow(self.diagnostics)
        form.addRow("FullSystem team", self.team)

        advanced = QtWidgets.QToolButton()
        advanced.setText("Advanced")
        advanced.setCheckable(True)
        advanced.setToolButtonStyle(QtCore.Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        advanced.setArrowType(QtCore.Qt.ArrowType.RightArrow)
        panel = QtWidgets.QFrame()
        panel.setFrameShape(QtWidgets.QFrame.Shape.StyledPanel)
        advanced_form = QtWidgets.QFormLayout(panel)
        advanced_form.setFieldGrowthPolicy(form.fieldGrowthPolicy())
        advanced_form.addRow("Robot ID", self.robot_id)
        panel.hide()
        advanced.toggled.connect(panel.setVisible)
        advanced.toggled.connect(
            lambda expanded: advanced.setArrowType(
                QtCore.Qt.ArrowType.DownArrow if expanded else QtCore.Qt.ArrowType.RightArrow
            )
        )

        self.status = QtWidgets.QLabel()
        self.status.setWordWrap(True)
        self.status.setMinimumHeight(self.fontMetrics().lineSpacing() * 3)
        self.status.setMinimumWidth(480)
        self.status.setTextFormat(QtCore.Qt.TextFormat.PlainText)
        help_button = QtWidgets.QPushButton("&Help")
        help_button.clicked.connect(
            lambda: QtGui.QDesktopServices.openUrl(QtCore.QUrl(HELP_URL))
        )
        self.start = QtWidgets.QPushButton("&Start Diagnostics")
        self.start.clicked.connect(self.begin_launch)
        self.start.setDefault(True)
        footer = QtWidgets.QHBoxLayout()
        footer.addWidget(help_button)
        footer.addStretch()
        footer.addWidget(self.start)
        for button in (refresh, help_button):
            button.setAutoDefault(False)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(12)
        layout.setSizeConstraint(QtWidgets.QLayout.SizeConstraint.SetFixedSize)
        layout.addLayout(form)
        layout.addWidget(advanced, alignment=QtCore.Qt.AlignmentFlag.AlignLeft)
        layout.addWidget(panel)
        layout.addWidget(self.status)
        layout.addLayout(footer)
        self.refresh_interfaces()

    def refresh_interfaces(self) -> None:
        """Show the laptop's connected IPv4 interfaces."""
        previous = self.laptop.currentData() or self.preferences.value("laptop_interface")
        self.laptop.clear()
        self.laptop.addItem("Choose an interface", None)
        try:
            names = sorted(netifaces.interfaces())
        except OSError:
            self.status.setText("Could not list interfaces. Click Refresh to retry.")
            return
        for name in names:
            # tbots_cli currently joins arguments into a shell command.
            if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]*", name):
                continue
            try:
                for entry in netifaces.ifaddresses(name).get(netifaces.AF_INET, []):
                    address = IPv4Address(entry["addr"])
                    if not address.is_loopback and not address.is_unspecified:
                        self.laptop.addItem(f"{name} ({address})", name)
                        break
            except (OSError, ValueError, KeyError):
                continue
        index = self.laptop.findData(previous)
        self.laptop.setCurrentIndex(
            index if index > 0 else (1 if self.laptop.count() == 2 else 0)
        )
        self.status.setText("Select the laptop interface connected to the robot network.")

    def begin_launch(self) -> None:
        """Build the command from the form and configure the selected robot."""
        interface = self.laptop.currentData()
        team = self.team.currentData()
        if not interface or (not self.diagnostics.isChecked() and team is None):
            self.status.setText(
                "Select a laptop interface and enable diagnostics or FullSystem."
            )
            return
        robot = self.robot.currentText()
        robot_id = int(self.robot_id.currentText())
        channel = int(self.channel.currentText())
        remote = self.remote.currentText()
        self.command = [
            "./tbots.py", "run", "thunderscope_main",
            "--interface", interface, "--channel", str(channel),
        ]
        if self.estop.currentData():
            self.command.append("--keyboard_estop")
        if self.diagnostics.isChecked():
            self.command.append("--run_diagnostics")
        if team:
            self.command.append(f"--run_{team}")

        message = (
            f"Configure {robot}.local as ID {robot_id}, channel {channel}, "
            f"interface {remote}?\n\nThunderloop will restart. Ensure the robot is safe "
            "to test and not in use."
        )
        if team:
            message += "\n\nFullSystem requires correctly configured field vision."
        if QtWidgets.QMessageBox.question(
            self, "Configure robot", message,
            defaultButton=QtWidgets.QMessageBox.StandardButton.No,
        ) != QtWidgets.QMessageBox.StandardButton.Yes:
            return
        self.preferences.setValue("laptop_interface", interface)
        self.status.setText(f"Configuring {robot}.local over SSH…")
        self.setEnabled(False)
        self.worker = RobotSetupWorker(robot, robot_id, channel, remote, self)
        self.worker.finished.connect(self.setup_finished)
        self.worker.start()

    def setup_finished(self) -> None:
        error = self.worker.error
        self.worker.deleteLater()
        self.worker = None
        self.setEnabled(True)
        if error:
            self.status.setText("Robot setup failed. Thunderscope was not launched.")
            QtWidgets.QMessageBox.critical(self, "Robot setup failed", error)
        else:
            self.accept()

    def reject(self) -> None:
        # Do not destroy the dialog while its SSH thread is active.
        if self.worker is None:
            super().reject()


def main() -> int:
    """Use the Bazel workspace like tbots_cli, then execute the generated command."""
    workspace = os.environ.get("BUILD_WORKSPACE_DIRECTORY")
    if workspace:
        os.chdir(workspace)
    app = QtWidgets.QApplication(sys.argv)
    qdarktheme.setup_theme()
    if not Path("tbots.py").is_file():
        QtWidgets.QMessageBox.critical(None, "Launcher error", "Run from Software/src.")
        return 1
    launcher = DiagnosticsLauncher()
    if launcher.exec() != QtWidgets.QDialog.DialogCode.Accepted:
        return 0

    env = os.environ.copy()
    for key in (
        "PYTHONPATH", "PYTHONHOME", "RUNFILES_DIR", "RUNFILES_MANIFEST_FILE",
        "RUNFILES_MANIFEST_ONLY", "JAVA_RUNFILES", "PYTHON_RUNFILES",
        "BUILD_WORKSPACE_DIRECTORY", "BUILD_WORKING_DIRECTORY",
        "BAZEL_PYQT_QT6_ENV_READY", "PASSWORD",
    ):
        env.pop(key, None)
    for key, value in json.loads(env.pop(QT_ENV)).items():
        if value is None:
            env.pop(key, None)
        else:
            env[key] = value
    try:
        result = subprocess.run(launcher.command, env=env, check=False)
    except OSError as error:
        QtWidgets.QMessageBox.critical(None, "Launch failed", str(error))
        return 1
    if result.returncode:
        QtWidgets.QMessageBox.critical(
            None, "Launch failed", "Thunderscope CLI failed. See terminal output."
        )
    return result.returncode


if __name__ == "__main__":
    sys.exit(main())
