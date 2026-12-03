from enum import Enum

from pyqtgraph.Qt import QtCore, QtWidgets
from software.py_constants import CHICKER_TIMEOUT

import proto.import_all_protos as protos
from software.thunderscope.common import common_widgets
from software.thunderscope.constants import DiagnosticsConstants
from software.thunderscope.proto_unix_io import ProtoUnixIO


class ChickerCommandMode(Enum):
    """The types of chicker commands that we can send to the robots"""

    KICK = 1
    CHIP = 2
    AUTOKICK = 3
    AUTOCHIP = 4
    KICK_PULSE_WIDTH = 5
    CHIP_PULSE_WIDTH = 6
    AUTOKICK_PULSE_WIDTH = 7
    AUTOCHIP_PULSE_WIDTH = 8


class ChickerWidget(QtWidgets.QWidget):
    """This widget provides an interface to send PowerControl messages for
    kicking and chipping actions to the robot. Each control has a slider and
    a number input on the same row, so values can either be dragged or typed
    in directly. There are also buttons for sending single kick/chip commands
    or turning on autokick/autochip.

    NOTE: The powerboards run in regulation mode, which means that they are
    always charged and do not need to be explicitly charged.

    The powerboard also has an internal cooldown, so spamming kick or chip
    will not work until the capacitors charge up and the cooldown is over.
    """

    def __init__(self, proto_unix_io: ProtoUnixIO) -> None:
        """Initialize the ChickerWidget

        :param proto_unix_io: ProtoUnixIO to send messages to the robot
        """
        super().__init__()

        self.proto_unix_io: ProtoUnixIO = proto_unix_io

        self.enabled = True

        self.kick_chip_locked = False

        chicker_widget_vbox_layout = QtWidgets.QVBoxLayout()
        chicker_widget_vbox_layout.setContentsMargins(0, 0, 0, 0)
        self.setLayout(chicker_widget_vbox_layout)

        (
            self.kick_power_row,
            self.kick_power_slider,
            self.kick_power_input,
        ) = common_widgets.create_slider_with_input(
            "Power (m/s)",
            0,
            DiagnosticsConstants.MIN_KICK_POWER,
            DiagnosticsConstants.MAX_KICK_POWER,
            DiagnosticsConstants.KICK_POWER_STEPPER,
        )

        (
            self.chip_distance_row,
            self.chip_distance_slider,
            self.chip_distance_input,
        ) = common_widgets.create_slider_with_input(
            "Chip Distance (m)",
            1,
            DiagnosticsConstants.MIN_CHIP_POWER,
            DiagnosticsConstants.MAX_CHIP_POWER,
            DiagnosticsConstants.CHIP_DISTANCE_STEPPER,
        )

        (
            self.kicker_pulse_width_row,
            self.kicker_pulse_width_slider,
            self.kicker_pulse_width_input,
        ) = common_widgets.create_slider_with_input(
            "Kicker Pulse Width",
            0,
            DiagnosticsConstants.MIN_PULSE_WIDTH,
            DiagnosticsConstants.MAX_PULSE_WIDTH,
            DiagnosticsConstants.PULSE_WIDTH_STEPPER,
        )

        (
            self.chipper_pulse_width_row,
            self.chipper_pulse_width_slider,
            self.chipper_pulse_width_input,
        ) = common_widgets.create_slider_with_input(
            "Chipper Pulse Width",
            0,
            DiagnosticsConstants.MIN_PULSE_WIDTH,
            DiagnosticsConstants.MAX_PULSE_WIDTH,
            DiagnosticsConstants.PULSE_WIDTH_STEPPER,
        )

        # Group the rows so that only one set is visible at a time
        self.power_rows_widget = QtWidgets.QWidget()
        power_rows_layout = QtWidgets.QVBoxLayout()
        power_rows_layout.setContentsMargins(0, 4, 0, 0)
        power_rows_layout.addWidget(self.kick_power_row)
        power_rows_layout.addWidget(self.chip_distance_row)
        self.power_rows_widget.setLayout(power_rows_layout)

        self.pulse_width_rows_widget = QtWidgets.QWidget()
        pulse_width_rows_layout = QtWidgets.QVBoxLayout()
        pulse_width_rows_layout.setContentsMargins(0, 4, 0, 0)
        pulse_width_rows_layout.addWidget(self.kicker_pulse_width_row)
        pulse_width_rows_layout.addWidget(self.chipper_pulse_width_row)
        self.pulse_width_rows_widget.setLayout(pulse_width_rows_layout)

        self.sliders_box = QtWidgets.QGroupBox(
            "Kick Power, Chip Distance, and Pulse Widths"
        )
        sliders_box_layout = QtWidgets.QVBoxLayout()
        sliders_box_layout.setContentsMargins(0, 4, 0, 0)
        sliders_box_layout.addWidget(self.power_rows_widget)
        sliders_box_layout.addWidget(self.pulse_width_rows_widget)
        self.sliders_box.setLayout(sliders_box_layout)

        chicker_widget_vbox_layout.addWidget(self.sliders_box)

        # Initializing kick & chip buttons
        (
            self.kick_chip_buttons_box,
            self.kick_chip_buttons,
        ) = common_widgets.create_buttons(["Kick", "Chip"])

        self.kick_chip_buttons_box.setTitle("Single Kick and Chip")

        self.kick_button = self.kick_chip_buttons[0]
        self.chip_button = self.kick_chip_buttons[1]

        # Initializing auto kick & chip buttons
        self.radio_buttons_group = QtWidgets.QButtonGroup()
        (
            self.auto_kick_chip_buttons_box,
            self.auto_kick_chip_buttons,
        ) = common_widgets.create_radio(
            ["No Auto", "Auto Kick", "Auto Chip"], self.radio_buttons_group
        )
        self.auto_kick_chip_buttons_box.setTitle("Auto Kick and Chip")

        self.no_auto_button = self.auto_kick_chip_buttons[0]
        self.auto_kick_button = self.auto_kick_chip_buttons[1]
        self.auto_chip_button = self.auto_kick_chip_buttons[2]

        self.no_auto_button.setChecked(True)
        self.no_auto_button.toggled.connect(
            self.__update_kick_chip_buttons_accessibility
        )

        self.power_mode_buttons_group = QtWidgets.QButtonGroup()
        (
            self.power_mode_buttons_box,
            self.power_mode_buttons,
        ) = common_widgets.create_radio(
            ["Power (m/s or m)", "Power (Pulse Width)"], self.power_mode_buttons_group
        )
        self.power_mode_buttons_box.setTitle("Power Mode")

        self.meters_per_second_button = self.power_mode_buttons[0]
        self.pulse_width_button = self.power_mode_buttons[1]

        self.meters_per_second_button.clicked.connect(self.hide_pulse_width_show_power)
        self.pulse_width_button.clicked.connect(self.hide_power_show_pulse_width)

        self.meters_per_second_button.setChecked(True)
        self.hide_pulse_width_show_power()

        self.kick_button.clicked.connect(
            lambda: self.send_command_and_timeout(
                ChickerCommandMode.KICK_PULSE_WIDTH
                if self.pulse_width_button.isChecked()
                else ChickerCommandMode.KICK
            )
        )
        self.chip_button.clicked.connect(
            lambda: self.send_command_and_timeout(
                ChickerCommandMode.CHIP_PULSE_WIDTH
                if self.pulse_width_button.isChecked()
                else ChickerCommandMode.CHIP
            )
        )

        chicker_widget_vbox_layout.addWidget(self.power_mode_buttons_box)
        chicker_widget_vbox_layout.addWidget(self.auto_kick_chip_buttons_box)
        chicker_widget_vbox_layout.addWidget(self.kick_chip_buttons_box)

    def hide_pulse_width_show_power(self):
        """Replace the pulse_width kicker/chipper rows with the m/s and m ones"""
        self.pulse_width_rows_widget.setVisible(False)
        self.power_rows_widget.setVisible(True)

    def hide_power_show_pulse_width(self):
        """Replace the m/s and m kicker/chipper rows with the pulse_width ones"""
        self.power_rows_widget.setVisible(False)
        self.pulse_width_rows_widget.setVisible(True)

    def send_command_and_timeout(self, command: ChickerCommandMode) -> None:
        """If the kick/chip buttons are enabled and unlocked, send a kick/chip command
        and then disable and lock the buttons. The buttons will be re-enabled and unlocked
        after CHICKER_TIMEOUT.

        :param command: the chicker command to send; should be either
                        ChickerCommandMode.KICK or ChickerCommandMode.CHIP
        """
        if not self.kick_chip_locked:
            self.kick_chip_locked = True

            common_widgets.disable_button(self.kick_button)
            common_widgets.disable_button(self.chip_button)

            self.send_command(command)

            def unlock_kick_chip():
                self.kick_chip_locked = False
                self.__update_kick_chip_buttons_accessibility()

            QtCore.QTimer.singleShot(int(CHICKER_TIMEOUT), unlock_kick_chip)

    def send_command(self, command: ChickerCommandMode) -> None:
        """Send a [auto]kick or [auto]chip primitive with the currently set
        kick power or chip distance

        :param command: the type of chicker command to send
        """
        # Get the current values from the number inputs
        kick_power = self.kick_power_input.value()
        chip_dist = self.chip_distance_input.value()
        kick_pulse_width = self.kicker_pulse_width_input.value()
        chip_pulse_width = self.chipper_pulse_width_input.value()

        # Send kick, chip, autokick, or autochip primitive
        power_control = protos.PowerControl()

        if command == ChickerCommandMode.KICK:
            power_control.chicker.kick_speed_m_per_s = kick_power
        elif command == ChickerCommandMode.CHIP:
            power_control.chicker.chip_distance_meters = chip_dist
        elif command == ChickerCommandMode.AUTOKICK:
            power_control.chicker.auto_chip_or_kick.autokick_speed_m_per_s = kick_power
        elif command == ChickerCommandMode.AUTOCHIP:
            power_control.chicker.auto_chip_or_kick.autochip_distance_meters = chip_dist
        elif command == ChickerCommandMode.KICK_PULSE_WIDTH:
            power_control.chicker.kick_pulse_width = kick_pulse_width
        elif command == ChickerCommandMode.CHIP_PULSE_WIDTH:
            power_control.chicker.chip_pulse_width = chip_pulse_width
        elif command == ChickerCommandMode.AUTOKICK_PULSE_WIDTH:
            power_control.chicker.auto_chip_or_kick.autokick_pulse_width = (
                kick_pulse_width
            )
        elif command == ChickerCommandMode.AUTOCHIP_PULSE_WIDTH:
            power_control.chicker.auto_chip_or_kick.autochip_pulse_width = (
                chip_pulse_width
            )

        self.proto_unix_io.send_proto(protos.PowerControl, power_control)

        if (
            command == ChickerCommandMode.KICK
            or command == ChickerCommandMode.CHIP
            or command == ChickerCommandMode.KICK_PULSE_WIDTH
            or command == ChickerCommandMode.CHIP_PULSE_WIDTH
        ):
            # We need to send an empty message to the PowerControl proto buffer to prevent the
            # spamming of kick/chip commands. This is because if no new messages are received in the
            # buffer, the last sent message will be repeatedly resent to the robot, which we don't
            # want for kick/chip.
            power_control = protos.PowerControl()

            self.proto_unix_io.send_proto(protos.PowerControl, power_control, True)

    def __set_controls_enabled(self, enabled: bool) -> None:
        """Enable or disable the sliders, number inputs, and mode buttons

        :param enabled: True to enable the controls, False to disable them
        """
        for widget in (
            self.kick_power_slider,
            self.kick_power_input,
            self.chip_distance_slider,
            self.chip_distance_input,
            self.kicker_pulse_width_slider,
            self.kicker_pulse_width_input,
            self.chipper_pulse_width_slider,
            self.chipper_pulse_width_input,
            self.no_auto_button,
            self.auto_kick_button,
            self.auto_chip_button,
            self.meters_per_second_button,
            self.pulse_width_button,
        ):
            widget.setEnabled(enabled)

    def enable(self) -> None:
        """Enable all sliders and buttons in the ChickerWidget"""
        if self.enabled:
            return

        self.enabled = True

        self.__set_controls_enabled(True)
        self.__update_kick_chip_buttons_accessibility()

    def disable(self) -> None:
        """Disable all sliders and buttons in the ChickerWidget"""
        if not self.enabled:
            return

        self.enabled = False

        self.__set_controls_enabled(False)
        common_widgets.disable_button(self.kick_button)
        common_widgets.disable_button(self.chip_button)

    def override_values(self, kick_power: int, chip_distance: float) -> None:
        """Set the widget's sliders and number inputs to match the given values.

        :param kick_power: the value to set the kick power to
        :param chip_distance: the value to set the chip distance to
        """
        self.kick_power_input.setValue(kick_power)
        self.chip_distance_input.setValue(chip_distance)

    def refresh(self) -> None:
        """Send out autokick/autochip commands if enabled"""
        if self.meters_per_second_button.isChecked():
            if self.auto_kick_button.isChecked():
                self.send_command(ChickerCommandMode.AUTOKICK)
            elif self.auto_chip_button.isChecked():
                self.send_command(ChickerCommandMode.AUTOCHIP)
        elif self.pulse_width_button.isChecked():
            if self.auto_kick_button.isChecked():
                self.send_command(ChickerCommandMode.AUTOKICK_PULSE_WIDTH)
            elif self.auto_chip_button.isChecked():
                self.send_command(ChickerCommandMode.AUTOCHIP_PULSE_WIDTH)

    def __update_kick_chip_buttons_accessibility(self) -> None:
        """Enable or disable the kick/chip buttons depending on whether autokick/autochip is on"""
        if (
            self.enabled
            and not self.kick_chip_locked
            and self.no_auto_button.isChecked()
        ):
            common_widgets.enable_button(self.kick_button)
            common_widgets.enable_button(self.chip_button)
        else:
            common_widgets.disable_button(self.kick_button)
            common_widgets.disable_button(self.chip_button)
