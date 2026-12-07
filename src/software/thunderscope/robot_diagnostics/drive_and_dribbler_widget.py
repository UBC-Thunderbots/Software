from enum import IntEnum

import software.python_bindings as tbots_cpp
from pyqtgraph.Qt import QtWidgets

import proto.import_all_protos as protos
from software.thunderscope.common import common_widgets
from software.thunderscope.constants import DiagnosticsConstants
from software.thunderscope.proto_unix_io import ProtoUnixIO


class ControlMode(IntEnum):
    """Enum for the 2 drive modes (direct velocity and per-motor)"""

    VELOCITY = 0
    MOTOR = 1


class DriveAndDribblerWidget(QtWidgets.QWidget):
    """This widget provides an interface for controlling our robots'
    drive and dribbler functionalities. Each control has a slider and a
    number input on the same row, so values can either be dragged or typed
    in directly. The values are used to create and send MotorControl
    messages to the robots.
    """

    def __init__(self, proto_unix_io: ProtoUnixIO) -> None:
        """Initialize the DriveAndDribblerWidget

        :param proto_unix_io: ProtoUnixIO to send messages to the robot
        """
        super().__init__()

        self.proto_unix_io = proto_unix_io

        self.constants = tbots_cpp.createRobotConstants()

        self.enabled = True
        self.control_mode = ControlMode.VELOCITY

        layout = QtWidgets.QVBoxLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.__setup_drive_switch_radio())
        layout.addWidget(self.__setup_direct_velocity_widgets())
        layout.addWidget(self.__setup_per_motor_widgets())
        layout.addWidget(self.__setup_dribbler_widgets())
        self.setLayout(layout)
        self.use_direct_velocity.click()

    def enable(self) -> None:
        """Enable all sliders and buttons in the DriveAndDribblerWidget"""
        if self.enabled:
            return

        self.enabled = True
        self.__set_controls_enabled(True)

    def disable(self) -> None:
        """Disable all sliders and buttons in the DriveAndDribblerWidget"""
        if not self.enabled:
            return

        self.enabled = False

        self.__reset_all_sliders()
        self.__set_controls_enabled(False)

    def __set_controls_enabled(self, enabled: bool) -> None:
        """Enable or disable every slider, number input, and reset button

        :param enabled: True to enable the controls, False to disable them
        """
        for widget in (
            self.x_velocity_slider,
            self.x_velocity_input,
            self.y_velocity_slider,
            self.y_velocity_input,
            self.angular_velocity_slider,
            self.angular_velocity_input,
            self.front_left_motor_slider,
            self.front_left_motor_input,
            self.front_right_motor_slider,
            self.front_right_motor_input,
            self.back_left_motor_slider,
            self.back_left_motor_input,
            self.back_right_motor_slider,
            self.back_right_motor_input,
            self.dribbler_speed_rpm_slider,
            self.dribbler_speed_rpm_input,
            self.stop_and_reset_drive,
            self.stop_and_reset_dribbler,
        ):
            widget.setEnabled(enabled)

    def override_values(self, motor_control: protos.MotorControl) -> None:
        """Set the widget's sliders and number inputs to match the given MotorControl

        :param motor_control: the MotorControl values to override the widget's values with
        """
        if motor_control.HasField("direct_velocity_control"):
            self.x_velocity_input.setValue(
                motor_control.direct_velocity_control.velocity.x_component_meters
            )
            self.y_velocity_input.setValue(
                motor_control.direct_velocity_control.velocity.y_component_meters
            )
            self.angular_velocity_input.setValue(
                motor_control.direct_velocity_control.angular_velocity.radians_per_second
            )
        else:
            self.front_left_motor_input.setValue(
                motor_control.direct_per_wheel_control.front_left_wheel_velocity
            )
            self.front_right_motor_input.setValue(
                motor_control.direct_per_wheel_control.front_right_wheel_velocity
            )
            self.back_left_motor_input.setValue(
                motor_control.direct_per_wheel_control.back_left_wheel_velocity
            )
            self.back_right_motor_input.setValue(
                motor_control.direct_per_wheel_control.back_right_wheel_velocity
            )

        self.dribbler_speed_rpm_input.setValue(motor_control.dribbler_speed_rpm)

    def refresh(self) -> None:
        """Refresh the widget and send the MotorControl message with the current values depending on the ControlMode"""
        motor_control = protos.MotorControl()
        motor_control.dribbler_speed_rpm = int(self.dribbler_speed_rpm_input.value())
        if self.control_mode == ControlMode.VELOCITY:
            motor_control.direct_velocity_control.velocity.x_component_meters = (
                self.x_velocity_input.value()
            )
            motor_control.direct_velocity_control.velocity.y_component_meters = (
                self.y_velocity_input.value()
            )
            motor_control.direct_velocity_control.angular_velocity.radians_per_second = self.angular_velocity_input.value()
        else:
            motor_control.direct_per_wheel_control.front_left_wheel_velocity = (
                self.front_left_motor_input.value()
            )
            motor_control.direct_per_wheel_control.front_right_wheel_velocity = (
                self.front_right_motor_input.value()
            )
            motor_control.direct_per_wheel_control.back_left_wheel_velocity = (
                self.back_left_motor_input.value()
            )
            motor_control.direct_per_wheel_control.back_right_wheel_velocity = (
                self.back_right_motor_input.value()
            )

        self.proto_unix_io.send_proto(protos.MotorControl, motor_control)

    def __setup_direct_velocity_widgets(self) -> QtWidgets.QGroupBox:
        """Create a widget to control the direct velocity of the robot's motors

        :returns: a QGroupBox containing sliders and number inputs for controlling the
                  direct velocity of the robot's motors
        """
        (
            self.x_velocity_row,
            self.x_velocity_slider,
            self.x_velocity_input,
        ) = common_widgets.create_slider_with_input(
            "X (m/s)",
            2,
            -self.constants.robot_max_speed_m_per_s,
            self.constants.robot_max_speed_m_per_s,
            0.1,
        )
        (
            self.y_velocity_row,
            self.y_velocity_slider,
            self.y_velocity_input,
        ) = common_widgets.create_slider_with_input(
            "Y (m/s)",
            2,
            -self.constants.robot_max_speed_m_per_s,
            self.constants.robot_max_speed_m_per_s,
            0.1,
        )
        (
            self.angular_velocity_row,
            self.angular_velocity_slider,
            self.angular_velocity_input,
        ) = common_widgets.create_slider_with_input(
            "θ (rad/s)",
            2,
            -self.constants.robot_max_ang_speed_rad_per_s,
            self.constants.robot_max_ang_speed_rad_per_s,
            0.1,
        )

        vbox = QtWidgets.QVBoxLayout()
        vbox.setContentsMargins(0, 4, 0, 0)
        vbox.addWidget(self.x_velocity_row)
        vbox.addWidget(self.y_velocity_row)
        vbox.addWidget(self.angular_velocity_row)

        group_box = QtWidgets.QGroupBox("Velocity Control")
        group_box.setLayout(vbox)
        self.direct_velocity_widget = group_box

        return group_box

    def __setup_per_motor_widgets(self) -> QtWidgets.QGroupBox:
        """:returns: a QGroupBox containing sliders and number inputs for controlling
        individual speed of the robot's motors.
        """
        (
            self.front_left_motor_row,
            self.front_left_motor_slider,
            self.front_left_motor_input,
        ) = common_widgets.create_slider_with_input(
            "Front Left (m/s)",
            2,
            -self.constants.robot_max_speed_m_per_s,
            self.constants.robot_max_speed_m_per_s,
            0.1,
        )
        (
            self.front_right_motor_row,
            self.front_right_motor_slider,
            self.front_right_motor_input,
        ) = common_widgets.create_slider_with_input(
            "Front Right (m/s)",
            2,
            -self.constants.robot_max_speed_m_per_s,
            self.constants.robot_max_speed_m_per_s,
            0.1,
        )
        (
            self.back_left_motor_row,
            self.back_left_motor_slider,
            self.back_left_motor_input,
        ) = common_widgets.create_slider_with_input(
            "Back Left (m/s)",
            2,
            -self.constants.robot_max_speed_m_per_s,
            self.constants.robot_max_speed_m_per_s,
            0.1,
        )
        (
            self.back_right_motor_row,
            self.back_right_motor_slider,
            self.back_right_motor_input,
        ) = common_widgets.create_slider_with_input(
            "Back Right (m/s)",
            2,
            -self.constants.robot_max_speed_m_per_s,
            self.constants.robot_max_speed_m_per_s,
            0.1,
        )

        vbox = QtWidgets.QVBoxLayout()
        vbox.setContentsMargins(0, 4, 0, 0)
        vbox.addWidget(self.front_left_motor_row)
        vbox.addWidget(self.front_right_motor_row)
        vbox.addWidget(self.back_left_motor_row)
        vbox.addWidget(self.back_right_motor_row)

        group_box = QtWidgets.QGroupBox("Per Motor Control")
        group_box.setLayout(vbox)
        self.per_motor_widget = group_box

        return group_box

    def __setup_drive_switch_radio(self) -> QtWidgets.QGroupBox:
        """Create a radio button widget to switch between per-motor and velocity drive modes

        :returns: The group box of the radio button switch.
        """
        group_box = QtWidgets.QGroupBox()
        hbox = QtWidgets.QHBoxLayout()
        hbox.setContentsMargins(0, 0, 0, 0)
        self.connect_options_group = QtWidgets.QButtonGroup()
        radio_button_names = ["Velocity Control", "Per Motor Control"]
        self.connect_options_box, self.connect_options = common_widgets.create_radio(
            radio_button_names, self.connect_options_group
        )
        self.use_direct_velocity = self.connect_options[ControlMode.VELOCITY]
        self.use_per_motor = self.connect_options[ControlMode.MOTOR]
        self.use_direct_velocity.clicked.connect(
            lambda: self.toggle_control_mode(ControlMode.VELOCITY)
        )
        self.use_per_motor.clicked.connect(
            lambda: self.toggle_control_mode(ControlMode.MOTOR)
        )

        self.stop_and_reset_drive = QtWidgets.QPushButton("Stop and Reset")
        self.stop_and_reset_drive.clicked.connect(self.__reset_all_sliders)

        hbox.addWidget(self.connect_options_box, 1)
        hbox.addWidget(self.stop_and_reset_drive)
        group_box.setLayout(hbox)

        return group_box

    def __setup_dribbler_widgets(self) -> QtWidgets.QGroupBox:
        """Create a widget to control the dribbler speed

        :returns: a QGroupBox containing a slider and number input for controlling
                  the robot's dribbler speed
        """
        (
            self.dribbler_speed_rpm_row,
            self.dribbler_speed_rpm_slider,
            self.dribbler_speed_rpm_input,
        ) = common_widgets.create_slider_with_input(
            "RPM",
            0,
            self.constants.indefinite_dribbler_speed_rpm,
            -self.constants.indefinite_dribbler_speed_rpm,
            DiagnosticsConstants.DRIBBLER_RPM_STEPPER,
        )

        self.stop_and_reset_dribbler = QtWidgets.QPushButton("Stop and Reset")
        self.stop_and_reset_dribbler.clicked.connect(self.__reset_dribbler_slider)

        hbox = QtWidgets.QHBoxLayout()
        hbox.setContentsMargins(0, 4, 0, 0)
        hbox.addWidget(self.dribbler_speed_rpm_row, 1)
        hbox.addWidget(self.stop_and_reset_dribbler)

        group_box = QtWidgets.QGroupBox("Dribbler")
        group_box.setLayout(hbox)

        return group_box

    def toggle_control_mode(self, use_control_mode: IntEnum) -> None:
        """Switches between 'Direct Velocity' and 'Per Motor' drive modes.

        :param use_control_mode: ControlMode.VELOCITY or ControlMode.MOTOR, switch to that mode.
        """
        self.control_mode = use_control_mode
        # reset sliders
        self.__reset_motor_sliders()
        self.__reset_direct_sliders()

        motor_control = protos.MotorControl()
        if use_control_mode == ControlMode.VELOCITY:
            # Show the direct velocity widget
            motor_control.ClearField("direct_per_wheel_control")
            self.direct_velocity_widget.setVisible(True)
            self.per_motor_widget.setVisible(False)
        else:
            # Show the per motor widget
            motor_control.ClearField("direct_velocity_control")
            self.direct_velocity_widget.setVisible(False)
            self.per_motor_widget.setVisible(True)
        self.proto_unix_io.send_proto(protos.MotorControl, motor_control)

    def __reset_direct_sliders(self) -> None:
        """Reset the direct velocity sliders back to 0"""
        self.x_velocity_input.setValue(0)
        self.y_velocity_input.setValue(0)
        self.angular_velocity_input.setValue(0)

    def __reset_motor_sliders(self) -> None:
        """Reset per-motor sliders back to 0"""
        self.front_left_motor_input.setValue(0)
        self.front_right_motor_input.setValue(0)
        self.back_left_motor_input.setValue(0)
        self.back_right_motor_input.setValue(0)

    def __reset_dribbler_slider(self) -> None:
        """Reset the dribbler speed slider back to 0"""
        self.dribbler_speed_rpm_input.setValue(0)

    def __reset_all_sliders(self) -> None:
        """Reset all sliders back to 0"""
        self.__reset_direct_sliders()
        self.__reset_motor_sliders()
        self.__reset_dribbler_slider()
