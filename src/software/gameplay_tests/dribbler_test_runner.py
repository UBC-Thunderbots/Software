# util must be imported first, since it preloads the Qt libs before any Qt
# binding is imported
# ruff: noqa: E402
from software.gameplay_tests.util import load_command_line_arguments

import math
import os
import queue
import threading
import time

import proto.import_all_protos as protos
import pytest
import software.python_bindings as tbots_cpp
from software.gameplay_tests.csv_logger import CsvLogger
from software.gameplay_tests.plotjuggler_sender import PlotJugglerSender
from software.logger.logger import create_logger
from software.py_constants import (
    MAX_ROBOT_IDS_PER_SIDE,
    SSL_VISION_ADDRESS,
    SSL_VISION_PORT,
    getRobotMulticastChannel,
)
from software.thunderscope.constants import EstopMode, IndividualRobotMode
from software.thunderscope.estop_helpers import get_estop_config
from software.thunderscope.proto_unix_io import ProtoUnixIO
from software.thunderscope.robot_communication import RobotCommunication
from software.thunderscope.thread_safe_buffer import ThreadSafeBuffer
from software.thunderscope.thunderscope import Thunderscope
from software.thunderscope.thunderscope_config import (
    configure_open_loop_field_test_view,
)
from software.thunderscope.wifi_communication_manager import WifiCommunicationManager

logger = create_logger(__name__)

ROBOT_STATUS_SURVEY_TIMEOUT_S = 5.0
ROBOT_STATUS_BUFFER_SIZE = 1000
# Time to let RobotCommunication flush the queued stop primitives before teardown
STOP_FLUSH_DELAY_S = 0.5
MOTOR_CONTROL_RESEND_PERIOD_S = 0.05
# Every camera sends its own frames and the buffer drops new ones once it's full,
# so this has to fit all the frames that arrive between two steps
SSL_WRAPPER_BUFFER_SIZE = 100
VISION_POSE_TIMEOUT_S = 2.0
CSV_DIRECTORY = os.path.expanduser("~/Documents/dribbling_robot_testing")
# Prefix of the values sent to PlotJuggler, not used in the CSV column names
PATH_TRACKING_PREFIX = "open_loop/"
# In m, m/s, rad and rad/s. Positions and velocities are in the field's frame,
# except for the ones named local, which are relative to the robot
PATH_TRACKING_FIELDS = [
    "expected_x",
    "expected_y",
    "expected_orientation",
    "expected_velocity_x",
    "expected_velocity_y",
    "expected_speed",
    "expected_w",
    "vision_x",
    "vision_y",
    "vision_orientation",
    "vision_velocity_x",
    "vision_velocity_y",
    "vision_speed",
    "vision_w",
    # What the robot was told to do. x is forward and y is to its left
    "commanded_local_velocity_x",
    "commanded_local_velocity_y",
    "commanded_speed",
    "commanded_w",
    # What the robot's own motors measured. If this matches the command but vision
    # is slower, the wheels are slipping
    "motor_local_velocity_x",
    "motor_local_velocity_y",
    "motor_speed",
    "motor_w",
    # Where vision sees the ball, blank whenever vision can't see it
    "ball_x",
    "ball_y",
    # The ball relative to the robot: x is in front of it, y is to its left
    "ball_local_x",
    "ball_local_y",
    # 1 if vision saw the ball since the last row, 0 if not (e.g. it's occluded)
    "ball_visible",
    # 1 if the robot's breakbeam detects the ball in the dribbler, else 0
    "breakbeam_tripped",
    "commanded_dribbler_rpm",
    # The speed the robot is currently ramping the dribbler to. This is not a
    # measurement: MotorService reports its target instead of the measured speed
    "robot_target_dribbler_rpm",
]
# Columns describing the run, which are only in the CSV and not in PlotJuggler
CSV_LABEL_FIELDS = ["test", "phase"]

ROBOT_CONSTANTS = tbots_cpp.createRobotConstants()
# Direction each wheel drives in, in the robot's local frame, matching the
# wheel angles in EuclideanToWheel (front right, front left, back left, back right)
_FRONT_WHEEL_ANGLE_RAD = math.radians(ROBOT_CONSTANTS.front_wheel_angle_deg)
_BACK_WHEEL_ANGLE_RAD = math.radians(ROBOT_CONSTANTS.back_wheel_angle_deg)
WHEEL_DIRECTION_ANGLES_RAD = [
    -(math.pi - _FRONT_WHEEL_ANGLE_RAD),
    -_FRONT_WHEEL_ANGLE_RAD,
    _BACK_WHEEL_ANGLE_RAD,
    math.pi - _BACK_WHEEL_ANGLE_RAD,
]


def max_wheel_speed(local_velocity):
    """Get the fastest any wheel spins for a local-frame velocity

    :param local_velocity: (x_m_per_s, y_m_per_s, w_rad_per_s) in the robot's local frame
    :return: the largest absolute wheel speed in m/s
    """
    x, y, w = local_velocity
    return max(
        abs(-(math.cos(b) * x + math.sin(b) * y) + w * ROBOT_CONSTANTS.fr_distance_meters)
        for b in WHEEL_DIRECTION_ANGLES_RAD
    )


def ramp_local_velocity(current, target, dt):
    """Step a local-frame velocity towards a target the way the robot does, so
    the expected path accelerates like the robot is told to.

    Mirrors EuclideanToWheel::rampWheelVelocity: the change in velocity is scaled
    down so no wheel accelerates faster than motor_max_acceleration_m_per_s_2, and
    then so no wheel spins faster than robot_max_speed_m_per_s.

    :param current: (x_m_per_s, y_m_per_s, w_rad_per_s) the velocity last step
    :param target: (x_m_per_s, y_m_per_s, w_rad_per_s) the commanded velocity
    :param dt: seconds since the last step
    :return: (x_m_per_s, y_m_per_s, w_rad_per_s) the velocity this step
    """
    delta = tuple(t - c for t, c in zip(target, current))
    max_wheel_delta = max_wheel_speed(delta)
    allowed_wheel_delta = ROBOT_CONSTANTS.motor_max_acceleration_m_per_s_2 * dt
    velocity = target
    if max_wheel_delta > allowed_wheel_delta:
        scale = allowed_wheel_delta / max_wheel_delta
        velocity = tuple(c + d * scale for c, d in zip(current, delta))

    wheel_speed = max_wheel_speed(velocity)
    if wheel_speed > ROBOT_CONSTANTS.robot_max_speed_m_per_s:
        scale = ROBOT_CONSTANTS.robot_max_speed_m_per_s / wheel_speed
        velocity = tuple(v * scale for v in velocity)
    return velocity


class DribblerTestRunner:
    """Run a field test that drives one robot with its dribbler on, without
    FullSystem, and records how the robot and the ball move.

    The robot is put into MANUAL mode and commanded with MotorControl protos, the
    same path Thunderscope's Robot Diagnostics uses. Commanded velocities are in
    the robot's local frame. The robot and ball positions come straight from SSL
    vision, and the breakbeam and motor speeds from the robot's RobotStatus.
    """

    def __init__(
        self,
        thunderscope,
        rerun_test_widget,
        proto_unix_io,
        robot_communication,
        friendly_colour_yellow=False,
        interface=None,
        vision_robot_id=None,
        csv_name=None,
    ):
        """Initialize the DribblerTestRunner

        :param thunderscope: The Thunderscope to use
        :param rerun_test_widget: The RerunTestWidget used to rerun the test
        :param proto_unix_io: The proto unix io the robots communicate over
        :param robot_communication: The robot communication instance
        :param friendly_colour_yellow: True if the friendly team is yellow, else blue
        :param interface: The network interface used to send data to PlotJuggler
        :param vision_robot_id: The id vision sees the tracked robot as, if it
            differs from the robot's own id. None to use the robot's id
        :param csv_name: The name of the CSV file in CSV_DIRECTORY to also log the
            values sent to PlotJuggler to. None to not log to a CSV
        """
        self.thunderscope = thunderscope
        self.friendly_colour_yellow = friendly_colour_yellow
        self.vision_robot_id = vision_robot_id
        self.plotjuggler_sender = PlotJugglerSender(interface)
        self.csv_logger = None
        if csv_name:
            if not csv_name.endswith(".csv"):
                csv_name += ".csv"
            csv_path = os.path.join(CSV_DIRECTORY, csv_name)
            self.csv_logger = CsvLogger(
                csv_path, CSV_LABEL_FIELDS + PATH_TRACKING_FIELDS
            )
            logger.info(f"logging path tracking to {csv_path}")
        self.ssl_wrapper_buffer = ThreadSafeBuffer(
            SSL_WRAPPER_BUFFER_SIZE, protos.SSL_WrapperPacket
        )
        proto_unix_io.register_observer(
            protos.SSL_WrapperPacket, self.ssl_wrapper_buffer
        )
        self.tracked_robot_id = None
        self.initial_pose = None
        self.test_description = ""
        self.__reset_measurements()
        self.rerun_test_widget = rerun_test_widget
        self.proto_unix_io = proto_unix_io
        self.robot_communication = robot_communication
        self.last_exception = None

        self.test_fn = None
        self.test_thread = None
        self.rerun_test_widget.rerun_requested.connect(self.__start_test_thread)

        self.robot_status_buffer = ThreadSafeBuffer(
            ROBOT_STATUS_BUFFER_SIZE, protos.RobotStatus
        )
        self.proto_unix_io.register_observer(
            protos.RobotStatus, self.robot_status_buffer
        )

        logger.info("determining connected robots from RobotStatus")
        self.connected_robot_ids = set()
        survey_end_time = time.time() + ROBOT_STATUS_SURVEY_TIMEOUT_S
        while time.time() < survey_end_time:
            try:
                robot_status = self.robot_status_buffer.get(
                    block=True, timeout=0.1, return_cached=False
                )
                self.connected_robot_ids.add(robot_status.robot_id)
            except queue.Empty:
                continue

        if len(self.connected_robot_ids) == 0:
            raise Exception("no robots sent a RobotStatus within timeout")
        logger.info(f"connected robot ids {sorted(self.connected_robot_ids)}")

        self.controlled_robot_ids = set()

    def wait_for_estop_play(self):
        """Blocks until the estop is in the PLAY state"""
        if self.robot_communication.estop_is_playing:
            return

        logger.info("\x1b[33m" + "Waiting for Estop to be in PLAY state..." + "\x1b[0m")
        while not self.robot_communication.estop_is_playing:
            time.sleep(0.1)
        logger.info(
            "\x1b[32m" + "Estop is in PLAY state. Proceeding with test." + "\x1b[0m"
        )

    def __reset_measurements(self):
        """Forget everything measured so far, so a rerun starts fresh"""
        # Latest robot pose: (t_capture_s, x_m, y_m, orientation_rad), and the
        # latest ball position: (x_m, y_m). None until vision sees them
        self.vision_sample = None
        self.prev_vision_sample = None
        self.ball_position = None
        # When each of these last arrived, by this computer's clock
        self.robot_seen_time = 0.0
        self.ball_seen_time = 0.0
        self.robot_status_time = 0.0
        self.robot_status = None
        # Where the robot should be given its commands: (x_m, y_m, orientation_rad)
        self.expected_pose = (0.0, 0.0, 0.0)
        self.expected_local_velocity = (0.0, 0.0, 0.0)
        # The part of the test being run, and the breakbeam readings in each part
        self.phase = ""
        self.breakbeam_readings = {}

    def __update_vision(self):
        """Update the robot pose and ball position from every vision frame that
        arrived since the last update. All frames are used, since the robot and
        the ball may be seen by different cameras.
        """
        while True:
            wrapper = self.ssl_wrapper_buffer.get(block=False, return_cached=False)
            if wrapper is None:
                return
            if not wrapper.HasField("detection"):
                continue
            detection = wrapper.detection

            robots = (
                detection.robots_yellow
                if self.friendly_colour_yellow
                else detection.robots_blue
            )
            for robot in robots:
                if robot.robot_id == self.tracked_robot_id and (
                    self.vision_sample is None
                    or detection.t_capture > self.vision_sample[0]
                ):
                    self.vision_sample = (
                        detection.t_capture,
                        robot.x / 1000.0,
                        robot.y / 1000.0,
                        robot.orientation,
                    )
                    self.robot_seen_time = time.time()

            # If several balls are seen, follow the one being tracked already, or
            # start with the one closest to the robot
            reference = self.ball_position or (
                self.vision_sample[1:3] if self.vision_sample else None
            )
            if detection.balls and reference is not None:
                self.ball_position = min(
                    ((ball.x / 1000.0, ball.y / 1000.0) for ball in detection.balls),
                    key=lambda position: math.dist(position, reference),
                )
                self.ball_seen_time = time.time()

    def __update_robot_status(self):
        """Update the latest RobotStatus of the controlled robot"""
        robot_statuses = self.__drain_robot_statuses()
        if robot_statuses:
            self.robot_status = robot_statuses[-1]
            self.robot_status_time = time.time()

    @property
    def breakbeam_tripped(self):
        """True if the robot's breakbeam detects the ball in the dribbler"""
        return (
            self.robot_status is not None
            and self.robot_status.power_status.breakbeam_tripped
        )

    @property
    def ball_local_position(self):
        """The ball's last seen position relative to the robot, as
        (metres in front, metres to the left), or None if either wasn't seen yet
        """
        if self.vision_sample is None or self.ball_position is None:
            return None
        _, x, y, orientation = self.vision_sample
        dx = self.ball_position[0] - x
        dy = self.ball_position[1] - y
        return (
            dx * math.cos(orientation) + dy * math.sin(orientation),
            -dx * math.sin(orientation) + dy * math.cos(orientation),
        )

    def start_tracking(self, robot_id, test_description):
        """Start a new run: record the robot's current vision pose as the start of
        the expected path. From now on step() sends what the robot and ball are
        doing to PlotJuggler and the CSV.

        :param robot_id: the robot to track
        :param test_description: the test and its settings, to label CSV rows with
        """
        # Vision may see the robot under a different id than it reports itself as
        self.tracked_robot_id = (
            robot_id if self.vision_robot_id is None else self.vision_robot_id
        )
        self.test_description = test_description

        # Throw out anything that was queued up from before this run
        self.__update_vision()
        self.__drain_robot_statuses()
        self.__reset_measurements()

        deadline = time.time() + VISION_POSE_TIMEOUT_S
        while time.time() < deadline and (
            self.vision_sample is None or self.ball_position is None
        ):
            time.sleep(0.05)
            self.__update_vision()
        self.__update_robot_status()

        if self.vision_sample is None:
            # Still send the expected path so it can be plotted, just from the
            # origin instead of where the robot actually started
            logger.warning(
                f"no vision pose for robot {self.tracked_robot_id}, "
                "sending the expected path from the origin"
            )
        else:
            self.expected_pose = self.vision_sample[1:]
        if self.ball_position is None:
            logger.warning("vision does not see a ball")
        logger.info(f"tracking path from initial pose {self.expected_pose}")
        if self.csv_logger is not None:
            self.csv_logger.start_run()

    def __update_expected_pose(self, local_velocity, dt):
        """Advance the expected pose by one step

        :param local_velocity: commanded (x_m_per_s, y_m_per_s, w_rad_per_s)
        :param dt: seconds the command has been applied for
        """
        prev_velocity = self.expected_local_velocity
        self.expected_local_velocity = ramp_local_velocity(
            prev_velocity, local_velocity, dt
        )
        # Integrate the average over the step, since the velocity ramps linearly
        v_x, v_y, w = (
            (prev + new) / 2
            for prev, new in zip(prev_velocity, self.expected_local_velocity)
        )
        x, y, orientation = self.expected_pose
        # The heading halfway through the step
        theta = orientation + w * dt / 2
        self.expected_pose = (
            x + (v_x * math.cos(theta) - v_y * math.sin(theta)) * dt,
            y + (v_x * math.sin(theta) + v_y * math.cos(theta)) * dt,
            math.remainder(orientation + w * dt, 2 * math.pi),
        )

    def __log_step(self, step_start_time, local_velocity, dribbler_speed_rpm):
        """Send what the robot and ball did this step to PlotJuggler and the CSV

        :param step_start_time: when this step started
        :param local_velocity: commanded (x_m_per_s, y_m_per_s, w_rad_per_s)
        :param dribbler_speed_rpm: the commanded dribbler speed
        """
        expected_x, expected_y, expected_orientation = self.expected_pose
        local_v_x, local_v_y, expected_w = self.expected_local_velocity
        cos, sin = math.cos(expected_orientation), math.sin(expected_orientation)
        values = {
            "expected_x": expected_x,
            "expected_y": expected_y,
            "expected_orientation": expected_orientation,
            "expected_velocity_x": local_v_x * cos - local_v_y * sin,
            "expected_velocity_y": local_v_x * sin + local_v_y * cos,
            "expected_speed": math.hypot(local_v_x, local_v_y),
            "expected_w": expected_w,
            "commanded_local_velocity_x": local_velocity[0],
            "commanded_local_velocity_y": local_velocity[1],
            "commanded_speed": math.hypot(*local_velocity[:2]),
            "commanded_w": local_velocity[2],
            "commanded_dribbler_rpm": dribbler_speed_rpm,
        }

        if self.vision_sample is not None and self.robot_seen_time >= step_start_time:
            t_capture, x, y, orientation = self.vision_sample
            values["vision_x"] = x
            values["vision_y"] = y
            values["vision_orientation"] = orientation
            # Differentiate over vision's capture times, since the frames don't
            # line up with this loop's period
            if self.prev_vision_sample is not None:
                prev_t_capture, prev_x, prev_y, prev_orientation = (
                    self.prev_vision_sample
                )
                vision_dt = t_capture - prev_t_capture
                if vision_dt > 0:
                    d_orientation = math.remainder(
                        orientation - prev_orientation, 2 * math.pi
                    )
                    velocity_x = (x - prev_x) / vision_dt
                    velocity_y = (y - prev_y) / vision_dt
                    values["vision_velocity_x"] = velocity_x
                    values["vision_velocity_y"] = velocity_y
                    values["vision_speed"] = math.hypot(velocity_x, velocity_y)
                    values["vision_w"] = d_orientation / vision_dt
            self.prev_vision_sample = self.vision_sample

        ball_visible = (
            self.ball_position is not None and self.ball_seen_time >= step_start_time
        )
        values["ball_visible"] = int(ball_visible)
        if ball_visible:
            values["ball_x"], values["ball_y"] = self.ball_position
            if self.ball_local_position is not None:
                values["ball_local_x"], values["ball_local_y"] = (
                    self.ball_local_position
                )

        if self.robot_status is not None:
            values["breakbeam_tripped"] = int(self.breakbeam_tripped)
            motor_status = self.robot_status.motor_status
            values["robot_target_dribbler_rpm"] = motor_status.dribbler.dribbler_rpm
            motor_v_x = motor_status.local_velocity.x_component_meters
            motor_v_y = motor_status.local_velocity.y_component_meters
            values["motor_local_velocity_x"] = motor_v_x
            values["motor_local_velocity_y"] = motor_v_y
            values["motor_speed"] = math.hypot(motor_v_x, motor_v_y)
            values["motor_w"] = motor_status.angular_velocity.radians_per_second

        self.plotjuggler_sender.send(
            {PATH_TRACKING_PREFIX + name: value for name, value in values.items()}
        )
        if self.csv_logger is not None:
            self.csv_logger.log(
                {"test": self.test_description, "phase": self.phase, **values}
            )

    def set_controlled_robots(self, robot_ids):
        """Choose which robots receive the open-loop commands. All controlled
        robots receive the same command; every other robot is set to NONE.

        :param robot_ids: iterable of robot ids to control
        """
        self.controlled_robot_ids = set(robot_ids)
        for robot_id in range(MAX_ROBOT_IDS_PER_SIDE):
            self.robot_communication.toggle_individual_robot_control_mode(
                robot_id,
                IndividualRobotMode.MANUAL
                if robot_id in self.controlled_robot_ids
                else IndividualRobotMode.NONE,
            )

    def send_velocity(
        self,
        x_m_per_s=0.0,
        y_m_per_s=0.0,
        angular_velocity_rad_per_s=0.0,
        dribbler_speed_rpm=0,
    ):
        """Command a local-frame velocity to the controlled robots. The command
        is held until another one is sent.

        :param x_m_per_s: forward velocity in the robot's local frame
        :param y_m_per_s: leftward velocity in the robot's local frame
        :param angular_velocity_rad_per_s: angular velocity, CCW positive
        :param dribbler_speed_rpm: dribbler speed
        """
        motor_control = protos.MotorControl(dribbler_speed_rpm=dribbler_speed_rpm)
        motor_control.direct_velocity_control.velocity.x_component_meters = x_m_per_s
        motor_control.direct_velocity_control.velocity.y_component_meters = y_m_per_s
        motor_control.direct_velocity_control.angular_velocity.radians_per_second = (
            angular_velocity_rad_per_s
        )
        self.proto_unix_io.send_proto(protos.MotorControl, motor_control)

    def step(
        self,
        x_m_per_s=0.0,
        y_m_per_s=0.0,
        angular_velocity_rad_per_s=0.0,
        dribbler_speed_rpm=0,
    ):
        """Command a local-frame velocity for one short step, then update and log
        what the robot and ball are doing. Call this in a loop to keep driving.

        :param x_m_per_s: forward velocity in the robot's local frame
        :param y_m_per_s: leftward velocity in the robot's local frame
        :param angular_velocity_rad_per_s: angular velocity, CCW positive
        :param dribbler_speed_rpm: dribbler speed, negative pulls the ball in
        """
        # Otherwise the robot would jump straight back to speed on the next PLAY
        if not self.robot_communication.estop_is_playing:
            raise Exception("the estop was pressed, so the test was ended")

        start_time = time.time()
        self.send_velocity(
            x_m_per_s, y_m_per_s, angular_velocity_rad_per_s, dribbler_speed_rpm
        )
        time.sleep(MOTOR_CONTROL_RESEND_PERIOD_S)
        self.__update_vision()
        self.__update_robot_status()
        local_velocity = (x_m_per_s, y_m_per_s, angular_velocity_rad_per_s)
        self.__update_expected_pose(local_velocity, time.time() - start_time)
        self.__log_step(start_time, local_velocity, dribbler_speed_rpm)
        if self.robot_status is not None:
            self.breakbeam_readings.setdefault(self.phase, []).append(
                self.breakbeam_tripped
            )

    def drive(
        self,
        x_m_per_s=0.0,
        y_m_per_s=0.0,
        angular_velocity_rad_per_s=0.0,
        duration_s=1.0,
        dribbler_speed_rpm=0,
    ):
        """Command a local-frame velocity for a fixed duration, then leave it
        commanded (call stop() or drive() again afterwards).

        :param x_m_per_s: forward velocity in the robot's local frame
        :param y_m_per_s: leftward velocity in the robot's local frame
        :param angular_velocity_rad_per_s: angular velocity, CCW positive
        :param duration_s: how long to command this velocity for
        :param dribbler_speed_rpm: dribbler speed, negative pulls the ball in
        """
        end_time = time.time() + duration_s
        while time.time() < end_time:
            self.step(
                x_m_per_s, y_m_per_s, angular_velocity_rad_per_s, dribbler_speed_rpm
            )

    def stop(self, settle_time_s=1.0, dribbler_speed_rpm=0):
        """Stop as fast as the robot can and wait for it to settle.

        An explicit zero velocity is sent, since a MotorControl without a drive
        control leaves the robot's previous wheel targets in place.

        :param settle_time_s: how long to wait after commanding zero velocity
        :param dribbler_speed_rpm: dribbler speed to keep while stopping
        """
        self.drive(duration_s=settle_time_s, dribbler_speed_rpm=dribbler_speed_rpm)

    def run(self, test_fn):
        """Run test_fn in a background thread while Thunderscope runs on the
        main thread. Blocks until the Thunderscope window is closed. The
        controlled robots are stopped once test_fn finishes or fails, and it
        can be rerun from the Rerun Test button.

        The test fails if any run of test_fn failed.

        :param test_fn: function that takes no arguments and runs the test
        """
        self.test_fn = test_fn
        self.__start_test_thread()
        self.thunderscope.show()
        self.test_thread.join()

        if self.last_exception:
            pytest.fail(str(self.last_exception))

    def __start_test_thread(self):
        """Run test_fn in a new background thread, unless a run is in progress"""
        if self.test_thread is not None and self.test_thread.is_alive():
            logger.warning("Test is already running, not rerunning it")
            return

        def __runner():
            try:
                self.test_fn()
            except Exception as e:
                self.last_exception = e
                raise
            finally:
                self.send_velocity()
                self.set_controlled_robots([])
                self.rerun_test_widget.test_running = False
                logger.info(
                    "Test finished, press Rerun Test to run it again "
                    "or close Thunderscope to exit"
                )

        self.rerun_test_widget.test_running = True
        self.test_thread = threading.Thread(target=__runner, daemon=True)
        self.test_thread.start()

    def __drain_robot_statuses(self):
        """Empty the RobotStatus buffer

        :return: the RobotStatuses from controlled robots that were in the buffer
        """
        robot_statuses = []
        while True:
            robot_status = self.robot_status_buffer.get(
                block=False, return_cached=False
            )
            if robot_status is None:
                return robot_statuses
            if robot_status.robot_id in self.controlled_robot_ids:
                robot_statuses.append(robot_status)


@pytest.fixture
def dribbler_test_runner():
    """Runs a dribbler field test: no FullSystem or gamecontroller. The robot is commanded directly over WiFi, gated by the estop.

    :return: yields the runner to the test fixture
    """
    args = load_command_line_arguments()
    proto_unix_io = ProtoUnixIO()

    estop_mode, estop_path = get_estop_config(
        args.keyboard_estop, args.disable_communication
    )

    with (
        WifiCommunicationManager(
            current_proto_unix_io=proto_unix_io,
            multicast_channel=getRobotMulticastChannel(args.channel),
            should_setup_full_system=False,
            interface=args.interface,
        ) as wifi_communication_manager,
        RobotCommunication(
            current_proto_unix_io=proto_unix_io,
            communication_manager=wifi_communication_manager,
            estop_mode=estop_mode,
            estop_path=estop_path,
            estop_baudrate=args.estop_baudrate,
        ) as robot_communication,
    ):
        # Vision is used directly to track the robot and ball, without FullSystem
        ssl_wrapper_listener = None
        vision_interface = args.vision_interface or args.interface
        if vision_interface:
            ssl_wrapper_listener = tbots_cpp.SSLWrapperPacketProtoListener(
                SSL_VISION_ADDRESS,
                SSL_VISION_PORT,
                vision_interface,
                lambda data: proto_unix_io.send_proto(protos.SSL_WrapperPacket, data),
                True,
            )
        else:
            logger.warning(
                "no --vision_interface or --interface given, not listening to SSL vision"
            )

        tscope_config, rerun_test_widget = configure_open_loop_field_test_view(
            proto_unix_io
        )
        tscope = Thunderscope(tscope_config, layout_path=None)

        if estop_mode == EstopMode.KEYBOARD_ESTOP:
            tscope.keyboard_estop_shortcut.activated.connect(
                robot_communication.toggle_keyboard_estop
            )

        runner = DribblerTestRunner(
            thunderscope=tscope,
            rerun_test_widget=rerun_test_widget,
            proto_unix_io=proto_unix_io,
            robot_communication=robot_communication,
            friendly_colour_yellow=args.run_yellow,
            interface=args.interface,
            vision_robot_id=args.vision_robot_id,
            csv_name=args.csv_name,
        )

        yield runner

        # Make sure no robot is left driving on its last command
        runner.set_controlled_robots([])
        time.sleep(STOP_FLUSH_DELAY_S)
        if runner.csv_logger is not None:
            runner.csv_logger.close()
