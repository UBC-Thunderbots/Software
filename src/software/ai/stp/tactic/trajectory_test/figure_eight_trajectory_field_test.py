import proto.import_all_protos as protos
import pytest
import software.python_bindings as tbots_cpp
from proto.message_translation.tbots_protobuf import create_world_state
from software.gameplay_tests.util import pytest_main


@pytest.mark.parametrize("radius", [0.5, 1.0])
@pytest.mark.parametrize(
    "orientation_mode",
    [
        protos.FigureEightTrajectory.OrientationMode.FIXED_ORIENTATION,
        protos.FigureEightTrajectory.OrientationMode.FACE_DRIVING_DIRECTION,
    ],
)
def test_figure_eight_trajectory(radius, orientation_mode, gameplay_test_runner):
    """The robot traces a figure eight test trajectory."""
    robot_id = 0
    center = tbots_cpp.Point(0, 0)

    def setup():
        gameplay_test_runner.set_world_state(
            create_world_state(
                blue_robot_locations=[tbots_cpp.Point(radius, 0)],
                yellow_robot_locations=[],
                ball_location=tbots_cpp.Point(3, 3),
                ball_velocity=tbots_cpp.Vector(0, 0),
            )
        )

        tactic = protos.FigureEightTrajectoryTactic(
            center=tbots_cpp.createPointProto(center),
            radius_meters=radius,
            orientation_mode=orientation_mode,
        )
        gameplay_test_runner.set_tactics(blue_tactics={robot_id: tactic})

    gameplay_test_runner.run_test(setup=setup, test_timeout_s=10)


if __name__ == "__main__":
    pytest_main(__file__)
