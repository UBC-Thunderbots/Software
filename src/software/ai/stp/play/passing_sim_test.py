import pytest
import software.python_bindings as tbots_cpp

import proto.import_all_protos as protos
from proto.message_translation.tbots_protobuf import create_world_state
from software.gameplay_tests.util import pytest_main
from software.gameplay_tests.validation.ball_enters_region import (
    BallEventuallyEntersRegion,
    BallEventuallyExitsRegion,
)
from software.gameplay_tests.validation.ball_moves_in_direction import (
    BallMovesForwardInRegions,
)
from software.gameplay_tests.validation.friendly_has_ball_possession import (
    FriendlyEventuallyHasBallPossession,
)
from software.gameplay_tests.validation.friendly_receives_ball_slow import (
    FriendlyAlwaysReceivesBallSlow,
)


def calculate_best_pass(
    ball_initial_position,
    ball_initial_velocity,
    attacker_robot_position,
    receiver_robot_positions,
    enemy_robot_positions,
):
    blue_robot_locations = [attacker_robot_position, *receiver_robot_positions]

    # construct a world object to match the one sent to the test runner
    world = tbots_cpp.World(
        tbots_cpp.Field.createSSLDivisionBField(),
        tbots_cpp.Ball(
            ball_initial_position, ball_initial_velocity, tbots_cpp.Timestamp()
        ),
        tbots_cpp.Team(
            [
                tbots_cpp.Robot(
                    index,
                    location,
                    tbots_cpp.Vector(0.0, 0.0),
                    tbots_cpp.Angle.fromRadians(0),
                    tbots_cpp.Angle(),
                    tbots_cpp.Timestamp(),
                )
                for index, location in enumerate(blue_robot_locations)
            ]
        ),
        tbots_cpp.Team(
            [
                tbots_cpp.Robot(
                    index,
                    location,
                    tbots_cpp.Vector(0.0, 0.0),
                    tbots_cpp.Angle.fromRadians(0),
                    tbots_cpp.Angle(),
                    tbots_cpp.Timestamp(),
                )
                for index, location in enumerate(enemy_robot_positions)
            ]
        ),
    )

    # construct a pass generator with a max receive speed set
    config = protos.PassingConfig()
    config.enemy_proximity_importance = 0.01
    config.enemy_interception_time_multiplier = 5
    config.max_receive_speed_m_per_s = 2.0
    pass_generator = tbots_cpp.PassGenerator(config)

    # generate the best pass on the world 100 times
    # this improves the passes generated over time
    robots_to_ignore = [0]  # Avoid sampling passes around the attacker robot
    for index in range(100):
        best_pass_with_score = pass_generator.getBestPass(world, robots_to_ignore)

    return best_pass_with_score.pass_value


def setup_pass_and_robots(
    ball_initial_position,
    ball_initial_velocity,
    attacker_robot_position,
    receiver_robot_positions,
    friendly_orientations,
    enemy_robot_positions,
    receive_pass,
    gameplay_test_runner,
):
    """Sets up a test involving 1 robot passing the ball
    With any number of friendly and enemy robots on the field
    Can specify if the first friendly robot should receive the pass or not
    :param ball_initial_position: the initial position of the ball
    :param ball_initial_velocity: the initial velocity of the ball
    :param attacker_robot_position: the position of the robot doing the pass
    :param receiver_robot_positions: the positions of the friendly robots
    :param friendly_orientations: the orientations of the friendly robots
    :param enemy_robot_positions: the positions of the enemy robots
    :param receive_pass: whether a friendly robot should try to receive the pass
    :param gameplay_test_runner: the test runner
    """
    blue_robot_locations = [attacker_robot_position, *receiver_robot_positions]

    # Setup the world state
    gameplay_test_runner.set_world_state(
        create_world_state(
            yellow_robot_locations=enemy_robot_positions,
            blue_robot_locations=blue_robot_locations,
            ball_location=ball_initial_position,
            ball_velocity=ball_initial_velocity,
            blue_robot_orientations=friendly_orientations,
        ),
    )

    best_pass = calculate_best_pass(
        ball_initial_position,
        ball_initial_velocity,
        attacker_robot_position,
        receiver_robot_positions,
        enemy_robot_positions,
    )
    kick_vec = best_pass.receiverPoint() - best_pass.passerPoint()

    # Setup the passer's tactic
    # We use KickOrChipTactic since AttackerTactic shoots towards the goal instead if
    # open. KickOrChipTactic just does the kick we want
    blue_tactics = {}
    blue_tactics[0] = protos.KickOrChipTactic(
        kick_or_chip_origin=protos.Point(
            x_meters=best_pass.passerPoint().x(),
            y_meters=best_pass.passerPoint().y(),
        ),
        kick_or_chip_direction=protos.Angle(radians=kick_vec.orientation().toRadians()),
        auto_chip_or_kick=protos.AutoChipOrKick(
            autokick_speed_m_per_s=best_pass.speed(),
        ),
    )

    # if we want a friendly robot to receive the pass
    if receive_pass:
        # arguments for a ReceiverTactic
        receiver_args = {
            "pass": protos.Pass(
                passer_point=protos.Point(
                    x_meters=best_pass.passerPoint().x(),
                    y_meters=best_pass.passerPoint().y(),
                ),
                receiver_point=protos.Point(
                    x_meters=best_pass.receiverPoint().x(),
                    y_meters=best_pass.receiverPoint().y(),
                ),
                pass_speed_m_per_s=best_pass.speed(),
            ),
            "disable_one_touch_shot": True,
        }

        blue_tactics[1] = protos.ReceiverTactic(**receiver_args)

    gameplay_test_runner.set_tactics(blue_tactics=blue_tactics, yellow_tactics=None)


@pytest.mark.parametrize(
    "ball_initial_position,ball_initial_velocity,attacker_robot_position,"
    "receiver_robot_positions,friendly_orientations,enemy_robot_positions",
    [
        # pass between 2 robots close to each other
        (
            tbots_cpp.Point(-0.85, 0),
            tbots_cpp.Vector(0.0, 0.0),
            tbots_cpp.Point(-1.0, 0.0),
            [tbots_cpp.Point(1.0, 0.0)],
            [tbots_cpp.Angle.zero(), tbots_cpp.Angle.half()],
            [],
        ),
        # pass between 2 robots on opposite ends of the field
        (
            tbots_cpp.Point(-3.35, 0.0),
            tbots_cpp.Vector(0.0, 0.0),
            tbots_cpp.Point(-3.5, 0.0),
            [tbots_cpp.Point(3.5, 0.0)],
            [tbots_cpp.Angle.zero(), tbots_cpp.Angle.half()],
            [],
        ),
        # TODO: Make Interception Better
        # https://github.com/UBC-Thunderbots/Software/issues/2984
        # pass between 2 robots above one another (on the y-axis)
        (
            tbots_cpp.Point(0.0, 0.0),
            tbots_cpp.Vector(0.0, 0.0),
            tbots_cpp.Point(0.0, -1.0),
            [tbots_cpp.Point(0.0, 3.0)],
            [tbots_cpp.Angle.zero(), tbots_cpp.Angle.half()],
            [],
        ),
        # pass between 2 robots on opposite ends of the field's diagonal
        (
            tbots_cpp.Point(-3.35, 2.35),
            tbots_cpp.Vector(0.0, 0.0),
            tbots_cpp.Point(-3.5, 2.5),
            [tbots_cpp.Point(3.5, -2.5)],
            [tbots_cpp.Angle.zero(), tbots_cpp.Angle.half()],
            [],
        ),
        # straight pass with an enemy in between the 2 robots
        (
            tbots_cpp.Point(-0.5, 0),
            tbots_cpp.Vector(0.0, 0.0),
            tbots_cpp.Point(-1.0, 0.0),
            [tbots_cpp.Point(1.5, 0.0)],
            [tbots_cpp.Angle.zero(), tbots_cpp.Angle.half()],
            [tbots_cpp.Point(0.5, 0.0)],
        ),
        # pass with a sparse wall of enemy robots in between the 2 robots
        (
            tbots_cpp.Point(-1.7, 0),
            tbots_cpp.Vector(0.0, 0.0),
            tbots_cpp.Point(-2.0, 0.0),
            [tbots_cpp.Point(1.0, 0.0)],
            [tbots_cpp.Angle.zero(), tbots_cpp.Angle.half()],
            [
                tbots_cpp.Point(0.5, 2.0),
                tbots_cpp.Point(0.5, 1.0),
                tbots_cpp.Point(0.5, 0.0),
                tbots_cpp.Point(0.5, -1.0),
                tbots_cpp.Point(0.5, -2.0),
            ],
        ),
    ],
    ids=[
        "short_pass",
        "long_pass",
        "pass_vertically",
        "pass_diagonally",
        "pass_with_enemy_in_between",
        "pass_through_sparse_wall_of_enemies",
    ],
)
def test_passing_receive_speed(
    ball_initial_position,
    ball_initial_velocity,
    attacker_robot_position,
    receiver_robot_positions,
    friendly_orientations,
    enemy_robot_positions,
    gameplay_test_runner,
):
    # Eventually Validation
    eventually_validation_sequence_set = [
        [
            BallEventuallyExitsRegion(
                regions=[tbots_cpp.Circle(ball_initial_position, 0.4)]
            ),
            FriendlyEventuallyHasBallPossession(tolerance=0.05),
        ]
    ]

    # Validate that the ball is always received by the other robot
    # slower than the max receive speed
    always_validation_sequence_set = [
        [FriendlyAlwaysReceivesBallSlow(robot_id=1, max_receive_speed=2.5)],
    ]

    gameplay_test_runner.run_test(
        setup=lambda: setup_pass_and_robots(
            ball_initial_position=ball_initial_position,
            ball_initial_velocity=ball_initial_velocity,
            attacker_robot_position=attacker_robot_position,
            receiver_robot_positions=receiver_robot_positions,
            friendly_orientations=friendly_orientations,
            enemy_robot_positions=enemy_robot_positions,
            gameplay_test_runner=gameplay_test_runner,
            receive_pass=True,
        ),
        eventually_validation_sequence_set=eventually_validation_sequence_set,
        always_validation_sequence_set=always_validation_sequence_set,
        test_timeout_s=10,
    )


@pytest.mark.parametrize(
    "ball_initial_position,ball_initial_velocity,attacker_robot_position,"
    "receiver_robot_positions,friendly_orientations,enemy_robot_positions",
    [
        (
            tbots_cpp.Point(1.7, -2),
            tbots_cpp.Vector(0.0, 0.0),
            tbots_cpp.Point(2.0, -2.0),
            [tbots_cpp.Point(-2.5, 2.0)],
            [tbots_cpp.Angle.half(), tbots_cpp.Angle.zero()],
            [],
        ),
        (
            tbots_cpp.Point(0.3, 0),
            tbots_cpp.Vector(0.0, 0.0),
            tbots_cpp.Point(0.5, 0),
            [tbots_cpp.Point(-0.5, 0)],
            [tbots_cpp.Angle.half(), tbots_cpp.Angle.zero()],
            [],
        ),
        (
            tbots_cpp.Point(0.4, 0),
            tbots_cpp.Vector(0.0, 0.0),
            tbots_cpp.Point(0.6, 0),
            [tbots_cpp.Point(-0.6, 0)],
            [tbots_cpp.Angle.half(), tbots_cpp.Angle.zero()],
            [],
        ),
        (
            tbots_cpp.Point(0.8, 0),
            tbots_cpp.Vector(0.0, 0.0),
            tbots_cpp.Point(1, 0),
            [
                tbots_cpp.Point(-1, 0),
                tbots_cpp.Point(1, 1),
                tbots_cpp.Point(1, -1),
                tbots_cpp.Point(2, 0),
            ],
            [tbots_cpp.Angle.half(), tbots_cpp.Angle.zero()],
            [],
        ),
        (
            tbots_cpp.Point(0.8, 0),
            tbots_cpp.Vector(0.0, 0.0),
            tbots_cpp.Point(1, -0.5),
            [tbots_cpp.Point(2.5, 2.5), tbots_cpp.Point(-1, 0)],
            [tbots_cpp.Angle.half(), tbots_cpp.Angle.zero()],
            [],
        ),
        (
            tbots_cpp.Point(0.4, 0),
            tbots_cpp.Vector(0.0, 0.0),
            tbots_cpp.Point(0.5, 0),
            [tbots_cpp.Point(-1, 0)],
            [tbots_cpp.Angle.half(), tbots_cpp.Angle.zero()],
            [
                tbots_cpp.Point(0.5, 0.5),
                tbots_cpp.Point(0.5, -0.5),
                tbots_cpp.Point(1, 0),
            ],
        ),
    ],
    ids=[
        "long_pass_backwards",
        "short_pass_backwards",
        "almost_short_pass_backwards",
        "4_pass_options_with_1_backwards",
        "2_pass_options_with_closest_one_backwards",
        "backwards_pass_forced_by_surrounding_enemies",
    ],
)
def test_passing_no_backwards_passes(
    ball_initial_position,
    ball_initial_velocity,
    attacker_robot_position,
    receiver_robot_positions,
    friendly_orientations,
    enemy_robot_positions,
    gameplay_test_runner,
):
    def setup():
        setup_pass_and_robots(
            ball_initial_position=ball_initial_position,
            ball_initial_velocity=ball_initial_velocity,
            attacker_robot_position=attacker_robot_position,
            receiver_robot_positions=receiver_robot_positions,
            friendly_orientations=friendly_orientations,
            enemy_robot_positions=enemy_robot_positions,
            receive_pass=True,
            gameplay_test_runner=gameplay_test_runner,
        )

    best_pass = calculate_best_pass(
        ball_initial_position,
        ball_initial_velocity,
        attacker_robot_position,
        receiver_robot_positions,
        enemy_robot_positions,
    )

    field = tbots_cpp.Field.createSSLDivisionBField()

    # Eventually Validation
    eventually_validation_sequence_set = [
        [
            BallEventuallyEntersRegion(
                regions=[tbots_cpp.Circle(best_pass.receiverPoint(), 0.2)]
            )
        ]
    ]

    buffer_x = 0.3
    always_validation_sequence_set = [
        [FriendlyAlwaysReceivesBallSlow(robot_id=1, max_receive_speed=2.5)],
        [
            BallMovesForwardInRegions(
                initial_ball_position=ball_initial_position,
                regions=[
                    tbots_cpp.Rectangle(
                        tbots_cpp.Point(-field.xLength() / 2, field.yLength() / 2),
                        tbots_cpp.Point(0 - buffer_x, -field.yLength() / 2),
                    )
                ],
            )
        ],
    ]

    gameplay_test_runner.run_test(
        setup=setup,
        eventually_validation_sequence_set=eventually_validation_sequence_set,
        always_validation_sequence_set=always_validation_sequence_set,
        test_timeout_s=10,
    )


if __name__ == "__main__":
    pytest_main(__file__)
