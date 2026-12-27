#include "software/ai/stp/tactic/tactic_factory.h"

#include "proto/message_translation/tbots_geometry.h"
#include "proto/message_translation/tbots_protobuf.h"
#include "software/logger/logger.h"

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::Tactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
#define PROTO_CREATE_TACTIC_CASE(ONE_OF_CASE_NAME, ONE_OF_VARIABLE_NAME)                 \
    case TbotsProto::Tactic::k##ONE_OF_CASE_NAME:                                        \
    {                                                                                    \
        return createTactic(tactic_proto.ONE_OF_VARIABLE_NAME(), ai_config_ptr);         \
    }

    switch (tactic_proto.tactic_case())
    {
        PROTO_CREATE_TACTIC_CASE(Attacker, attacker)
        PROTO_CREATE_TACTIC_CASE(CreaseDefender, crease_defender)
        PROTO_CREATE_TACTIC_CASE(Dribble, dribble)
        PROTO_CREATE_TACTIC_CASE(GetBehindBall, get_behind_ball)
        PROTO_CREATE_TACTIC_CASE(Goalie, goalie)
        PROTO_CREATE_TACTIC_CASE(KickOrChip, kick_or_chip)
        PROTO_CREATE_TACTIC_CASE(MoveGoalieToGoalLine, move_goalie_to_goal_line)
        PROTO_CREATE_TACTIC_CASE(Move, move)
        PROTO_CREATE_TACTIC_CASE(PassDefender, pass_defender)
        PROTO_CREATE_TACTIC_CASE(PenaltyKick, penalty_kick)
        PROTO_CREATE_TACTIC_CASE(PivotKick, pivot_kick)
        PROTO_CREATE_TACTIC_CASE(Receiver, receiver)
        PROTO_CREATE_TACTIC_CASE(ShadowEnemy, shadow_enemy)
        PROTO_CREATE_TACTIC_CASE(Halt, halt)
        PROTO_CREATE_TACTIC_CASE(CircleTrajectory, circle_trajectory)
        PROTO_CREATE_TACTIC_CASE(SquareTrajectory, square_trajectory)
        PROTO_CREATE_TACTIC_CASE(FigureEightTrajectory, figure_eight_trajectory)
        case TbotsProto::Tactic::TACTIC_NOT_SET:
        {
            LOG(FATAL) << "Tactic not set";
        }
    }
    LOG(FATAL) << "Tactic not set";
    return std::shared_ptr<Tactic>();
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::AttackerTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<AttackerTactic>(ai_config_ptr);

    if (tactic_proto.has_best_pass_so_far())
    {
        tactic->updateControlParams(createPass(tactic_proto.best_pass_so_far()),
                                    tactic_proto.pass_committed());
    }
    if (tactic_proto.has_chip_target())
    {
        tactic->updateControlParams(createPoint(tactic_proto.chip_target()));
    }

    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::CreaseDefenderTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<CreaseDefenderTactic>(ai_config_ptr);

    tactic->updateControlParams(createPoint(tactic_proto.enemy_threat_origin()),
                                tactic_proto.crease_defender_alignment(),
                                tactic_proto.max_allowed_speed_mode(),
                                tactic_proto.ball_steal_mode());

    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::DribbleTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<DribbleTactic>(ai_config_ptr);
    std::optional<Point> dribble_destination       = std::nullopt;
    std::optional<Angle> final_dribble_orientation = std::nullopt;
    if (tactic_proto.has_dribble_destination())
    {
        dribble_destination = createPoint(tactic_proto.dribble_destination());
    }
    if (tactic_proto.has_final_dribble_orientation())
    {
        final_dribble_orientation = createAngle(tactic_proto.final_dribble_orientation());
    }

    tactic->updateControlParams(dribble_destination, final_dribble_orientation,
                                tactic_proto.allow_excessive_dribbling());
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::GetBehindBallTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<GetBehindBallTactic>(ai_config_ptr);
    tactic->updateControlParams(createPoint(tactic_proto.ball_location()),
                                createAngle(tactic_proto.chick_direction()));
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::GoalieTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<GoalieTactic>(ai_config_ptr);
    tactic->updateMaxSpeedMode(tactic_proto.max_allowed_speed_mode());
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::KickOrChipTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<KickOrChipTactic>(ai_config_ptr);
    tactic->updateControlParams(createPoint(tactic_proto.kick_or_chip_origin()),
                                createAngle(tactic_proto.kick_or_chip_direction()),
                                createAutoChipOrKick(tactic_proto.auto_chip_or_kick()));
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::MoveGoalieToGoalLineTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<MoveGoalieToGoalLineTactic>(ai_config_ptr);
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::MoveTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<MoveTactic>(ai_config_ptr);
    tactic->updateControlParams(
        createPoint(tactic_proto.destination()),
        createAngle(tactic_proto.final_orientation()), tactic_proto.dribbler_mode(),
        tactic_proto.ball_collision_type(),
        createAutoChipOrKick(tactic_proto.auto_chip_or_kick()),
        tactic_proto.max_allowed_speed_mode(), tactic_proto.obstacle_avoidance_mode());
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::PassDefenderTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<PassDefenderTactic>(ai_config_ptr);
    tactic->updateControlParams(createPoint(tactic_proto.position_to_block_from()),
                                tactic_proto.ball_steal_mode());
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::PenaltyKickTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<PenaltyKickTactic>(ai_config_ptr);
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::PivotKickTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<PivotKickTactic>(ai_config_ptr);
    tactic->updateControlParams(createPoint(tactic_proto.kick_origin()),
                                createAngle(tactic_proto.kick_direction()),
                                createAutoChipOrKick(tactic_proto.auto_chip_or_kick()));
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::ReceiverTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic              = std::make_shared<ReceiverTactic>(ai_config_ptr);
    std::optional<Pass> pass = std::nullopt;
    if (tactic_proto.has_pass())
    {
        pass = createPass(tactic_proto.pass());
    }

    tactic->updateControlParams(pass, tactic_proto.disable_one_touch_shot());
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::ShadowEnemyTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<ShadowEnemyTactic>(ai_config_ptr);
    std::optional<EnemyThreat> enemy_threat = std::nullopt;
    if (tactic_proto.has_enemy_threat())
    {
        enemy_threat = createEnemyThreat(tactic_proto.enemy_threat());
    }

    tactic->updateControlParams(enemy_threat, tactic_proto.shadow_distance());
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::HaltTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<HaltTactic>(ai_config_ptr);
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::CircleTrajectoryTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<CircleTrajectoryTactic>(ai_config_ptr);
    tactic->updateControlParams(createPoint(tactic_proto.center()),
                                tactic_proto.radius_meters(),
                                tactic_proto.orientation_mode());
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::SquareTrajectoryTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<SquareTrajectoryTactic>(ai_config_ptr);
    tactic->updateControlParams(createPoint(tactic_proto.center()),
                                tactic_proto.side_length_meters(),
                                tactic_proto.orientation_mode());
    return tactic;
}

std::shared_ptr<Tactic> createTactic(
    const TbotsProto::FigureEightTrajectoryTactic& tactic_proto,
    std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
{
    auto tactic = std::make_shared<FigureEightTrajectoryTactic>(ai_config_ptr);
    tactic->updateControlParams(createPoint(tactic_proto.center()),
                                tactic_proto.radius_meters(),
                                tactic_proto.orientation_mode());
    return tactic;
}

AutoChipOrKick createAutoChipOrKick(
    const TbotsProto::AutoChipOrKick& auto_chip_or_kick_proto)
{
    AutoChipOrKick auto_chip_or_kick = {AutoChipOrKickMode::OFF, 0};
    if (auto_chip_or_kick_proto.has_autochip_distance_meters())
    {
        auto_chip_or_kick = {AutoChipOrKickMode::AUTOCHIP,
                             auto_chip_or_kick_proto.autochip_distance_meters()};
    }
    if (auto_chip_or_kick_proto.has_autokick_speed_m_per_s())
    {
        auto_chip_or_kick = {AutoChipOrKickMode::AUTOKICK,
                             auto_chip_or_kick_proto.autokick_speed_m_per_s()};
    }
    return auto_chip_or_kick;
}

Pass createPass(const TbotsProto::Pass& pass_proto)
{
    return Pass(createPoint(pass_proto.passer_point()),
                createPoint(pass_proto.receiver_point()),
                pass_proto.pass_speed_m_per_s());
}

EnemyThreat createEnemyThreat(const TbotsProto::EnemyThreat& enemy_threat_proto)
{
    std::optional<Angle> best_shot_angle;
    if (enemy_threat_proto.has_best_shot_angle())
    {
        best_shot_angle = createAngle(enemy_threat_proto.best_shot_angle());
    }

    std::optional<Point> best_shot_target;
    if (enemy_threat_proto.has_best_shot_target())
    {
        best_shot_target = createPoint(enemy_threat_proto.best_shot_target());
    }

    return EnemyThreat{Robot(enemy_threat_proto.robot()),
                       enemy_threat_proto.has_ball(),
                       createAngle(enemy_threat_proto.goal_angle()),
                       best_shot_angle,
                       best_shot_target,
                       enemy_threat_proto.num_passes_to_get_possession(),
                       Robot(enemy_threat_proto.passer())};
}
