#include "software/ai/stp/tactic/pivot_kick/pivot_kick_fsm.h"

#include "software/ai/stp/tactic/move_primitive.h"
#include "software/constants.h"

PivotKickFSM::PivotKickFSM(std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr)
    : TacticFSM<PivotKickFSM>(ai_config_ptr)
{
}

void PivotKickFSM::getPossessionAndPivot(
    const Update& event, boost::sml::back::process<DribbleFSM::Update> processEvent)
{
    DribbleFSM::ControlParams control_params{
        .dribble_destination       = event.control_params.kick_origin,
        .final_dribble_orientation = event.control_params.kick_direction,
        .allow_excessive_dribbling = false};

    processEvent(DribbleFSM::Update(control_params, event.common));
}

void PivotKickFSM::kickBall(const Update& event)
{
    event.common.set_primitive(std::make_unique<MovePrimitive>(
        event.common.robot, event.control_params.kick_origin,
        event.control_params.kick_direction,
        TbotsProto::MaxAllowedSpeedMode::PHYSICAL_LIMIT,
        TbotsProto::ObstacleAvoidanceMode::AGGRESSIVE, TbotsProto::DribblerMode::OFF,
        TbotsProto::BallCollisionType::ALLOW, event.control_params.auto_chip_or_kick));
}

bool PivotKickFSM::ballKicked(const Update& event)
{
    if (event.control_params.auto_chip_or_kick.auto_chip_kick_mode ==
        AutoChipOrKickMode::AUTOKICK)
    {
        return event.common.world_ptr->ball().hasBallBeenKicked(
            event.control_params.kick_direction);
    }
    else
    {
        // check for separation for chipping since kick angle is not reliable
        return !event.common.robot.isNearDribbler(
            event.common.world_ptr->ball().position(), ROBOT_MAX_RADIUS_METERS);
    }
}

bool PivotKickFSM::hasPossession(const Update& event)
{
    return event.common.robot.isNearDribbler(
        event.common.world_ptr->ball().position(),
        BALL_TO_FRONT_OF_ROBOT_DISTANCE_WHEN_DRIBBLING +
            CHICKER_TRAVEL_DISTANCE_TOLERANCE_METERS);
}

bool PivotKickFSM::alignedToKick(const Update& event)
{
    return compareAngles(
        event.common.robot.orientation(), event.control_params.kick_direction,
        Angle::fromDegrees(ai_config_ptr->dribble_tactic_config()
                               .final_destination_close_threshold_deg()));
}

bool PivotKickFSM::shouldRecover(const Update& event)
{
    return !ballKicked(event) && (!hasPossession(event) || !alignedToKick(event));
}

bool PivotKickFSM::canKick(const Update& event)
{
    return !ballKicked(event) && hasPossession(event) && alignedToKick(event);
}
