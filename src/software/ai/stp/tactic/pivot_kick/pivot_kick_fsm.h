#pragma once

#include "software/ai/stp/tactic/dribble/dribble_fsm.h"
#include "software/ai/stp/tactic/move/move_fsm.h"
#include "software/ai/stp/tactic/tactic_base.hpp"
#include "software/geom/point.h"
#include "software/logger/logger.h"

/**
 * Finite State Machine class for Pivot Kick
 */
struct PivotKickFSM : TacticFSM<PivotKickFSM>
{
    using Update = TacticFSM<PivotKickFSM>::Update;
    class KickState;
    class StartState;

    struct ControlParams
    {
        // The location where the kick will be taken from
        Point kick_origin;
        // The direction the Robot will kick in
        Angle kick_direction;
        // How the robot will chip or kick the ball
        AutoChipOrKick auto_chip_or_kick;
    };

    /**
     * Constructor for PivotKickFSM
     *
     * @param ai_config_ptr shared pointer to ai_config
     */
    explicit PivotKickFSM(std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr);

    /**
     * Action that updates the DribbleFSM to get possession of the ball and pivot
     *
     * @param event PivotKickFSM::Update event
     * @param processEvent processes the GetBehindBallFSM::Update
     */
    void getPossessionAndPivot(
        const Update& event, boost::sml::back::process<DribbleFSM::Update> processEvent);

    /**
     * Action that kicks the ball
     *
     * @param event PivotKickFSM::Update event
     */
    void kickBall(const Update& event);

    /**
     * Guard that checks if the ball has been kicked
     *
     * @param event PivotKickFSM::Update event
     *
     * @return if the ball has been kicked
     */
    bool ballKicked(const Update& event);

    /**
     * Guard that checks if the robot still has possession of the ball
     *
     * @param event PivotKickFSM::Update event
     *
     * @return if the robot has possession of the ball
     */
    bool hasPossession(const Update& event);

    /**
     * Guard that checks if the robot is aligned to kick the ball in the kick direction
     *
     * @param event PivotKickFSM::Update event
     *
     * @return if the robot is aligned to kick
     */
    bool alignedToKick(const Update& event);

    /**
     * Guard that checks if the robot should go back to dribbling to regain possession
     * and alignment with the ball
     *
     * @param event PivotKickFSM::Update event
     *
     * @return if the robot should re-enter the dribble FSM
     */
    bool shouldRecover(const Update& event);

    /**
     * Guard that checks if the robot can kick the ball
     *
     * @param event PivotKickFSM::Update event
     *
     * @return if the robot has possession, is aligned, and has not kicked the ball
     */
    bool canKick(const Update& event);

    auto operator()()
    {
        using namespace boost::sml;

        DEFINE_SML_STATE(StartState)
        DEFINE_SML_STATE(KickState)
        DEFINE_SML_STATE(DribbleFSM)
        DEFINE_SML_EVENT(Update)

        DEFINE_SML_GUARD(ballKicked)
        DEFINE_SML_GUARD(shouldRecover)
        DEFINE_SML_GUARD(canKick)
        DEFINE_SML_SUB_FSM_UPDATE_ACTION(getPossessionAndPivot, DribbleFSM)
        DEFINE_SML_ACTION(kickBall)

        return make_transition_table(
            // src_state + event [guard] / action = dest_state
            *StartState_S + Update_E / getPossessionAndPivot_A = DribbleFSM_S,
            DribbleFSM_S + Update_E / getPossessionAndPivot_A, DribbleFSM_S = KickState_S,
            KickState_S + Update_E[ballKicked_G] / SET_STOP_PRIMITIVE_ACTION = X,
            KickState_S + Update_E[shouldRecover_G] / getPossessionAndPivot_A =
                DribbleFSM_S,
            KickState_S + Update_E[canKick_G] / kickBall_A,
            X + Update_E / SET_STOP_PRIMITIVE_ACTION = X);
    }
};
