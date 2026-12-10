#pragma once

#include "proto/parameters.pb.h"
#include "shared/constants.h"
#include "software/ai/stp/play/defense/defense_play_base.h"
#include "software/ai/stp/play/play_fsm.hpp"
#include "software/ai/stp/tactic/crease_defender/crease_defender_tactic.h"
#include "software/ai/stp/tactic/pass_defender/pass_defender_tactic.h"
#include "software/ai/stp/tactic/shadow_enemy/shadow_enemy_tactic.h"
#include "software/logger/logger.h"

struct DefensePlayFSM : public DefensePlayFSMBase
{
    class DefenseState;
    class AggressiveDefenseState;
    /**
     * Creates a defense play FSM
     *
     * @param ai_config_ptr shared pointer to ai_config
     */
    explicit DefensePlayFSM(std::shared_ptr<const TbotsProto::AiConfig> ai_config_ptr);


    /**
     * Guard to check whether we should be defending more aggressively
     *
     * @param event the FSM event
     *
     * @return whether we should be defending more aggressively
     */
    bool shouldDefendAggressively(const Update& event);

    /**
     * Gets all enemy threats in order of decreasing threat, keeping the previous
     * primary threat in front while it is still essentially tied with the new leader
     *
     * @param event the FSM event
     *
     * @return the enemy threats in order of decreasing threat
     */
    std::vector<EnemyThreat> getStableEnemyThreats(const Update& event);

    /**
     * Action to identify all immediate enemy threats and assign
     * defenders to block enemy shots and passes
     *
     * @param event the FSM event
     */
    void blockShots(const Update& event);

    /**
     * Action to shadow the primary enemy threat and assign
     * extra defenders to block enemy shots and passes
     *
     * @param event the FSM event
     */
    void shadowAndBlockShots(const Update& event);

    /**
     * Helper function to update crease and pass defenders to defend
     * against specified threats
     *
     * @param event the FSM event
     * @param enemy_threats the enemy threats to defend against
     * @param shadow_primary_threat replace one pass defender with a primary shadower
     */
    void updateCreaseAndPassDefenders(const Update& event,
                                      const std::vector<EnemyThreat>& enemy_threats,
                                      bool shadow_primary_threat = false);

    /**
     * Helper function to update shadowers to shadow specified threats
     *
     * @param event the FSM event
     * @param threats_to_shadow the enemy threats to shadow
     */
    void updateShadowers(const Update& event,
                         const std::vector<EnemyThreat>& threats_to_shadow);


    /**
     * Helper function to set up shadow enemy tactic vector members
     *
     * @param num_shadowers the number of shadow enemy tactics to set
     */
    void setUpShadowers(unsigned int num_shadowers);

    /**
     * Helper function to return the next tactics
     *
     * @param event the FSM event
     */
    void setTactics(const Update& event);



    auto operator()()
    {
        using namespace boost::sml;

        DEFINE_SML_STATE(DefenseState)
        DEFINE_SML_STATE(AggressiveDefenseState)

        DEFINE_SML_EVENT(Update)

        DEFINE_SML_GUARD(shouldDefendAggressively)

        DEFINE_SML_ACTION(blockShots)
        DEFINE_SML_ACTION(shadowAndBlockShots)

        return make_transition_table(
            // src_state + event [guard] / action = dest_state

            *DefenseState_S + Update_E[shouldDefendAggressively_G] /
                                  shadowAndBlockShots_A = AggressiveDefenseState_S,
            DefenseState_S + Update_E / blockShots_A    = DefenseState_S,
            AggressiveDefenseState_S +
                Update_E[!shouldDefendAggressively_G] / blockShots_A = DefenseState_S,
            AggressiveDefenseState_S + Update_E / shadowAndBlockShots_A =
                AggressiveDefenseState_S,
            X + Update_E = X);
    }

   private:
    // Where to shadow, gathered experimentally after seeing
    // how far is far enough that the robot couldn't get dribbled past
    static constexpr double ROBOT_SHADOWING_DISTANCE_METERS = 0.36;

    // How close a new defender assignment's target must be to one chosen on the
    // previous update to count as the same assignment for hysteresis
    static constexpr double ASSIGNMENT_MATCH_RADIUS_METERS = 0.5;

    // setAlignment spaces out at most this many crease defenders on one target
    // (CENTRE, then LEFT and RIGHT). More than that would stand on top of each other.
    static constexpr std::ptrdiff_t MAX_CREASE_DEFENDERS_PER_TARGET = 3;

    // The primary threat on the previous update, used for hysteresis
    std::optional<RobotId> previous_primary_threat_id;

    // The state used to hold the primary threat steady, see holdPrimaryThreat
    PrimaryThreatHold primary_hold;

    // The enemy robot judged to have effective ball possession on the previous update
    std::optional<RobotId> previous_baller_id;

    // The crease and pass defender assignments chosen on the previous update,
    // used for hysteresis
    std::vector<DefenderAssignment> previous_chosen_assignments;
};
