#pragma once

#include <cstdint>

enum class StSpinOpcode
{
    NO_OP                        = 0x00,
    SET_TARGET_SPEED             = 0x01,
    SET_TARGET_TORQUE            = 0x02,
    SET_RESPONSE_TYPE            = 0x03,
    SET_PID_TORQUE_KP_KI         = 0x04,
    SET_PID_FLUX_KP_KI           = 0x05,
    SET_PID_SPEED_KP_KI          = 0x06,
    SET_SPEED_FEED_FORWARD_KA_KV = 0x07,
    SET_SPEED_FEED_FORWARD_KS    = 0x08,
    // Sets the target speed together with a current feedforward, and enables the motor
    SET_TARGET_SPEED_AND_CURRENT_FEED_FORWARD = 0x09,
};

enum class StSpinResponseType
{
    SPEED_AND_FAULTS          = 0x01,
    IQ_AND_ID                 = 0x02,
    VQ_AND_VD                 = 0x03,
    PHASE_CURRENT_AND_VOLTAGE = 0x04,
    IQ_AND_IQ_REF             = 0x05,
    ID_AND_ID_REF             = 0x06,
    SPEED_AND_SPEED_REF       = 0x07,
};

enum class StSpinFaultCode
{
    NO_FAULT     = 0x0000,
    DURATION     = 0x0001,
    OVER_VOLT    = 0x0002,
    UNDER_VOLT   = 0x0004,
    OVER_TEMP    = 0x0008,
    START_UP     = 0x0010,
    SPEED_FDBK   = 0x0020,
    OVER_CURR    = 0x0040,
    SW_ERROR     = 0x0080,
    SAMPLE_FAULT = 0x0100,
    OVERCURR_SW  = 0x0200,
    DP_FAULT     = 0x0400
};

struct NoOpMessage
{
};

struct SetTargetSpeedMessage
{
    bool motor_enabled;
    int16_t motor_target_speed_rpm;
};

struct SetTargetSpeedAndCurrentFeedForwardMessage
{
    int16_t motor_target_speed_rpm;
    // Current added to the output of the speed loop [mA]
    int16_t feedforward_current_ma;
};

struct SetTargetTorqueMessage
{
    bool motor_enabled;
    int16_t motor_target_torque;
};

struct SetResponseTypeMessage
{
    StSpinResponseType response_type;
};

struct SetPidTorqueKpKiMessage
{
    int16_t kp;
    int16_t ki;
};

struct SetPidFluxKpKiMessage
{
    int16_t kp;
    int16_t ki;
};

struct SetPidSpeedKpKiMessage
{
    int16_t kp;
    int16_t ki;
};

struct SetSpeedFeedForwardKaKvMessage
{
    int16_t ka;
    int16_t kv;
};

struct SetSpeedFeedForwardKsMessage
{
    int16_t ks;
};
