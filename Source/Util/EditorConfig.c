#include "EditorConfig.h"
#include "Balance.h"
#include "Attitude.h"
#include "Estimator.h"
#include "Anchor.h"
#include "Steering.h"
#include "LogicLoop1.h"
#include "Tracker.h"
#include "LogicLoop2.h"
#include "LogicReplay.h"
#include "LogicRemote.h"
#include <float.h>
#include <stddef.h>

typedef struct
{
    uint8_t (*get)(PIDGains* gains);
    uint8_t (*set)(float kp, float ki, float kd);
}
GainAccess;

static uint8_t ParameterGetSpeedGains(PIDGains* gains)
{
    return BalanceGetGains(balanceSpeed, gains);
}

static uint8_t ParameterSetSpeedGains(float kp, float ki, float kd)
{
    return BalanceSetGains(balanceSpeed, kp, ki, kd);
}

static uint8_t ParameterGetPitchGains(PIDGains* gains)
{
    return BalanceGetGains(balancePitch, gains);
}

static uint8_t ParameterSetPitchGains(float kp, float ki, float kd)
{
    return BalanceSetGains(balancePitch, kp, ki, kd);
}

static const GainAccess gainAccess[] =
{
    [parameterPosition] = { AnchorGetGains, AnchorSetGains },
    [parameterSpeed] = { ParameterGetSpeedGains, ParameterSetSpeedGains },
    [parameterPitch] = { ParameterGetPitchGains, ParameterSetPitchGains }
};

static float* ParameterGain(PIDGains* gains, uint8_t group, uint8_t index)
{
    if (index == 0U)
        return &gains->kp;
    return group == parameterSpeed ? &gains->ki : &gains->kd;
}

static uint8_t ParameterReadGain(uint8_t group, uint8_t index, float* value)
{
    PIDGains gains;

    if (group == parameterPitch && index == 2U)
        return BalanceGetMidPitchDeg(value);
    if (!gainAccess[group].get(&gains))
        return 0;
    *value = *ParameterGain(&gains, group, index);
    return 1;
}

static uint8_t ParameterWriteGain(uint8_t group, uint8_t index, float value)
{
    PIDGains gains;

    if (group == parameterPitch && index == 2U)
        return BalanceSetMidPitchDeg(value);
    if (!gainAccess[group].get(&gains))
        return 0;
    *ParameterGain(&gains, group, index) = value;
    return gainAccess[group].set(gains.kp, gains.ki, gains.kd);
}

static uint8_t ParameterReadHoldLimit(uint8_t group, uint8_t index, float* value)
{
    (void)group;
    (void)index;
    *value = AnchorGetSpeedLimit();
    return 1;
}

static uint8_t ParameterWriteHoldLimit(uint8_t group, uint8_t index, float value)
{
    (void)group;
    (void)index;
    return AnchorSetSpeedLimit(value);
}

static float* ParameterRouteValue(LogicLoop1Route* route, uint8_t group, uint8_t index)
{
    if (group == parameterLoop1GoalDecel)
        return &route->goalDecel;
    if (index == 0U)
        return &route->straightSpeed;
    if (index == 1U)
        return &route->arcSpeed;
    return &route->brakeMargin;
}

static uint8_t ParameterReadRoute(uint8_t group, uint8_t index, float* value)
{
    LogicLoop1Route route = LogicLoop1GetRoute();

    *value = *ParameterRouteValue(&route, group, index);
    return 1;
}

static uint8_t ParameterWriteRoute(uint8_t group, uint8_t index, float value)
{
    LogicLoop1Route route = LogicLoop1GetRoute();

    *ParameterRouteValue(&route, group, index) = value;
    return LogicLoop1SetRoute(&route);
}

static float* ParameterLoop2RouteValue(LogicLoop2Route* route, uint8_t group, uint8_t index)
{
    if (group == parameterLoop2Ramp)
        return index == 0U ? &route->accel : &route->cornerDecel;
    if (group == parameterLoop2GoalDecel)
        return &route->goalDecel;
    if (group == parameterLoop2TurnLead)
        return &route->turnLead;
    if (index == 0U)
        return &route->straightSpeed;
    if (index == 1U)
        return &route->arcSpeed;
    if (index == 2U)
        return &route->brakeMargin;
    return &route->laps;
}

static uint8_t ParameterReadLoop2Route(uint8_t group, uint8_t index, float* value)
{
    LogicLoop2Route route = LogicLoop2GetRoute();

    *value = *ParameterLoop2RouteValue(&route, group, index);
    return 1;
}

static uint8_t ParameterWriteLoop2Route(uint8_t group, uint8_t index, float value)
{
    LogicLoop2Route route = LogicLoop2GetRoute();

    *ParameterLoop2RouteValue(&route, group, index) = value;
    return LogicLoop2SetRoute(&route);
}

static float* ParameterReplayValue(LogicReplayConfig* cfg, uint8_t index)
{
    if (index == 0U)
        return &cfg->speed;
    if (index == 1U)
        return &cfg->lookahead;
    return &cfg->brakeMargin;
}

static uint8_t ParameterReadReplay(uint8_t group, uint8_t index, float* value)
{
    LogicReplayConfig cfg = LogicReplayGetConfig();

    (void)group;
    *value = *ParameterReplayValue(&cfg, index);
    return 1;
}

static uint8_t ParameterWriteReplay(uint8_t group, uint8_t index, float value)
{
    LogicReplayConfig cfg = LogicReplayGetConfig();

    (void)group;
    *ParameterReplayValue(&cfg, index) = value;
    return LogicReplaySetConfig(&cfg);
}

static float* ParameterRemoteValue(LogicRemoteConfig* cfg, uint8_t group, uint8_t index)
{
    if (group == parameterRemoteRamp)
        return index == 0U ? &cfg->accel : &cfg->decel;
    if (index == 0U)
        return &cfg->maxSpeed;
    if (index == 1U)
        return &cfg->maxYawRate;
    return &cfg->timeout;
}

static uint8_t ParameterReadRemote(uint8_t group, uint8_t index, float* value)
{
    LogicRemoteConfig cfg = LogicRemoteGetConfig();

    *value = *ParameterRemoteValue(&cfg, group, index);
    return 1;
}

static uint8_t ParameterWriteRemote(uint8_t group, uint8_t index, float value)
{
    LogicRemoteConfig cfg = LogicRemoteGetConfig();

    *ParameterRemoteValue(&cfg, group, index) = value;
    return LogicRemoteSetConfig(&cfg);
}

static uint8_t ParameterReadSteering(uint8_t context, uint8_t index, float* value)
{
    if (context == parameterYaw)
        return SteeringGetSharedYawKp(value);
    if (context == parameterYawRateFeedForward)
    {
        *value = SteeringGetSharedRateFeedForward();
        return 1;
    }

    PIDGains gains = SteeringGetSharedRateGains();
    *value = context == parameterYawRate ? gains.kp : (index == 0U ? gains.ki : gains.kd);
    return 1;
}

static uint8_t ParameterWriteSteering(uint8_t context, uint8_t index, float value)
{
    if (context == parameterYaw)
        return SteeringSetSharedYawKp(value);
    if (context == parameterYawRateFeedForward)
        return SteeringSetSharedRateFeedForward(value);

    PIDGains gains = SteeringGetSharedRateGains();
    if (context == parameterYawRate)
        gains.kp = value;
    else if (index == 0U)
        gains.ki = value;
    else
        gains.kd = value;
    return SteeringSetSharedRateGains(gains);
}

static uint8_t ParameterReadTuning(uint8_t context, uint8_t index, float* value)
{
    (void)context;
    return TrackerGetCorrectionGain((TrackerCorrectionGain)index, value);
}

static uint8_t ParameterWriteTuning(uint8_t context, uint8_t index, float value)
{
    (void)context;
    return TrackerSetCorrectionGain((TrackerCorrectionGain)index, value);
}

static float* ParameterVehicleValue(OdometryConfig* config, uint8_t index)
{
    switch (index)
    {
        case 0: return &config->leftWheelDiameter;
        case 1: return &config->rightWheelDiameter;
        case 2: return &config->wheelTrack;
        case 3: return &config->leftCountsPerRev;
        default: return &config->rightCountsPerRev;
    }
}

static uint8_t ParameterReadVehicle(uint8_t context, uint8_t index, float* value)
{
    OdometryConfig config = EstimatorGetConfig();
    *value = *ParameterVehicleValue(&config, index);
    if (index < 3U)
        *value *= 1000.0f;
    return context == parameterVehicle;
}

static uint8_t ParameterWriteVehicle(uint8_t context, uint8_t index, float value)
{
    OdometryConfig config = EstimatorGetConfig();
    *ParameterVehicleValue(&config, index) = index < 3U ? value / 1000.0f : value;
    return context == parameterVehicle && EstimatorSetConfig(&config);
}


static float* ParameterAttitudeValue(AttitudeFilterConfig* config, uint8_t context, uint8_t index, float* scale)
{
    *scale = 1.0f;
    if (context == parameterComplementary)
    {
        *scale = 1000.0f;
        return &config->complementaryTau;
    }
    if (context == parameterKalman)
    {
        *scale = index == 0U ? 1e5f : (index == 1U ? 1e7f : 1e3f);
        return index == 0U ? &config->qAngle : (index == 1U ? &config->qBias : &config->rAngle);
    }
    if (context == parameterMahony)
        return index == 0U ? &config->mahonyKp : &config->mahonyKi;
    *scale = 100.0f;
    return index == 0U ? &config->referenceFullError : &config->referenceMaxError;
}

static uint8_t ParameterReadFilter(uint8_t context, uint8_t index, float* value)
{
    if (context == parameterLowPass)
    {
        BalanceFilterConfig config = BalanceGetFilterConfig();
        *value = (index == 0U ? config.speedTau : config.pitchRateTau) * 1000.0f;
    }
    else
    {
        AttitudeFilterConfig config = AttitudeGetFilterConfig();
        float scale;
        float* field = ParameterAttitudeValue(&config, context, index, &scale);
        *value = *field * scale;
    }
    return 1;
}

static uint8_t ParameterWriteFilter(uint8_t context, uint8_t index, float value)
{
    if (context == parameterLowPass)
    {
        BalanceFilterConfig config = BalanceGetFilterConfig();
        if (index == 0U)
            config.speedTau = value / 1000.0f;
        else
            config.pitchRateTau = value / 1000.0f;
        return BalanceSetFilterConfig(&config);
    }
    AttitudeFilterConfig config = AttitudeGetFilterConfig();
    float scale;
    float* field = ParameterAttitudeValue(&config, context, index, &scale);
    *field = value / scale;
    return AttitudeSetFilterConfig(&config);
}

static uint8_t ParameterReadPitchSource(uint8_t context, uint8_t index, float* value)
{
    *value = AttitudeGetPitchSource();
    return context == parameterPitchSource && index == 0U;
}

static uint8_t ParameterWritePitchSource(uint8_t context, uint8_t index, float value)
{
    return context == parameterPitchSource && index == 0U &&
        (value == pitchComplementary || value == pitchKalman || value == pitchMahony) &&
        EstimatorSetPitchSource((PitchSource)value);
}

static const ParameterInfo pitchSourceItems[] =
{
    { "Pitch Source", 1.0f, pitchComplementary, pitchMahony, "0 Comp 1 KF 2 Mah" }
};

static const ParameterInfo complementaryItems[] =
{
    { "Tau", 10.0f, 10.0f, 5000.0f, "ms" }
};
static const ParameterInfo lowPassItems[] =
{
    { "Speed Tau", 1.0f, 1.0f, 1000.0f, "ms" },
    { "PitchD Tau", 1.0f, 1.0f, 100.0f, "ms" }
};
static const ParameterInfo kalmanItems[] =
{
    { "Q Angle", 0.1f, 0.001f, 1000.0f, "x1e-5" },
    { "Q Bias", 0.1f, 0.001f, 1000.0f, "x1e-7" },
    { "R Angle", 0.1f, 0.001f, 1000.0f, "x1e-3" }
};
static const ParameterInfo mahonyItems[] =
{
    { "Kp", 0.1f, 0.0f, 20.0f, "1/s" },
    { "Ki", 0.01f, 0.0f, 5.0f, "1/s2" }
};
static const ParameterInfo referenceItems[] =
{
    { "Full Error", 0.1f, 0.0f, 50.0f, "%" },
    { "Max Error", 0.1f, 0.1f, 50.0f, "%" }
};

static const ParameterInfo vehicleItems[] =
{
    { "Left Dia", 0.1f, ESTIMATOR_MIN_DIAMETER * 1000.0f, ESTIMATOR_MAX_DIAMETER * 1000.0f, "mm" },
    { "Right Dia", 0.1f, ESTIMATOR_MIN_DIAMETER * 1000.0f, ESTIMATOR_MAX_DIAMETER * 1000.0f, "mm" },
    { "Track", 0.1f, ESTIMATOR_MIN_TRACK * 1000.0f, ESTIMATOR_MAX_TRACK * 1000.0f, "mm" },
    { "L Counts", 1.0f, ESTIMATOR_MIN_COUNTS, ESTIMATOR_MAX_COUNTS, "counts/rev" },
    { "R Counts", 1.0f, ESTIMATOR_MIN_COUNTS, ESTIMATOR_MAX_COUNTS, "counts/rev" }
};

static const ParameterInfo positionItems[] =
{
    { "Kp", 0.1f, -1000.0f, 1000.0f, NULL }
};
static const ParameterInfo holdLimitItems[] =
{
    { "Hold Limit", 0.01f, 0.05f, 0.4f, "m/s" }
};
static const ParameterInfo speedItems[] =
{
    { "Kp", 0.1f, -1000.0f, 1000.0f, NULL },
    { "Ki", 0.001f, -1000.0f, 1000.0f, NULL }
};
static const ParameterInfo pitchItems[] =
{
    { "Kp", 1.0f, -1000.0f, 1000.0f, NULL },
    { "Kd", 0.1f, -1000.0f, 1000.0f, NULL },
    { "Mid", 0.1f, -15.0f, 15.0f, "deg" }
};
static const ParameterInfo routeItems[] =
{
    { "Straight", 0.01f, 0.05f, 1.2f, "m/s" },
    { "Arc", 0.01f, 0.05f, 1.2f, "m/s" },
    { "Brake dist", 0.01f, 0.0f, FLT_MAX, "m" }
};
static const ParameterInfo loop2RouteItems[] =
{
    { "Straight", 0.01f, 0.05f, 1.2f, "m/s" },
    { "Arc", 0.01f, 0.05f, 1.2f, "m/s" },
    { "Brake dist", 0.01f, 0.0f, FLT_MAX, "m" },
    { "Laps", 1.0f, 1.0f, 4.0f, NULL }
};
static const ParameterInfo loop2RampItems[] =
{
    { "Accel", 0.05f, 0.2f, 3.0f, "m/s2" },
    { "Corner Decel", 0.05f, 0.2f, 3.0f, "m/s2" }
};
static const ParameterInfo turnLeadItems[] =
{
    { "Turn Lead", 0.01f, 0.0f, FLT_MAX, "m" }
};
static const ParameterInfo goalDecelItems[] =
{
    { "Goal Decel", 0.01f, 0.01f, FLT_MAX, "m/s2" }
};
static const ParameterInfo replayItems[] =
{
    { "Speed", 0.01f, 0.05f, 0.4f, "m/s" },
    { "Lookahead", 0.01f, 0.10f, 0.35f, "m" },
    { "Brake dist", 0.01f, 0.0f, FLT_MAX, "m" }
};
static const ParameterInfo remoteItems[] =
{
    { "Max Speed", 0.01f, 0.05f, 0.4f, "m/s" },
    { "Max Turn", 0.1f, 0.5f, FLT_MAX, "rad/s" },
    { "Timeout", 0.1f, REMOTE_MIN_TIMEOUT_S, 5.0f, "s" }
};
static const ParameterInfo remoteRampItems[] =
{
    { "Accel", 0.05f, REMOTE_MIN_RAMP, REMOTE_MAX_RAMP, "m/s2" },
    { "Decel", 0.05f, REMOTE_MIN_RAMP, REMOTE_MAX_RAMP, "m/s2" }
};
static const ParameterInfo steeringItems[] =
{
    { "Kp", 0.05f, 0.0f, 20.0f, NULL }
};
static const ParameterInfo yawRateExtraItems[] =
{
    { "Ki", 0.05f, 0.0f, 20.0f, NULL },
    { "Kd", 0.01f, 0.0f, 5.0f, NULL }
};
static const ParameterInfo yawRateFeedForwardItems[] =
{
    { "Gain", 0.1f, 0.0f, 20.0f, "%/rad/s" }
};
static const ParameterInfo lineItems[] =
{
    { "Kp", 0.05f, 0.0f, 20.0f, NULL },
    { "Kd", 0.01f, 0.0f, 20.0f, NULL }
};

static uint8_t ParameterReadStartBoost(uint8_t context, uint8_t index, float* value)
{
    (void)context;
    (void)index;
    *value = BalanceGetStartBoost();
    return 1;
}

static uint8_t ParameterWriteStartBoost(uint8_t context, uint8_t index, float value)
{
    (void)context;
    (void)index;
    return BalanceSetStartBoost(value);
}

static const ParameterInfo startBoostItems[] =
{
    { "Start Boost", 0.1f, 0.0f, BALANCE_MAX_START_BOOST, "%" }
};

static uint8_t ParameterReadSpeedFeedForward(uint8_t context, uint8_t index, float* value)
{
    (void)context;
    (void)index;
    *value = BalanceGetSpeedFeedForward();
    return 1;
}

static uint8_t ParameterWriteSpeedFeedForward(uint8_t context, uint8_t index, float value)
{
    (void)context;
    (void)index;
    return BalanceSetSpeedFeedForward(value);
}

static const ParameterInfo speedFeedForwardItems[] =
{
    { "Gain", 2.0f, -BALANCE_MAX_SPEED_FF, BALANCE_MAX_SPEED_FF, "%/m/s" }
};

static const ParameterGroup groups[parameterGroupCount] =
{
    [parameterComplementary] = { complementaryItems, 1, parameterComplementary, ParameterReadFilter, ParameterWriteFilter },
    [parameterLowPass] = { lowPassItems, 2, parameterLowPass, ParameterReadFilter, ParameterWriteFilter },
    [parameterKalman] = { kalmanItems, 3, parameterKalman, ParameterReadFilter, ParameterWriteFilter },
    [parameterMahony] = { mahonyItems, 2, parameterMahony, ParameterReadFilter, ParameterWriteFilter },
    [parameterReference] = { referenceItems, 2, parameterReference, ParameterReadFilter, ParameterWriteFilter },
    [parameterStartBoost] = { startBoostItems, 1, parameterStartBoost, ParameterReadStartBoost, ParameterWriteStartBoost },
    [parameterPitchSource] = { pitchSourceItems, 1, parameterPitchSource, ParameterReadPitchSource, ParameterWritePitchSource },
    [parameterRemoteRamp] = { remoteRampItems, sizeof(remoteRampItems) / sizeof(remoteRampItems[0]), parameterRemoteRamp, ParameterReadRemote, ParameterWriteRemote },
    [parameterVehicle] = { vehicleItems, sizeof(vehicleItems) / sizeof(vehicleItems[0]), parameterVehicle, ParameterReadVehicle, ParameterWriteVehicle },
    [parameterPosition] = { positionItems, sizeof(positionItems) / sizeof(positionItems[0]), parameterPosition, ParameterReadGain, ParameterWriteGain },
    [parameterHoldLimit] = { holdLimitItems, sizeof(holdLimitItems) / sizeof(holdLimitItems[0]), parameterHoldLimit, ParameterReadHoldLimit, ParameterWriteHoldLimit },
    [parameterSpeed] = { speedItems, sizeof(speedItems) / sizeof(speedItems[0]), parameterSpeed, ParameterReadGain, ParameterWriteGain },
    [parameterPitch] = { pitchItems, sizeof(pitchItems) / sizeof(pitchItems[0]), parameterPitch, ParameterReadGain, ParameterWriteGain },
    [parameterLoop1Route] = { routeItems, sizeof(routeItems) / sizeof(routeItems[0]), parameterLoop1Route, ParameterReadRoute, ParameterWriteRoute },
    [parameterYaw] = { steeringItems, 1, parameterYaw, ParameterReadSteering, ParameterWriteSteering },
    [parameterYawRate] = { steeringItems, 1, parameterYawRate, ParameterReadSteering, ParameterWriteSteering },
    [parameterYawRateExtra] = { yawRateExtraItems, 2, parameterYawRateExtra, ParameterReadSteering, ParameterWriteSteering },
    [parameterLineFollow] = { lineItems, trackerCorrectionGainCount, 0, ParameterReadTuning, ParameterWriteTuning },
    [parameterLoop2Route] = { loop2RouteItems, sizeof(loop2RouteItems) / sizeof(loop2RouteItems[0]), parameterLoop2Route, ParameterReadLoop2Route, ParameterWriteLoop2Route },
    [parameterLoop2TurnLead] = { turnLeadItems, 1, parameterLoop2TurnLead, ParameterReadLoop2Route, ParameterWriteLoop2Route },
    [parameterLoop1GoalDecel] = { goalDecelItems, 1, parameterLoop1GoalDecel, ParameterReadRoute, ParameterWriteRoute },
    [parameterLoop2GoalDecel] = { goalDecelItems, 1, parameterLoop2GoalDecel, ParameterReadLoop2Route, ParameterWriteLoop2Route },
    [parameterSpeedFeedForward] = { speedFeedForwardItems, 1, parameterSpeedFeedForward, ParameterReadSpeedFeedForward, ParameterWriteSpeedFeedForward },
    [parameterYawRateFeedForward] = { yawRateFeedForwardItems, 1, parameterYawRateFeedForward, ParameterReadSteering, ParameterWriteSteering },
    [parameterLoop2Ramp] = { loop2RampItems, sizeof(loop2RampItems) / sizeof(loop2RampItems[0]), parameterLoop2Ramp, ParameterReadLoop2Route, ParameterWriteLoop2Route },
    [parameterReplay] = { replayItems, sizeof(replayItems) / sizeof(replayItems[0]), parameterReplay, ParameterReadReplay, ParameterWriteReplay },
    [parameterRemote] = { remoteItems, sizeof(remoteItems) / sizeof(remoteItems[0]), parameterRemote, ParameterReadRemote, ParameterWriteRemote }
};

const ParameterGroup* EditorConfigGet(ParameterGroupId id)
{
    return (uint32_t)id < parameterGroupCount ? &groups[id] : NULL;
}
