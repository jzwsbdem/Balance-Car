#pragma once
#include "Editor.h"

#define EDITOR_PARAMETER_COUNT 49U

typedef enum
{
    parameterPosition = 0,
    parameterHoldLimit,
    parameterSpeed,
    parameterPitch,
    parameterLoop1Route,
    parameterYaw,
    parameterYawRate,
    parameterLineFollow,
    parameterLoop2Route,
    parameterReplay,
    parameterRemote,
    parameterVehicle,
    parameterComplementary,
    parameterLowPass,
    parameterKalman,
    parameterMahony,
    parameterReference,
    parameterStartBoost,
    parameterPitchSource,
    parameterRemoteRamp,
    parameterYawRateExtra,
    parameterLoop2TurnLead,
    parameterLoop1GoalDecel,
    parameterLoop2GoalDecel,
    parameterSpeedFeedForward,
    parameterGroupCount
}
ParameterGroupId;

const ParameterGroup* EditorConfigGet(ParameterGroupId id);
