#pragma once
#include "Editor.h"

#define EDITOR_PARAMETER_COUNT 43U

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
    parameterGroupCount
}
ParameterGroupId;

const ParameterGroup* EditorConfigGet(ParameterGroupId id);
