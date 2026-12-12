#pragma once
#include "Editor.h"

#define EDITOR_PARAMETER_COUNT 39U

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
    parameterGroupCount
}
ParameterGroupId;

const ParameterGroup* EditorConfigGet(ParameterGroupId id);
