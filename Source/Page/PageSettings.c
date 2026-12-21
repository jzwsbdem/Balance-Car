#include "PageSettings.h"
#include "EditorConfig.h"
#include "Persister.h"
#include <stddef.h>

enum { globalParameterContext = parameterGroupCount };

static MenuParameter parameter;

static const MenuParameter* PageSettingsReadParameter(uint8_t context, uint8_t index);
static uint8_t PageSettingsReadValue(uint8_t context, uint8_t index, float* value);
static uint8_t PageSettingsWriteValue(uint8_t context, uint8_t index, float value);

static const MenuItem settingsItems[] =
{
    { "Global", pageGlobalSettings, NULL },
    { "Balance", pageBalanceSettings, NULL },
    { "Anchor", pageHoldSettings, NULL }
};

static const MenuItem loop1Items[] =
{
    { "Global", pageGlobalSettings, NULL },
    { "Balance", pageBalanceSettings, NULL },
    { "Anchor", pageHoldSettings, NULL },
    { "Motion", pageLoop1Motion, NULL }
};

static const MenuItem loop2Items[] =
{
    { "Global", pageGlobalSettings, NULL },
    { "Balance", pageBalanceSettings, NULL },
    { "Anchor", pageHoldSettings, NULL },
    { "Motion", pageLoop2Motion, NULL }
};

static const MenuItem remoteSettingsItems[] =
{
    { "Global", pageGlobalSettings, NULL },
    { "Balance", pageBalanceSettings, NULL },
    { "Anchor", pageHoldSettings, NULL },
    { "Motion", pageRemoteMotion, NULL }
};

static void PageSettingsSave()
{
    if (PersisterSave())
        MenuPopup("Parameters saved", "Stored in Flash", 1500);
    else
        MenuPopup("Save failed", "Check stopped state", 1500);
}

static const MenuItem balanceItems[] =
{
    { "Pitch PID", pagePitchPID, NULL },
    { "Speed PID", pageSpeedPID, NULL },
    { "Speed Feed Forward", pageSpeedFeedForward, NULL }
};

static const MenuItem holdItems[] =
{
    { "Position PID", pagePositionPID, NULL }
};

static const MenuItem motionItems[] =
{
    { "Route", pageLoop1Route, NULL },
    { "Parking", pageLoop1Parking, NULL },
    { "Yaw PID", pageYawPID, NULL },
    { "Yaw Rate PID", pageYawRatePID, NULL },
    { "Line Follow PID", pageLineFollowPID, NULL }
};

static const MenuItem loop2MotionItems[] =
{
    { "Route", pageLoop2Route, NULL },
    { "Parking", pageLoop2Parking, NULL },
    { "Yaw PID", pageYawPID, NULL },
    { "Yaw Rate PID", pageYawRatePID, NULL },
    { "Line Follow PID", pageLineFollowPID, NULL }
};

static const MenuItem replayMotionItems[] =
{
    { "Replay", pageReplayParams, NULL },
    { "Yaw PID", pageYawPID, NULL },
    { "Yaw Rate PID", pageYawRatePID, NULL }
};

static const MenuItem remoteMotionItems[] =
{
    { "Remote", pageRemoteParams, NULL },
    { "Yaw Rate PID", pageYawRatePID, NULL }
};

const MenuPageConfig pageSettingsConfig =
{
    .title = "Settings",
    .items = settingsItems,
    .count = sizeof(settingsItems) / sizeof(settingsItems[0])
};

const MenuPageConfig pageSettingsLoop1Config =
{
    .title = "Settings",
    .items = loop1Items,
    .count = sizeof(loop1Items) / sizeof(loop1Items[0])
};

const MenuPageConfig pageSettingsLoop2Config =
{
    .title = "Settings",
    .items = loop2Items,
    .count = sizeof(loop2Items) / sizeof(loop2Items[0])
};

const MenuPageConfig pageSettingsRemoteMenuConfig =
{
    .title = "Settings",
    .items = remoteSettingsItems,
    .count = sizeof(remoteSettingsItems) / sizeof(remoteSettingsItems[0])
};

const MenuPageConfig pageSettingsBalanceConfig =
{
    .title = "Balance",
    .items = balanceItems,
    .count = sizeof(balanceItems) / sizeof(balanceItems[0])
};

const MenuPageConfig pageSettingsHoldConfig =
{
    .title = "Anchor",
    .items = holdItems,
    .count = sizeof(holdItems) / sizeof(holdItems[0])
};

const MenuPageConfig pageSettingsMotionConfig =
{
    .title = "Motion",
    .items = motionItems,
    .count = sizeof(motionItems) / sizeof(motionItems[0])
};

const MenuPageConfig pageSettingsLoop2MotionConfig =
{
    .title = "Motion",
    .items = loop2MotionItems,
    .count = sizeof(loop2MotionItems) / sizeof(loop2MotionItems[0])
};

const MenuPageConfig pageSettingsReplayMotionConfig =
{
    .title = "Motion",
    .items = replayMotionItems,
    .count = sizeof(replayMotionItems) / sizeof(replayMotionItems[0])
};

const MenuPageConfig pageSettingsRemoteMotionConfig =
{
    .title = "Motion",
    .items = remoteMotionItems,
    .count = sizeof(remoteMotionItems) / sizeof(remoteMotionItems[0])
};

const MenuPageConfig pageSettingsYawConfig =
{
    .title = "Yaw PID",
    .readParameter = PageSettingsReadParameter,
    .count = 1,
    .context = parameterYaw,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsYawRateConfig =
{
    .title = "Yaw Rate PID",
    .readParameter = PageSettingsReadParameter,
    .count = 3,
    .context = parameterYawRate,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsLineConfig =
{
    .title = "Line Follow PID",
    .readParameter = PageSettingsReadParameter,
    .count = 2,
    .context = parameterLineFollow,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsRouteConfig =
{
    .title = "Route",
    .readParameter = PageSettingsReadParameter,
    .count = 2,
    .context = parameterLoop1Route,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsLoop2RouteConfig =
{
    .title = "Route",
    .readParameter = PageSettingsReadParameter,
    .count = 4,
    .context = parameterLoop2Route,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsLoop1ParkingConfig =
{
    .title = "Parking",
    .readParameter = PageSettingsReadParameter,
    .count = 2,
    .context = parameterLoop1GoalDecel,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsLoop2ParkingConfig =
{
    .title = "Parking",
    .readParameter = PageSettingsReadParameter,
    .count = 2,
    .context = parameterLoop2GoalDecel,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsReplayConfig =
{
    .title = "Replay",
    .readParameter = PageSettingsReadParameter,
    .count = 3,
    .context = parameterReplay,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsRemoteConfig =
{
    .title = "Remote",
    .readParameter = PageSettingsReadParameter,
    .count = 5,
    .context = parameterRemote,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsPositionConfig =
{
    .title = "Position PID",
    .readParameter = PageSettingsReadParameter,
    .count = 1,
    .context = parameterPosition,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

static const MenuItem globalItems[] =
{
    { "Parameters", pageGlobalParameters, NULL },
    { "Vehicle", pageVehicle, NULL },
    { "Filters", pageFilters, NULL },
    { "Save Params", pageCount, PageSettingsSave }
};

const MenuPageConfig pageSettingsGlobalConfig =
{
    .title = "Global",
    .items = globalItems,
    .count = sizeof(globalItems) / sizeof(globalItems[0])
};

const MenuPageConfig pageSettingsVehicleConfig =
{
    .title = "Vehicle",
    .readParameter = PageSettingsReadParameter,
    .count = 5,
    .context = parameterVehicle,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsGlobalParametersConfig =
{
    .title = "Parameters",
    .readParameter = PageSettingsReadParameter,
    .count = 4,
    .context = globalParameterContext,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsSpeedConfig =
{
    .title = "Speed PID",
    .readParameter = PageSettingsReadParameter,
    .count = 2,
    .context = parameterSpeed,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsSpeedFeedForwardConfig =
{
    .title = "Speed Feed Forward",
    .readParameter = PageSettingsReadParameter,
    .count = 1,
    .context = parameterSpeedFeedForward,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsPitchConfig =
{
    .title = "Pitch PID",
    .readParameter = PageSettingsReadParameter,
    .count = 2,
    .context = parameterPitch,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

static const ParameterGroup* PageSettingsGetGroup(uint8_t context, uint8_t* index)
{
    if (context == parameterYawRate && *index > 0U)
    {
        (*index)--;
        return EditorConfigGet(parameterYawRateExtra);
    }
    if (context == parameterRemote && *index >= 3U)
    {
        *index -= 3U;
        return EditorConfigGet(parameterRemoteRamp);
    }
    if (context == parameterLoop1GoalDecel || context == parameterLoop2GoalDecel)
    {
        if (*index == 0U)
        {
            *index = 2U;
            return EditorConfigGet(context == parameterLoop1GoalDecel ? parameterLoop1Route : parameterLoop2Route);
        }
        *index = 0U;
    }
    if (context == parameterLoop2Route && *index == 2U)
        *index = 3U;
    else if (context == parameterLoop2Route && *index == 3U)
    {
        *index = 0;
        return EditorConfigGet(parameterLoop2TurnLead);
    }
    if (context != globalParameterContext)
        return EditorConfigGet((ParameterGroupId)context);

    switch (*index)
    {
        case 0:
            *index = 2;
            return EditorConfigGet(parameterPitch);
        case 1:
            *index = 0;
            return EditorConfigGet(parameterHoldLimit);
        case 2:
            *index = 0;
            return EditorConfigGet(parameterStartBoost);
        case 3:
            *index = 0;
            return EditorConfigGet(parameterPitchSource);
        default:
            return NULL;
    }
}

static const MenuParameter* PageSettingsReadParameter(uint8_t context, uint8_t index)
{
    const ParameterGroup* group = PageSettingsGetGroup(context, &index);
    const ParameterInfo* source = EditorGet(group, index);

    if (!source)
        return NULL;

    parameter = (MenuParameter){ source->name, source->step, source->min, source->max, source->unit };
    return &parameter;
}

static uint8_t PageSettingsReadValue(uint8_t context, uint8_t index, float* value)
{
    const ParameterGroup* group = PageSettingsGetGroup(context, &index);
    return EditorRead(group, index, value);
}

static uint8_t PageSettingsWriteValue(uint8_t context, uint8_t index, float value)
{
    const ParameterGroup* group = PageSettingsGetGroup(context, &index);
    uint32_t revision = EditorGetRevision();
    uint8_t isApplied = EditorWrite(group, index, value);
    if (isApplied && context == parameterVehicle && EditorGetRevision() != revision)
        MenuPopup("Vehicle updated", "Rerecord old path", 2000);
    if (!isApplied && context == parameterReference)
        MenuPopup("Invalid reference", "Need Full < Max", 1500);
    return isApplied;
}

static const MenuItem filterItems[] =
{
    { "Complementary", pageComplementary, NULL },
    { "LowPass", pageLowPass, NULL },
    { "Kalman", pageKalman, NULL },
    { "Mahony", pageMahony, NULL },
    { "Reference", pageReference, NULL }
};

const MenuPageConfig pageSettingsFiltersConfig =
{
    .title = "Filters",
    .items = filterItems,
    .count = sizeof(filterItems) / sizeof(filterItems[0])
};

const MenuPageConfig pageSettingsComplementaryConfig =
{
    .title = "Complementary",
    .readParameter = PageSettingsReadParameter,
    .count = 1,
    .context = parameterComplementary,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsLowPassConfig =
{
    .title = "LowPass",
    .readParameter = PageSettingsReadParameter,
    .count = 2,
    .context = parameterLowPass,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsKalmanConfig =
{
    .title = "Kalman",
    .readParameter = PageSettingsReadParameter,
    .count = 3,
    .context = parameterKalman,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsMahonyConfig =
{
    .title = "Mahony",
    .readParameter = PageSettingsReadParameter,
    .count = 2,
    .context = parameterMahony,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};

const MenuPageConfig pageSettingsReferenceConfig =
{
    .title = "Reference",
    .readParameter = PageSettingsReadParameter,
    .count = 2,
    .context = parameterReference,
    .readValue = PageSettingsReadValue,
    .writeValue = PageSettingsWriteValue
};
