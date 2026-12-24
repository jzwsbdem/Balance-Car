#include "Persister.h"
#include "Reporter.h"
#include "EditorConfig.h"
#include "Flash.h"
#include "Car.h"
#include "Estimator.h"
#include "Attitude.h"
#include "Balance.h"
#include "LogicRemote.h"
#include <math.h>


#define PARAMETER_FLASH_VERSION 12U
#define PARAMETER_V11_COUNT 49U
#define PARAMETER_V10_COUNT 48U
#define PARAMETER_V9_COUNT 46U
#define PARAMETER_V8_COUNT 45U
#define PARAMETER_V7_COUNT 43U
#define PARAMETER_V6_COUNT 41U
#define PARAMETER_V5_COUNT 40U
#define PARAMETER_V4_COUNT 39U
#define PARAMETER_LEGACY_COUNT 24U

static uint8_t isSaved;
static uint8_t wasLoaded;
static uint32_t savedRevision;

PersisterStatus PersisterGetStatus()
{
    uint32_t revision = EditorGetRevision();
    if (isSaved && revision == savedRevision)
        return persisterSaved;
    return wasLoaded || revision ? persisterUnsaved : persisterRamOnly;
}

static uint8_t PersisterReadValues(float values[EDITOR_PARAMETER_COUNT])
{
    uint32_t slot = 0;

    for (uint8_t id = 0; id < parameterGroupCount; id++)
    {
        const ParameterGroup* group = EditorConfigGet((ParameterGroupId)id);
        for (uint8_t i = 0; i < group->count; i++)
            if (slot >= EDITOR_PARAMETER_COUNT || !EditorRead(group, i, &values[slot++]))
                return 0;
    }
    return slot == EDITOR_PARAMETER_COUNT;
}

uint8_t PersisterSave()
{
    float values[EDITOR_PARAMETER_COUNT];

    if (CarIsBusy())
        return 0;

    ReporterBegin(reporterModeNone);
    if (!PersisterReadValues(values))
    {
        ReporterSet(reporterStore, INV_STORE_DATA);
        return 0;
    }
    isSaved = FlashWrite(flashSlotParams, PARAMETER_FLASH_VERSION, values, sizeof(values));
    if (isSaved)
    {
        wasLoaded = 1;
        savedRevision = EditorGetRevision();
    }
    else
        ReporterSet(reporterStore, ERR_STORE_WRITE);
    return isSaved;
}

uint8_t PersisterLoad()
{
    float values[EDITOR_PARAMETER_COUNT];
    float defaults[EDITOR_PARAMETER_COUNT];
    uint32_t length = 0, slot = 0;
    uint16_t version;
    if (CarIsBusy())
        return 0;
    isSaved = 0;
    wasLoaded = 0;
    if (!PersisterReadValues(defaults))
        goto invalid;
    for (version = PARAMETER_FLASH_VERSION; version > 0U; version--)
        if (FlashRead(flashSlotParams, version, values, sizeof(values), &length))
            break;
    if (!version)
    {
        if (FlashGetStatus(flashSlotParams) != flashEmpty)
            goto invalid;
        return 0;
    }

    uint8_t wasMigrated = version < PARAMETER_FLASH_VERSION;
    uint32_t count = EDITOR_PARAMETER_COUNT;
    if (version <= 2U)
        count = PARAMETER_LEGACY_COUNT;
    else if (version == 3U)
        count = 29U;
    else if (version == 4U)
        count = PARAMETER_V4_COUNT;
    else if (version == 5U)
        count = PARAMETER_V5_COUNT;
    else if (version == 6U)
        count = PARAMETER_V6_COUNT;
    else if (version == 7U)
        count = PARAMETER_V7_COUNT;
    else if (version == 8U)
        count = PARAMETER_V8_COUNT;
    else if (version == 9U)
        count = PARAMETER_V9_COUNT;
    else if (version == 10U)
        count = PARAMETER_V10_COUNT;
    else if (version == 11U)
        count = PARAMETER_V11_COUNT;
    if (length != count * sizeof(float))
        goto invalid;
    for (uint32_t i = count; i < EDITOR_PARAMETER_COUNT; i++)
        values[i] = defaults[i];
    if (version < 6U)
        values[PARAMETER_V5_COUNT] = pitchComplementary;
    if (version < 7U)
    {
        values[PARAMETER_V6_COUNT] = BALANCE_DEFAULT_ACCEL;
        values[PARAMETER_V6_COUNT + 1U] = BALANCE_DEFAULT_DECEL;
    }
    if (version < 8U)
    {
        values[PARAMETER_V7_COUNT] = 0.0f;
        values[PARAMETER_V7_COUNT + 1U] = 0.0f;
    }
    if (values[PARAMETER_V5_COUNT] != pitchComplementary &&
        values[PARAMETER_V5_COUNT] != pitchKalman && values[PARAMETER_V5_COUNT] != pitchMahony)
        goto invalid;
    for (uint8_t id = 0; id < parameterGroupCount; id++)
    {
        const ParameterGroup* group = EditorConfigGet((ParameterGroupId)id);
        for (uint8_t i = 0; i < group->count; i++)
        {
            const ParameterInfo* info = &group->items[i];
            if (slot >= EDITOR_PARAMETER_COUNT)
                goto invalid;
            if (wasMigrated && id == parameterRemote && i == 2U && values[slot] >= 0.0f && values[slot] < REMOTE_MIN_TIMEOUT_S)
                values[slot] = REMOTE_MIN_TIMEOUT_S;
            if (!isfinite(values[slot]) || values[slot] < info->min || values[slot] > info->max)
                goto invalid;
            slot++;
        }
    }
    if (slot != EDITOR_PARAMETER_COUNT)
        goto invalid;


    AttitudeFilterConfig attitudeConfig =
    {
        values[29] / 1000.0f, values[32] / 1e5f, values[33] / 1e7f, values[34] / 1e3f,
        values[35], values[36], values[37] / 100.0f, values[38] / 100.0f
    };
    BalanceFilterConfig balanceConfig = { values[30] / 1000.0f, values[31] / 1000.0f };
    if (!AttitudeValidateFilterConfig(&attitudeConfig))
        goto invalid;


    OdometryConfig config =
    {
        values[24] / 1000.0f, values[25] / 1000.0f,
        values[27], values[28], values[26] / 1000.0f
    };
    if (!EstimatorSetConfig(&config))
        goto invalid;
    if (!AttitudeSetFilterConfig(&attitudeConfig) || !BalanceSetFilterConfig(&balanceConfig))
        goto invalid;
    slot = 0;
    for (uint8_t id = 0; id < parameterVehicle; id++)
    {
        const ParameterGroup* group = EditorConfigGet((ParameterGroupId)id);
        for (uint8_t i = 0; i < group->count; i++)
            if (!EditorWrite(group, i, values[slot++]))
                goto invalid;
    }
    if (!BalanceSetStartBoost(version >= 5U ? values[PARAMETER_V4_COUNT] : 0.0f) ||
        !EditorWrite(EditorConfigGet(parameterPitchSource), 0, values[PARAMETER_V5_COUNT]))
        goto invalid;
    const ParameterGroup* rampGroup = EditorConfigGet(parameterRemoteRamp);
    if (!EditorWrite(rampGroup, 0, values[PARAMETER_V6_COUNT]) ||
        !EditorWrite(rampGroup, 1, values[PARAMETER_V6_COUNT + 1U]))
        goto invalid;
    const ParameterGroup* yawRateGroup = EditorConfigGet(parameterYawRateExtra);
    const ParameterGroup* loop2RampGroup = EditorConfigGet(parameterLoop2Ramp);
    if (!EditorWrite(yawRateGroup, 0, values[PARAMETER_V7_COUNT]) ||
        !EditorWrite(yawRateGroup, 1, values[PARAMETER_V7_COUNT + 1U]) ||
        !EditorWrite(EditorConfigGet(parameterLoop2TurnLead), 0, values[PARAMETER_V8_COUNT]) ||
        !EditorWrite(EditorConfigGet(parameterLoop1GoalDecel), 0, values[PARAMETER_V9_COUNT]) ||
        !EditorWrite(EditorConfigGet(parameterLoop2GoalDecel), 0, values[PARAMETER_V9_COUNT + 1U]) ||
        !EditorWrite(EditorConfigGet(parameterSpeedFeedForward), 0, values[PARAMETER_V10_COUNT]) ||
        !EditorWrite(EditorConfigGet(parameterYawRateFeedForward), 0, values[PARAMETER_V11_COUNT]) ||
        !EditorWrite(loop2RampGroup, 0, values[PARAMETER_V11_COUNT + 1U]) ||
        !EditorWrite(loop2RampGroup, 1, values[PARAMETER_V11_COUNT + 2U]))
        goto invalid;
    isSaved = !wasMigrated;
    wasLoaded = 1;
    savedRevision = EditorGetRevision();
    return 1;

invalid:
    ReporterSet(reporterStore, INV_STORE_DATA);
    return 0;
}
