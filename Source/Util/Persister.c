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


#define PARAMETER_FLASH_VERSION 4U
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
    uint32_t count = version <= 2U ? PARAMETER_LEGACY_COUNT : (version == 3U ? 29U : EDITOR_PARAMETER_COUNT);
    if (length != count * sizeof(float))
        goto invalid;
    for (uint32_t i = count; i < EDITOR_PARAMETER_COUNT; i++)
        values[i] = defaults[i];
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
    isSaved = !wasMigrated;
    wasLoaded = 1;
    savedRevision = EditorGetRevision();
    return 1;

invalid:
    ReporterSet(reporterStore, INV_STORE_DATA);
    return 0;
}
