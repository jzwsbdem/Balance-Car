#include "Reporter.h"
#include "Critical.h"
#include "Timer.h"
#include <stddef.h>

typedef struct
{
    ReporterSource source;
    ReporterCode code;
    ReporterInfo info;
}
ReporterEntry;

#define REPORTER_ENTRY(source, code, reason, action) { source, code, { #code, reason, action } }
static const ReporterEntry entries[] =
{
    REPORTER_ENTRY(reporterBalance, ERR_BAL_PITCH, "Pitch limit", "Stop, check balance"),
    REPORTER_ENTRY(reporterBalance, ERR_BAL_ROLL, "Roll limit", "Stop, check turning"),
    REPORTER_ENTRY(reporterBalance, EXC_BAL_ESTIMATOR, "Estimator fault", "Stop, check sensors"),
    REPORTER_ENTRY(reporterBalance, INV_BAL_INPUT, "Invalid input", "Stop, inspect data"),
    REPORTER_ENTRY(reporterBalance, INV_BAL_DATA, "Invalid sensor data", "Stop, recalibrate"),
    REPORTER_ENTRY(reporterBalance, ERR_BAL_IMU_TIMEOUT, "IMU data timeout", "Stop, recalibrate"),
    REPORTER_ENTRY(reporterBalance, ERR_BAL_CONTROL_TIMEOUT, "Control timeout", "Stop, inspect tasks"),
    REPORTER_ENTRY(reporterBalance, ERR_BAL_SAFETY_TIMEOUT, "Output timeout", "Stop, inspect tasks"),
    REPORTER_ENTRY(reporterBalance, INV_BAL_CONFIG, "Invalid gains", "Stop, set gains"),
    REPORTER_ENTRY(reporterBalance, ERR_BAL_CALC, "Control calc failed", "Stop, inspect data"),
    REPORTER_ENTRY(reporterBalance, ERR_BAL_MOTOR, "Motor output failed", "Stop, check motors"),
    REPORTER_ENTRY(reporterBalance, ERR_BAL_STOP, "Motor stop failed", "Cut motor power"),
    REPORTER_ENTRY(reporterEstimator, ERR_EST_IMU_READ, "IMU read failed", "Stop, check IMU"),
    REPORTER_ENTRY(reporterEstimator, ERR_EST_IMU_TIMEOUT, "IMU read timeout", "Stop, recalibrate"),
    REPORTER_ENTRY(reporterEstimator, ERR_EST_IMU_START, "IMU request failed", "Stop, check IMU"),
    REPORTER_ENTRY(reporterEstimator, ERR_EST_IMU_RESET, "IMU reset failed", "Stop, check IMU"),
    REPORTER_ENTRY(reporterEstimator, ERR_EST_ENCODER, "Encoder failed", "Stop, check encoder"),
    REPORTER_ENTRY(reporterEstimator, ERR_EST_ODOMETRY, "Odometry failed", "Stop, check config"),
    REPORTER_ENTRY(reporterAttitude, ERR_ATT_UPDATE, "Attitude failed", "Stop, inspect IMU"),
    REPORTER_ENTRY(reporterHold, ERR_HOLD_CALC, "Hold calc failed", "Stop, check gains"),
    REPORTER_ENTRY(reporterHold, ERR_HOLD_COMMAND, "Hold command failed", "Stop, inspect data"),
    REPORTER_ENTRY(reporterLoop1, ERR_L1_BALANCE, "Balance fault", "Stop, check details"),
    REPORTER_ENTRY(reporterLoop1, EXC_L1_GREY, "Grey data exception", "Stop, check grey"),
    REPORTER_ENTRY(reporterLoop1, ERR_L1_ENTRY, "Missed arc entry", "Stop, check track"),
    REPORTER_ENTRY(reporterLoop1, EXC_L1_EXIT, "Arc exit exception", "Stop, check track"),
    REPORTER_ENTRY(reporterLoop1, ERR_L1_TIMEOUT, "Task time limit", "Stop, return to A"),
    REPORTER_ENTRY(reporterLoop1, ERR_L1_GOAL, "Goal error too big", "Stop, check odo"),
    REPORTER_ENTRY(reporterLoop1, ERR_L1_STEERING, "Steering failed", "Stop, check gains"),
    REPORTER_ENTRY(reporterLoop1, ERR_L1_HOLD, "Hold calc failed", "Stop, check gains"),
    REPORTER_ENTRY(reporterLoop1, ERR_L1_COMMAND, "Command failed", "Stop, check details"),
    REPORTER_ENTRY(reporterLoop2, ERR_L2_BALANCE, "Balance fault", "Stop, check details"),
    REPORTER_ENTRY(reporterLoop2, EXC_L2_GREY, "Grey data exception", "Stop, check grey"),
    REPORTER_ENTRY(reporterLoop2, ERR_L2_ENTRY, "Missed arc entry", "Stop, check track"),
    REPORTER_ENTRY(reporterLoop2, EXC_L2_EXIT, "Arc exit exception", "Stop, check track"),
    REPORTER_ENTRY(reporterLoop2, ERR_L2_TIMEOUT, "Task time limit", "Stop, return to A"),
    REPORTER_ENTRY(reporterLoop2, ERR_L2_ALIGN_TIMEOUT, "Align time limit", "Stop, check turning"),
    REPORTER_ENTRY(reporterLoop2, ERR_L2_GOAL, "Goal error too big", "Stop, check odo"),
    REPORTER_ENTRY(reporterLoop2, ERR_L2_NAVIGATION, "Navigation failed", "Stop, inspect data"),
    REPORTER_ENTRY(reporterLoop2, ERR_L2_STEERING, "Steering failed", "Stop, check gains"),
    REPORTER_ENTRY(reporterLoop2, ERR_L2_HOLD, "Hold calc failed", "Stop, check gains"),
    REPORTER_ENTRY(reporterLoop2, ERR_L2_COMMAND, "Command failed", "Stop, check details"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_NO_PATH, "No recorded path", "Record a valid path"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_BALANCE, "Balance fault", "Stop, check details"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_OFF_PATH, "Off recorded path", "Stop, align at A"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_TIMEOUT, "Replay time limit", "Stop, return to A"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_FLASH, "Path storage failed", "Stop, retry storage"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_FULL, "Path buffer full", "Record shorter path"),
    REPORTER_ENTRY(reporterReplay, EXC_RPL_RECORD, "Record interrupted", "Stop, check sensors"),
    REPORTER_ENTRY(reporterReplay, INV_RPL_PATH, "Invalid path", "Record a new path"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_GOAL, "Goal error too big", "Stop, check odo"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_NAVIGATION, "Navigation failed", "Stop, inspect data"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_FOLLOW, "Path follow failed", "Stop, check path"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_STEERING, "Steering failed", "Stop, check gains"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_HOLD, "Hold calc failed", "Stop, check gains"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_COMMAND, "Command failed", "Stop, check details"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_COAST, "Record coast failed", "Stop, check motors"),
    REPORTER_ENTRY(reporterReplay, ERR_RPL_RECORD_TIMEOUT, "Record gap timeout", "Stop, inspect tasks"),
    REPORTER_ENTRY(reporterReplay, INV_RPL_REVERSE, "Reverse in record", "Record forward only"),
    REPORTER_ENTRY(reporterReplay, INV_RPL_TILT, "Record tilt limit", "Record upright"),
    REPORTER_ENTRY(reporterReplay, INV_RPL_DATA, "Invalid record data", "Stop, check sensors"),
    REPORTER_ENTRY(reporterReplay, INV_RPL_STATE, "Bad recording state", "Stop, record again"),
    REPORTER_ENTRY(reporterRemote, ERR_REM_BALANCE, "Balance fault", "Stop, check details"),
    REPORTER_ENTRY(reporterRemote, ERR_REM_STEERING, "Steering failed", "Stop, check gains"),
    REPORTER_ENTRY(reporterRemote, ERR_REM_HOLD, "Hold calc failed", "Stop, check gains"),
    REPORTER_ENTRY(reporterRemote, ERR_REM_COMMAND, "Command failed", "Stop, check details"),
    REPORTER_ENTRY(reporterStore, ERR_STORE_WRITE, "Flash write failed", "Stop, retry storage"),
    REPORTER_ENTRY(reporterStore, ERR_STORE_ERASE, "Flash erase failed", "Stop, retry storage"),
    REPORTER_ENTRY(reporterStore, INV_STORE_DATA, "Invalid stored data", "Check or save again"),
    REPORTER_ENTRY(reporterCalibrator, ERR_CAL_RECOVER, "IMU recovery failed", "Stop, check IMU"),
    REPORTER_ENTRY(reporterCalibrator, ERR_CAL_TIMEOUT, "Calibration timeout", "Keep still, retry"),
    REPORTER_ENTRY(reporterCalibrator, EXC_CAL_ABORT, "Calibration aborted", "Stop, check sensors"),
    REPORTER_ENTRY(reporterSystem, ERR_SYS_HARDWARE_INIT, "Hardware init fail", "Check hardware"),
    REPORTER_ENTRY(reporterSystem, ERR_SYS_MODULE_INIT, "Module init failed", "Check module setup"),
    REPORTER_ENTRY(reporterSystem, ERR_SYS_TASK_REGISTER, "Task register fail", "Check task capacity"),
};
#undef REPORTER_ENTRY

static volatile ReporterData report;
static volatile uint32_t sequence;

static void ReporterLatch(ReporterSource source, ReporterCode code)
{
    if (report.hasError || source == reporterNone || code == ERR_NONE)
        return;
    report.source = source;
    report.code = code;
    report.tick = TimerGetTick();
    report.sequence = ++sequence;
    report.hasError = 1;
}

void ReporterInit()
{
    uint32_t primask = CriticalEnter();
    report = (ReporterData){0};
    sequence = 0;
    CriticalExit(primask);
}

void ReporterBegin(ReporterMode mode)
{
    uint32_t primask = CriticalEnter();
    report = (ReporterData){ .mode = mode, .sequence = sequence };
    CriticalExit(primask);
}

void ReporterClear()
{
    uint32_t primask = CriticalEnter();
    ReporterMode mode = report.mode;
    report = (ReporterData){ .mode = mode, .sequence = sequence };
    CriticalExit(primask);
}

void ReporterSet(ReporterSource source, ReporterCode code)
{
    uint32_t primask = CriticalEnter();
    ReporterLatch(source, code);
    CriticalExit(primask);
}

void ReporterSetSnapshot(ReporterSource source, ReporterCode code, const ReporterSnapshot* snapshot)
{
    if (source == reporterNone || code == ERR_NONE)
        return;
    uint32_t primask = CriticalEnter();
    ReporterLatch(source, code);
    if (report.hasError && !report.hasSnapshot && snapshot && snapshot->type != reporterSnapshotNone)
    {
        report.snapshot = *snapshot;
        report.hasSnapshot = 1;
    }
    CriticalExit(primask);
}

void ReporterGet(ReporterData* data)
{
    if (!data)
        return;
    uint32_t primask = CriticalEnter();
    *data = report;
    CriticalExit(primask);
}

const ReporterInfo* ReporterGetInfo(ReporterSource source, ReporterCode code)
{
    static const ReporterInfo unknown = { "EXC_SYS_UNKNOWN", "Unknown error", "Stop, check details" };
    static const ReporterInfo none = { "ERR_NONE", "No error recorded", "" };
    if (code == ERR_NONE)
        return &none;
    for (uint32_t i = 0; i < sizeof(entries) / sizeof(entries[0]); i++)
        if (entries[i].source == source && entries[i].code == code)
            return &entries[i].info;
    return &unknown;
}
