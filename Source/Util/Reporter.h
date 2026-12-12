#pragma once
#include <stdint.h>

typedef enum
{
    reporterNone = 0,
    reporterBalance,
    reporterEstimator,
    reporterAttitude,
    reporterHold,
    reporterLoop1,
    reporterLoop2,
    reporterReplay,
    reporterRemote,
    reporterStore,
    reporterCalibrator,
    reporterSystem,
}
ReporterSource;

typedef enum
{
    reporterModeNone = 0,
    reporterModeHold,
    reporterModeLoop1,
    reporterModeLoop2,
    reporterModeReplay,
    reporterModeRemote
}
ReporterMode;


typedef enum
{
    ERR_NONE = 0,

    ERR_BAL_PITCH = 1,
    ERR_BAL_ROLL = 2,
    EXC_BAL_ESTIMATOR = 3,
    INV_BAL_INPUT = 4,
    INV_BAL_DATA = 5,
    ERR_BAL_IMU_TIMEOUT = 6,
    ERR_BAL_CONTROL_TIMEOUT = 7,
    ERR_BAL_SAFETY_TIMEOUT = 8,
    INV_BAL_CONFIG = 9,
    ERR_BAL_CALC = 10,
    ERR_BAL_MOTOR = 11,
    ERR_BAL_STOP = 12,

    ERR_EST_IMU_READ = 1,
    ERR_EST_IMU_TIMEOUT = 2,
    ERR_EST_IMU_START = 3,
    ERR_EST_IMU_RESET = 4,
    ERR_EST_ENCODER = 5,
    ERR_EST_ODOMETRY = 6,

    ERR_ATT_UPDATE = 1,

    ERR_HOLD_CALC = 1,
    ERR_HOLD_COMMAND = 2,

    ERR_L1_BALANCE = 1,
    EXC_L1_GREY = 2,
    ERR_L1_ENTRY = 3,
    EXC_L1_EXIT = 4,
    ERR_L1_TIMEOUT = 5,
    ERR_L1_GOAL = 6,
    ERR_L1_STEERING = 7,
    ERR_L1_HOLD = 8,
    ERR_L1_COMMAND = 9,

    ERR_L2_BALANCE = 1,
    EXC_L2_GREY = 2,
    ERR_L2_ENTRY = 3,
    EXC_L2_EXIT = 4,
    ERR_L2_TIMEOUT = 5,
    ERR_L2_ALIGN_TIMEOUT = 6,
    ERR_L2_GOAL = 7,
    ERR_L2_NAVIGATION = 8,
    ERR_L2_STEERING = 9,
    ERR_L2_HOLD = 10,
    ERR_L2_COMMAND = 11,

    ERR_RPL_NO_PATH = 1,
    ERR_RPL_BALANCE = 2,
    ERR_RPL_OFF_PATH = 3,
    ERR_RPL_TIMEOUT = 4,
    ERR_RPL_FLASH = 5,
    ERR_RPL_FULL = 6,
    EXC_RPL_RECORD = 7,
    INV_RPL_PATH = 8,
    ERR_RPL_GOAL = 9,
    ERR_RPL_NAVIGATION = 10,
    ERR_RPL_FOLLOW = 11,
    ERR_RPL_STEERING = 12,
    ERR_RPL_HOLD = 13,
    ERR_RPL_COMMAND = 14,
    ERR_RPL_COAST = 15,
    ERR_RPL_RECORD_TIMEOUT = 16,
    INV_RPL_REVERSE = 17,
    INV_RPL_TILT = 18,
    INV_RPL_DATA = 19,
    INV_RPL_STATE = 20,

    ERR_REM_BALANCE = 1,
    ERR_REM_STEERING = 2,
    ERR_REM_HOLD = 3,
    ERR_REM_COMMAND = 4,

    ERR_STORE_WRITE = 1,
    ERR_STORE_ERASE = 2,
    INV_STORE_DATA = 3,

    ERR_CAL_RECOVER = 1,
    ERR_CAL_TIMEOUT = 2,
    EXC_CAL_ABORT = 3,

    ERR_SYS_HARDWARE_INIT = 1,
    ERR_SYS_MODULE_INIT = 2,
    ERR_SYS_TASK_REGISTER = 3,
}
ReporterCode;

typedef enum
{
    reporterSnapshotNone = 0,
    reporterSnapshotControl,
    reporterSnapshotMotion,
    reporterSnapshotSystem
}
ReporterSnapshotType;

typedef enum
{
    reporterObjectNone = 0,
    reporterObjectMotion,
    reporterObjectEstimator,
    reporterObjectMenu,
    reporterObjectConsole,
    reporterObjectBalance,
    reporterObjectHold,
    reporterObjectLoop1,
    reporterObjectLoop2,
    reporterObjectReplay,
    reporterObjectRemote,
    reporterObjectMotorLeft,
    reporterObjectMotorRight,
    reporterObjectEncoderLeft,
    reporterObjectEncoderRight,
    reporterObjectImu,
    reporterObjectWatchdog
}
ReporterObject;

typedef struct
{
    float pitch, roll, pitchRate;
    float speed, targetSpeed;
    float leftDuty, rightDuty;
    uint32_t attitudeAgeMs, outputAgeMs;
    uint8_t isDataValid;

    uint8_t motorFlags;
}
ReporterControlData;

typedef struct
{
    float x, y, distance, error, angle;
    uint16_t pointCount;
}
ReporterMotionData;

typedef struct
{
    ReporterSnapshotType type;
    uint8_t state;

    uint8_t detail;
    union
    {
        ReporterControlData control;
        ReporterMotionData motion;
    } data;
}
ReporterSnapshot;

typedef struct
{
    ReporterSource source;
    ReporterCode code;
    ReporterMode mode;
    uint32_t tick;  
    uint32_t sequence;
    uint8_t hasError;
    uint8_t hasSnapshot;
    ReporterSnapshot snapshot;
}
ReporterData;

typedef struct
{
    const char* name;
    const char* reason;
    const char* action;
}
ReporterInfo;

void ReporterInit();

void ReporterBegin(ReporterMode mode);
void ReporterSet(ReporterSource source, ReporterCode code);

void ReporterSetSnapshot(ReporterSource source, ReporterCode code, const ReporterSnapshot* snapshot);
void ReporterGet(ReporterData* data);

void ReporterClear();
const ReporterInfo* ReporterGetInfo(ReporterSource source, ReporterCode code);
