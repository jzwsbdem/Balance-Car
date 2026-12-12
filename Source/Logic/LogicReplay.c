#include "LogicReplay.h"
#include "Estimator.h"
#include "Steering.h"
#include "Motion.h"
#include "Navigator.h"
#include "Recorder.h"
#include "Indicator.h"
#include "Flash.h"
#include "Scheduler.h"
#include "Timer.h"
#include "MathUtil.h"
#include "Reporter.h"
#include <stddef.h>

#define REPLAY_PERIOD_MS 10U
#define REPLAY_CUE_MS 150U
#define REPLAY_SETTLE_MS 300U
#define REPLAY_MAX_TIME_MS 60000U
#define REPLAY_BRAKE_RESERVE_MS 1000U

#define REPLAY_DEFAULT_SPEED 0.24f
#define REPLAY_DEFAULT_LOOKAHEAD 0.18f
#define REPLAY_DEFAULT_BRAKE_MARGIN 0.25f
#define REPLAY_MIN_APPROACH_SPEED 0.05f
#define REPLAY_ALIGN_SPEED 0.05f
#define REPLAY_ALIGN_ANGLE MATH_DEG2RAD(25.0f)
#define REPLAY_GOAL_RADIUS 0.03f
#define REPLAY_GOAL_TOLERANCE_M 0.05f
#define REPLAY_MAX_CTE 0.35f
#define REPLAY_STOP_SPEED_EPS 0.03f
#define REPLAY_STOP_YAW_RATE_EPS MATH_DEG2RAD(5.0f)
#define REPLAY_FLASH_VERSION 3U
#define REPLAY_LEGACY_MAX_POINTS 256U
#define REPLAY_RECORD_MAX_GAP_MS 100U
#define REPLAY_ATTITUDE_MAX_AGE_MS 30U
#define REPLAY_REVERSE_TOLERANCE_M 0.015f
#define REPLAY_POINT_MAX_GAP_M 0.15f
#define REPLAY_POINT_MAX_ANGLE MATH_DEG2RAD(60.0f)
#define REPLAY_TURN_ANGLE MATH_DEG2RAD(6.0f)
#define REPLAY_TURN_RATE MATH_DEG2RAD(12.0f)
#define REPLAY_RECORD_MAX_TILT MATH_DEG2RAD(30.0f)

typedef struct
{
    uint16_t count;
    uint16_t reserved;
    float stepDistance;
    RecorderPoint points[RECORDER_MAX_POINTS];
}
ReplayFlashPayload;

static LogicReplayConfig config = { REPLAY_DEFAULT_SPEED, REPLAY_DEFAULT_LOOKAHEAD, REPLAY_DEFAULT_BRAKE_MARGIN };
static LogicReplayData replayData;
static Anchor anchor;
static Steering steering;
static Navigator navigator;
static Recorder recorder;
static ReplayFlashPayload flashBuffer;
static uint32_t startTick;
static uint32_t lastTick;
static float recordMaxPosition;
static uint16_t turnIndex;
static MotionSettle settle;
static uint8_t isPositionCaptured;
static uint8_t isCapacityWarned;
static uint8_t isInitialized;

static void LogicReplayReport(ReporterCode code);

static void LogicReplaySyncPathMeta()
{
    replayData.pointCount = recorder.count;
    replayData.totalDistance = recorder.count > 0U ? recorder.points[recorder.count - 1U].distance : 0.0f;
}

static LogicReplayError LogicReplayValidatePath(const RecorderPoint* points, uint16_t count)
{
    if (count < 2U)
        return ERR_RPL_NO_PATH;

    for (uint16_t i = 0; i < count; i++)
    {
        const RecorderPoint* point = &points[i];
        if (!isfinite(point->x) || !isfinite(point->y) || !isfinite(point->yaw) || !isfinite(point->distance))
            return INV_RPL_PATH;
        if (i == 0U)
            continue;

        const RecorderPoint* previous = &points[i - 1U];
        float dx = point->x - previous->x;
        float dy = point->y - previous->y;
        float gap = hypotf(dx, dy);
        float travel = point->distance - previous->distance;
        float heading = atan2f(dy, dx);
        if (travel < 0.0f || !isfinite(gap) || gap > REPLAY_POINT_MAX_GAP_M || travel > REPLAY_POINT_MAX_GAP_M)
            return INV_RPL_PATH;
        if (travel == 0.0f)
        {
            if (gap > 0.0001f || fabsf(point->yaw - previous->yaw) > MATH_PI)
                return INV_RPL_PATH;
        }
        else
        {

            float meanYaw = previous->yaw + 0.5f * (point->yaw - previous->yaw);
            if (gap <= 0.0f || fabsf(point->yaw - previous->yaw) > MATH_PI ||
                fabsf(MathWrapAngle(heading - meanYaw)) > REPLAY_POINT_MAX_ANGLE)
                return INV_RPL_PATH;
        }
    }
    return ERR_NONE;
}

static LogicReplayError LogicReplayRecordSample(const EstimatorData* input, uint32_t now)
{
    if (input->isFault || !input->odometry.isValid || !input->attitude.isValid)
    {
        ReporterSet(reporterReplay, INV_RPL_DATA);
        return EXC_RPL_RECORD;
    }
    if (now - input->attitude.lastTick > REPLAY_ATTITUDE_MAX_AGE_MS || now - lastTick > REPLAY_RECORD_MAX_GAP_MS)
    {
        ReporterSet(reporterReplay, ERR_RPL_RECORD_TIMEOUT);
        return EXC_RPL_RECORD;
    }
    if (!NavigatorUpdate(&navigator, input->odometry.position, input->attitude.yaw))
    {
        ReporterSet(reporterReplay, ERR_RPL_NAVIGATION);
        return EXC_RPL_RECORD;
    }
    if (BalanceGet()->state != balanceStopped || BalanceGet()->isOutputEnabled)
    {
        ReporterSet(reporterReplay, INV_RPL_STATE);
        return INV_RPL_PATH;
    }
    if (fabsf(input->attitude.roll) > REPLAY_RECORD_MAX_TILT || fabsf(input->attitude.pitch) > REPLAY_RECORD_MAX_TILT)
    {
        ReporterSet(reporterReplay, INV_RPL_TILT);
        return INV_RPL_PATH;
    }
    if (input->odometry.position < recordMaxPosition - REPLAY_REVERSE_TOLERANCE_M)
    {
        ReporterSet(reporterReplay, INV_RPL_REVERSE);
        return INV_RPL_PATH;
    }
    recordMaxPosition = fmaxf(recordMaxPosition, input->odometry.position);
    lastTick = now;
    replayData.posX = navigator.pose.x;
    replayData.posY = navigator.pose.y;
    return ERR_NONE;
}

static void LogicReplayEndRecord(LogicReplayError error)
{
    BalanceStop();
    if (BalanceGet()->state != balanceStopped)
        error = ERR_RPL_BALANCE;
    if (error == ERR_NONE && recorder.isFull)
        error = ERR_RPL_FULL;
    if (error == ERR_NONE)
        error = LogicReplayValidatePath(recorder.points, recorder.count);
    LogicReplayReport(error);
    if (error != ERR_NONE && error != ERR_RPL_FULL)
        RecorderClear(&recorder);
    replayData.pathState = error == ERR_NONE ? replayPathValid :
        error == ERR_RPL_FULL ? replayPathCapacity : replayPathIncomplete;
    TaskUnregister(LogicReplayTask);
    replayData.state = replayIdle;
    replayData.isActive = 0;
    replayData.isSavedInFlash = 0;
    replayData.error = error;
    LogicReplaySyncPathMeta();
    IndicatorTrigger(REPLAY_CUE_MS);
}

static void LogicReplayReport(ReporterCode code)
{
    if (code == ERR_NONE)
        return;
    ReporterSnapshot snapshot = { .type = reporterSnapshotMotion, .state = (uint8_t)replayData.state, .detail = reporterReplay };
    snapshot.data.motion.x = replayData.posX;
    snapshot.data.motion.y = replayData.posY;
    snapshot.data.motion.distance = recorder.count > 0U ? recorder.points[recorder.count - 1U].distance : 0.0f;
    snapshot.data.motion.angle = navigator.pose.yaw;
    snapshot.data.motion.error = replayData.goalError;
    snapshot.data.motion.pointCount = recorder.count;
    if (code == ERR_RPL_OFF_PATH)
    {
        uint16_t index = replayData.state == replayTurning ? turnIndex : recorder.cursor;
        snapshot.data.motion.error = NavigatorDistanceTo(&navigator, recorder.points[index].x, recorder.points[index].y);
    }
    ReporterSetSnapshot(reporterReplay, code, &snapshot);
}

static void LogicReplayBalanceFailed(ReporterCode code)
{
    LogicReplayReport(code);
    MotionStopOnFault(LogicReplayTask);
    replayData.state = replayFault;
    replayData.error = code;
    replayData.isActive = 0;
    replayData.isPositionSet = 0;
    replayData.targetSpeed = 0.0f;
    replayData.steeringDuty = 0.0f;
}

static void LogicReplayBrake(LogicReplayError error)
{
    LogicReplayReport(error);
    replayData.state = replayStopping;
    replayData.error = error;
    replayData.isPositionSet = 0;
    settle.isTiming = 0;
}

static void LogicReplayCommand(float speed, float duty)
{
    if (!MotionCommand(speed, duty, &replayData.targetSpeed, &replayData.steeringDuty))
        LogicReplayBalanceFailed(ERR_RPL_COMMAND);
}

static void LogicReplayLoadFromFlash()
{
    uint32_t outLen = 0;
    uint16_t version;
    uint16_t capacity;
    uint32_t expectedSize;
    LogicReplayError error;

    for (version = REPLAY_FLASH_VERSION; version > 0U; version--)
    {
        if (FlashRead(flashSlotPath, version, &flashBuffer, (uint32_t)sizeof(flashBuffer), &outLen))
            break;
    }
    if (version == 0U)
    {
        if (FlashGetStatus(flashSlotPath) != flashEmpty)
        {
            replayData.pathState = replayPathIncomplete;
            replayData.error = INV_RPL_PATH;
            ReporterSet(reporterReplay, INV_RPL_PATH);
        }
        return;
    }


    capacity = version == REPLAY_FLASH_VERSION ? RECORDER_MAX_POINTS : REPLAY_LEGACY_MAX_POINTS;
    expectedSize = (uint32_t)offsetof(ReplayFlashPayload, points) + capacity * (uint32_t)sizeof(RecorderPoint);
    if (outLen != expectedSize || flashBuffer.count > capacity ||
        !isfinite(flashBuffer.stepDistance) || flashBuffer.stepDistance <= 0.0f)
        error = INV_RPL_PATH;
    else
        error = LogicReplayValidatePath(flashBuffer.points, flashBuffer.count);
    if (error != ERR_NONE)
    {
        replayData.pathState = replayPathIncomplete;
        replayData.error = error;
        ReporterSet(reporterReplay, error);
        return;
    }

    recorder.count = flashBuffer.count;
    recorder.stepDistance = flashBuffer.stepDistance;
    recorder.cursor = 0;
    recorder.isTurning = 0;
    recorder.isFull = recorder.count >= RECORDER_MAX_POINTS ? 1U : 0U;
    for (uint16_t i = 0; i < recorder.count; i++)
        recorder.points[i] = flashBuffer.points[i];

    replayData.isSavedInFlash = 1;
    replayData.pathState = replayPathValid;
    LogicReplaySyncPathMeta();
}

LogicReplayConfig LogicReplayGetConfig()
{
    return config;
}

uint8_t LogicReplaySetConfig(const LogicReplayConfig* next)
{
    if (!next)
        return 0;
    if (!isfinite(next->speed) || next->speed < 0.05f || next->speed > 0.4f ||
        !isfinite(next->lookahead) || next->lookahead < 0.10f || next->lookahead > 0.35f ||
        !isfinite(next->brakeMargin) || next->brakeMargin < 0.05f || next->brakeMargin > 0.5f)
        return 0;

    config = *next;
    return 1;
}

uint8_t LogicReplayInit()
{
    isInitialized = 0;
    if (!SteeringInit(&steering) || !AnchorInit(&anchor) || !RecorderInit(&recorder, 0.03f))
        return 0;

    replayData = (LogicReplayData){0};
    LogicReplayLoadFromFlash();
    isInitialized = 1;
    return 1;
}

uint8_t LogicReplayRecordToggle()
{
    const EstimatorData* input;
    LogicReplayError error;
    uint32_t now = TimerGetTick();

    if (!isInitialized)
        return 0;

    if (replayData.state == replayRecording)
    {
        error = LogicReplayRecordSample(EstimatorGet(), now);
        if (error == ERR_NONE && !RecorderFinish(&recorder, &navigator.pose, fabsf(EstimatorGet()->odometry.speed) <= REPLAY_STOP_SPEED_EPS))
            error = recorder.isFull ? ERR_RPL_FULL : EXC_RPL_RECORD;
        LogicReplayEndRecord(error);
        return replayData.error == ERR_NONE;
    }

    if (replayData.state != replayIdle || BalanceGet()->state != balanceStopped)
        return 0;

    input = EstimatorGet();
    if (input->isFault || !input->odometry.isValid || !input->attitude.isValid || !AttitudeGet()->isValid ||
        now - input->attitude.lastTick > REPLAY_ATTITUDE_MAX_AGE_MS)
        return 0;

    NavigatorReset(&navigator, input->odometry.position, input->attitude.yaw);
    if (!navigator.pose.isValid)
        return 0;
    ReporterBegin(reporterModeReplay);
    if (!TaskRegister(REPLAY_PERIOD_MS, LogicReplayTask))
    {
        ReporterSet(reporterSystem, ERR_SYS_TASK_REGISTER);
        return 0;
    }
    if (!BalanceCoast())
    {
        TaskUnregister(LogicReplayTask);
        replayData.error = ERR_RPL_BALANCE;
        return 0;
    }
    RecorderClear(&recorder);
    RecorderAppend(&recorder, &navigator.pose, 1);
    lastTick = now;
    recordMaxPosition = input->odometry.position;
    isCapacityWarned = 0;

    replayData.state = replayRecording;
    replayData.pathState = replayPathRecording;
    replayData.error = ERR_NONE;
    replayData.isActive = 1;
    replayData.isPositionSet = 0;
    replayData.isSavedInFlash = 0;
    replayData.posX = 0.0f;
    replayData.posY = 0.0f;
    replayData.remainingDistance = 0.0f;
    LogicReplaySyncPathMeta();
    IndicatorTrigger(REPLAY_CUE_MS);
    return 1;
}

void LogicReplayArm()
{
    if (!isInitialized || replayData.state != replayIdle || BalanceGet()->state != balanceStopped)
        return;

    if (replayData.pathState != replayPathValid)
    {
        if (replayData.error == ERR_NONE)
            replayData.error = ERR_RPL_NO_PATH;
        return;
    }

    BalanceStart();
    if (BalanceGet()->state != balanceWaiting)
        return;
    ReporterBegin(reporterModeReplay);
    if (!TaskRegister(REPLAY_PERIOD_MS, LogicReplayTask))
    {
        ReporterSet(reporterSystem, ERR_SYS_TASK_REGISTER);
        BalanceStop();
        return;
    }

    settle.isTiming = 0;
    isPositionCaptured = 0;
    replayData.state = replayWaiting;
    replayData.error = ERR_NONE;
    replayData.isActive = 1;
    replayData.isPositionSet = 0;
}

void LogicReplayStart()
{
    const EstimatorData* input;
    uint32_t now;

    if (replayData.state == replayIdle)
    {
        LogicReplayArm();
        return;
    }
    if (!replayData.isActive || BalanceGet()->state != balanceRunning ||
        replayData.state != replayReady)
        return;
    if (replayData.pathState != replayPathValid)
    {
        if (replayData.error == ERR_NONE)
            replayData.error = ERR_RPL_NO_PATH;
        return;
    }

    input = EstimatorGet();
    now = TimerGetTick();
    if (input->isFault)
        return;
    if (fabsf(input->odometry.speed) > REPLAY_STOP_SPEED_EPS ||
        fabsf(input->attitude.yawRate) > REPLAY_STOP_YAW_RATE_EPS)
    {
        settle.isTiming = 0;
        replayData.state = replayWaiting;
        return;
    }

    SteeringReset(&steering);

    NavigatorReset(&navigator, input->odometry.position, input->attitude.yaw);
    RecorderResetFollow(&recorder);
    startTick = now;
    lastTick = now;
    replayData.state = replayRunning;
    replayData.error = ERR_NONE;
    replayData.isPositionSet = 0;
    replayData.elapsedMs = 0;
    replayData.posX = 0.0f;
    replayData.posY = 0.0f;
    replayData.remainingDistance = replayData.totalDistance;
    replayData.isGoalValid = 0;
    replayData.goalError = 0.0f;
    IndicatorTrigger(REPLAY_CUE_MS);
}

void LogicReplayStop()
{
    uint8_t saved = replayData.isSavedInFlash;
    LogicReplayPathState pathState = replayData.pathState;
    LogicReplayError error = replayData.error;

    if (replayData.state == replayRecording)
    {
        LogicReplayRecordToggle();
        return;
    }
    if (replayData.isActive || replayData.error == ERR_RPL_BALANCE)
    {
        BalanceStop();
        IndicatorStop();
    }
    TaskUnregister(LogicReplayTask);
    replayData = (LogicReplayData){0};
    replayData.isSavedInFlash = saved;
    replayData.pathState = pathState;
    if (pathState == replayPathIncomplete || pathState == replayPathCapacity)
        replayData.error = error;
    LogicReplaySyncPathMeta();
}

uint8_t LogicReplaySavePath()
{
    if (!isInitialized || replayData.state != replayIdle || BalanceGet()->state != balanceStopped)
        return 0;
    if (replayData.pathState != replayPathValid)
    {
        if (replayData.error == ERR_NONE)
            replayData.error = ERR_RPL_NO_PATH;
        return 0;
    }

    ReporterBegin(reporterModeReplay);
    flashBuffer.count = recorder.count;
    flashBuffer.reserved = 0U;
    flashBuffer.stepDistance = recorder.stepDistance;
    for (uint16_t i = 0; i < RECORDER_MAX_POINTS; i++)
        flashBuffer.points[i] = i < recorder.count ? recorder.points[i] : (RecorderPoint){0};

    if (!FlashWrite(flashSlotPath, REPLAY_FLASH_VERSION, &flashBuffer, (uint32_t)sizeof(flashBuffer)))
    {
        ReporterSet(reporterStore, ERR_STORE_WRITE);
        replayData.error = ERR_RPL_FLASH;
        return 0;
    }

    replayData.isSavedInFlash = 1;
    replayData.error = ERR_NONE;
    return 1;
}

uint8_t LogicReplayClearPath()
{
    if (!isInitialized || replayData.state != replayIdle || BalanceGet()->state != balanceStopped)
        return 0;

    ReporterBegin(reporterModeReplay);
    if (!FlashErase(flashSlotPath))
    {
        ReporterSet(reporterStore, ERR_STORE_ERASE);
        replayData.error = ERR_RPL_FLASH;
        return 0;
    }
    RecorderClear(&recorder);
    replayData.isSavedInFlash = 0;
    replayData.pathState = replayPathEmpty;
    replayData.error = ERR_NONE;
    LogicReplaySyncPathMeta();
    return 1;
}

void LogicReplayTask()
{
    const BalanceData* balance;
    const EstimatorData* input;
    SteeringInput steerInput;
    RecorderOutput followOut;
    uint32_t now;
    uint32_t elapsed;
    float dt;
    float targetYaw;
    float yawErr;
    float speedCmd;

    if (!replayData.isActive)
        return;

    input = EstimatorGet();
    now = TimerGetTick();

    if (replayData.state == replayRecording)
    {
        LogicReplayError error = LogicReplayRecordSample(input, now);
        if (error != ERR_NONE)
            LogicReplayEndRecord(error);
        else if (!RecorderAppend(&recorder, &navigator.pose, fabsf(input->odometry.speed) <= REPLAY_STOP_SPEED_EPS) || recorder.isFull)
            LogicReplayEndRecord(recorder.isFull ? ERR_RPL_FULL : EXC_RPL_RECORD);
        else
        {
            LogicReplaySyncPathMeta();
            if (!isCapacityWarned && recorder.count >= RECORDER_WARN_POINTS)
            {
                isCapacityWarned = 1;
                IndicatorTrigger(500U);
            }
        }
        return;
    }

    balance = BalanceGet();
    if (balance->state == balanceStopped || balance->state == balanceFault || input->isFault)
    {
        LogicReplayBalanceFailed(ERR_RPL_BALANCE);
        return;
    }
    if (balance->state != balanceRunning)
        return;

    if (replayData.state == replayWaiting || replayData.state == replayReady)
    {
        if (!isPositionCaptured)
        {
            replayData.targetPosition = MotionCapturePosition(&anchor, input->odometry.position, now,
                &replayData.isPositionSet);
            isPositionCaptured = 1;
        }
        if (fabsf(input->attitude.yawRate) > REPLAY_STOP_YAW_RATE_EPS)
        {
            settle.isTiming = 0;
            replayData.state = replayWaiting;
        }
        else
        {
            replayData.state = MotionIsSettled(&settle, input->odometry.speed, REPLAY_STOP_SPEED_EPS, now, REPLAY_SETTLE_MS) ?
                replayReady : replayWaiting;
        }
    }

    if (replayData.state == replayWaiting || replayData.state == replayReady || replayData.state == replayFinished || replayData.state == replayFault)
    {
        if (!MotionHold(&anchor, input->odometry.position, now, &replayData.targetSpeed, &replayData.steeringDuty))
            LogicReplayBalanceFailed(ERR_RPL_HOLD);
        return;
    }

    replayData.elapsedMs = now - startTick;
    if (replayData.state == replayStopping)
    {
        if (!NavigatorUpdate(&navigator, input->odometry.position, input->attitude.yaw))
        {
            LogicReplayBalanceFailed(ERR_RPL_NAVIGATION);
            return;
        }
        replayData.posX = navigator.pose.x;
        replayData.posY = navigator.pose.y;
        if (replayData.isGoalValid)
        {
            const RecorderPoint* goal = &recorder.points[recorder.count - 1U];
            replayData.goalError = NavigatorDistanceTo(&navigator, goal->x, goal->y);
        }
        if (replayData.elapsedMs >= REPLAY_MAX_TIME_MS && replayData.error == ERR_NONE)
        {
            replayData.error = ERR_RPL_TIMEOUT;
            LogicReplayReport(replayData.error);
        }
        LogicReplayCommand(0.0f, 0.0f);
        if (replayData.isActive && MotionIsSettled(&settle, input->odometry.speed, REPLAY_STOP_SPEED_EPS, now, REPLAY_SETTLE_MS))
        {
            if (replayData.error == ERR_NONE && replayData.goalError > REPLAY_GOAL_TOLERANCE_M)
                replayData.error = ERR_RPL_GOAL;
            LogicReplayReport(replayData.error);
            replayData.targetPosition = MotionCapturePosition(&anchor, input->odometry.position, now,
                &replayData.isPositionSet);
            replayData.state = replayData.error == ERR_NONE ? replayFinished : replayFault;
        }
        return;
    }

    if (replayData.elapsedMs >= REPLAY_MAX_TIME_MS - REPLAY_BRAKE_RESERVE_MS)
    {
        LogicReplayBrake(ERR_RPL_TIMEOUT);
        LogicReplayCommand(0.0f, 0.0f);
        return;
    }

    elapsed = now - lastTick;
    if (!elapsed)
        return;
    lastTick = now;
    dt = elapsed * 0.001f;

    if (!NavigatorUpdate(&navigator, input->odometry.position, input->attitude.yaw))
    {
        LogicReplayBalanceFailed(ERR_RPL_NAVIGATION);
        return;
    }
    replayData.posX = navigator.pose.x;
    replayData.posY = navigator.pose.y;

    if (replayData.state == replayTurning)
    {
        const RecorderPoint* point = &recorder.points[turnIndex];
        if (NavigatorDistanceTo(&navigator, point->x, point->y) > REPLAY_MAX_CTE)
        {
            LogicReplayBrake(ERR_RPL_OFF_PATH);
            LogicReplayCommand(0.0f, 0.0f);
            return;
        }
        if (!replayData.isPositionSet)
        {
            LogicReplayCommand(0.0f, 0.0f);
            if (!replayData.isActive || !MotionIsSettled(&settle, input->odometry.speed, REPLAY_STOP_SPEED_EPS, now, REPLAY_SETTLE_MS))
                return;
            replayData.targetPosition = MotionCapturePosition(&anchor, input->odometry.position, now,
                &replayData.isPositionSet);
            settle.isTiming = 0;
        }
        if (!AnchorUpdate(&anchor, input->odometry.position, now))
        {
            LogicReplayBalanceFailed(ERR_RPL_HOLD);
            return;
        }
        targetYaw = navigator.baseYaw + point->yaw;
        yawErr = fabsf(SteeringWrapAngle(targetYaw - input->attitude.yaw));
        if (yawErr > REPLAY_TURN_ANGLE || fabsf(input->attitude.yawRate) > REPLAY_TURN_RATE)
            settle.isTiming = 0;
        else if (MotionIsSettled(&settle, input->odometry.speed, REPLAY_STOP_SPEED_EPS, now, REPLAY_SETTLE_MS))
        {
            recorder.cursor = turnIndex;
            replayData.state = replayRunning;
            replayData.isPositionSet = 0;
            settle.isTiming = 0;
            LogicReplayCommand(0.0f, 0.0f);
            return;
        }
        speedCmd = anchor.pid.output;
    }
    else
    {
        if (!RecorderFollow(&recorder, &navigator.pose, config.lookahead, REPLAY_GOAL_RADIUS, &followOut))
        {
            LogicReplayBrake(ERR_RPL_FOLLOW);
            LogicReplayCommand(0.0f, 0.0f);
            return;
        }
        replayData.remainingDistance = followOut.remainingDist;
        if (followOut.isTurn)
        {
            turnIndex = followOut.cursor;
            replayData.state = replayTurning;
            replayData.isPositionSet = 0;
            settle.isTiming = 0;
            LogicReplayCommand(0.0f, 0.0f);
            return;
        }
        if (followOut.isReached)
        {
            replayData.isGoalValid = 1;
            replayData.goalError = NavigatorDistanceTo(&navigator,
                recorder.points[recorder.count - 1U].x, recorder.points[recorder.count - 1U].y);
            IndicatorTrigger(REPLAY_CUE_MS);
            LogicReplayBrake(ERR_NONE);
            LogicReplayCommand(0.0f, 0.0f);
            return;
        }

        if (followOut.crossTrackError > REPLAY_MAX_CTE)
        {
            LogicReplayBrake(ERR_RPL_OFF_PATH);
            LogicReplayCommand(0.0f, 0.0f);
            return;
        }

        targetYaw = navigator.baseYaw + followOut.targetHeading;
        yawErr = fabsf(SteeringWrapAngle(targetYaw - input->attitude.yaw));

        if (yawErr > REPLAY_ALIGN_ANGLE)
        {
            speedCmd = REPLAY_ALIGN_SPEED;
        }
        else if (followOut.stopDistance < config.brakeMargin)
        {
            speedCmd = MotionApproachSpeed(config.speed, followOut.stopDistance, config.brakeMargin, REPLAY_MIN_APPROACH_SPEED);
        }
        else
        {
            speedCmd = config.speed;
        }
    }

    SteeringSetYawTarget(&steering, targetYaw);
    steerInput.yaw = input->attitude.yaw;
    steerInput.yawRate = input->attitude.yawRate;
    if (!SteeringUpdate(&steering, &steerInput, dt))
        LogicReplayBalanceFailed(ERR_RPL_STEERING);
    else
        LogicReplayCommand(speedCmd, steering.data.outputDuty);
}

LogicReplayState LogicReplayGetState()
{
    return replayData.state;
}

const LogicReplayData* LogicReplayGet()
{
    return &replayData;
}
