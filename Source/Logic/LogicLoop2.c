#include "LogicLoop2.h"
#include "Board.h"
#include "Estimator.h"
#include "Tracker.h"
#include "Steering.h"
#include "Motion.h"
#include "Navigator.h"
#include "TrackCalculator.h"
#include "Indicator.h"
#include "Scheduler.h"
#include "Timer.h"
#include "MathUtil.h"
#include "Reporter.h"

#define LOOP2_PERIOD_MS 10U
#define LOOP2_CUE_MS 150U
#define LOOP2_SETTLE_MS 300U
#define LOOP2_LAP_TIME_LIMIT_MS 35000U
#define LOOP2_BRAKE_RESERVE_MS 1000U
#define LOOP2_GREY_MAX_AGE_MS 65U
#define LOOP2_LINE_LOST_MS 500U
#define LOOP2_LINE_CONFIRM_FRAMES 3U


#define LOOP2_DIAG_EARLY_M 0.230625f
#define LOOP2_DIAG_LATE_M 0.219375f
#define LOOP2_EXIT_EARLY_M 0.156637f
#define LOOP2_EXIT_LATE_M 0.193363f
#define LOOP2_EXIT_EARLY_DEG 15.0f
#define LOOP2_EXIT_LATE_DEG 20.0f

#define LOOP2_DIAG_ENTRY_MIN (TRACK_DIAGONAL_LENGTH_M - LOOP2_DIAG_EARLY_M)
#define LOOP2_DIAG_ENTRY_MAX (TRACK_DIAGONAL_LENGTH_M + LOOP2_DIAG_LATE_M)
#define LOOP2_EXIT_MIN_DIST (TRACK_ARC_LENGTH_M - LOOP2_EXIT_EARLY_M)
#define LOOP2_EXIT_MAX_DIST (TRACK_ARC_LENGTH_M + LOOP2_EXIT_LATE_M)
#define LOOP2_EXIT_MIN_YAW (TRACK_ARC_ANGLE_RAD - MATH_DEG2RAD(LOOP2_EXIT_EARLY_DEG))
#define LOOP2_EXIT_MAX_YAW (TRACK_ARC_ANGLE_RAD + MATH_DEG2RAD(LOOP2_EXIT_LATE_DEG))

#define LOOP2_SPEED_STRAIGHT 0.28f
#define LOOP2_SPEED_ARC 0.20f
#define LOOP2_SPEED_ALIGN 0.06f
#define LOOP2_BRAKE_MARGIN 0.25f
#define LOOP2_DEFAULT_LAPS 4.0f
#define LOOP2_STOP_SPEED_EPS 0.03f
#define LOOP2_APPROACH_SPEED 0.05f
#define LOOP2_GOAL_TOLERANCE_M 0.05f
#define LOOP2_STRAIGHT_ALIGN_ANGLE MATH_DEG2RAD(15.0f)
#define LOOP2_ALIGN_ANGLE MATH_DEG2RAD(6.0f)
#define LOOP2_ALIGN_RATE MATH_DEG2RAD(12.0f)
#define LOOP2_ALIGN_TIMEOUT_MS 4000U
#define LOOP2_POINT_RADIUS_M 0.23f

#define LOOP2_TURN_SIGN (-1.0f)
#define LOOP2_CORRECTION_ALPHA 0.25f

static LogicLoop2Route route = { LOOP2_SPEED_STRAIGHT, LOOP2_SPEED_ARC, LOOP2_BRAKE_MARGIN, LOOP2_DEFAULT_LAPS };
static LogicLoop2Data loopData;
static Anchor anchor;
static Tracker tracker;
static Steering steering;
static Navigator navigator;
static uint32_t startTick;
static uint32_t lastTick;
static uint32_t greyFrame;
static uint32_t lineTick;
static uint32_t segmentTick;
static float segmentStartPos;
static float segmentStartYaw;
static float lineCorrection;
static uint8_t lineFrames;
static MotionSettle settle;
static uint8_t isPositionCaptured;
static uint8_t isInitialized;

static uint8_t LogicLoop2GreyReady(const GreyscaleData* grey, uint32_t now)
{
    return grey && grey->isValid && now - grey->tick <= LOOP2_GREY_MAX_AGE_MS;
}

static uint8_t LogicLoop2TargetLaps()
{
    int laps = (int)(route.laps + 0.5f);
    if (laps < 1)
        laps = 1;
    if (laps > 4)
        laps = 4;
    return (uint8_t)laps;
}

static void LogicLoop2EnterSegment(LogicLoop2State state, const EstimatorData* input, uint32_t now, uint8_t triggerCue)
{
    loopData.state = state;
    segmentTick = now;
    segmentStartPos = input->odometry.position;
    segmentStartYaw = input->attitude.yaw;
    loopData.segmentDistance = 0.0f;
    loopData.segmentYaw = 0.0f;
    lineFrames = 0;
    lineTick = now;
    lineCorrection = 0.0f;
    TrackerReset(&tracker);
    if (triggerCue)
        IndicatorTrigger(LOOP2_CUE_MS);
}

static void LogicLoop2Report(ReporterCode code)
{
    if (code == ERR_NONE)
        return;
    ReporterSnapshot snapshot = { .type = reporterSnapshotMotion, .state = (uint8_t)loopData.state, .detail = reporterLoop2 };
    snapshot.data.motion.x = loopData.posX;
    snapshot.data.motion.y = loopData.posY;
    snapshot.data.motion.distance = loopData.segmentDistance;
    snapshot.data.motion.error = loopData.goalError;
    snapshot.data.motion.angle = loopData.segmentYaw;
    ReporterSetSnapshot(reporterLoop2, code, &snapshot);
}

static void LogicLoop2BalanceFailed(ReporterCode code)
{
    LogicLoop2Report(code);
    MotionStopOnFault(LogicLoop2Task);
    loopData.state = loop2Fault;
    loopData.error = code;
    loopData.isActive = 0;
    loopData.isPositionSet = 0;
    loopData.targetSpeed = 0.0f;
    loopData.steeringDuty = 0.0f;
}

static void LogicLoop2Brake(LogicLoop2Error error)
{
    LogicLoop2Report(error);
    loopData.state = loop2Stopping;
    loopData.error = error;
    loopData.isPositionSet = 0;
    settle.isTiming = 0;
}

static void LogicLoop2Command(float speed, float duty)
{
    if (!MotionCommand(speed, duty, &loopData.targetSpeed, &loopData.steeringDuty))
        LogicLoop2BalanceFailed(ERR_L2_COMMAND);
}

static void LogicLoop2UpdateLine(const GreyscaleData* grey)
{
    greyFrame = grey->frame;
    lineCorrection = TrackerUpdateCorrection(&tracker, grey, &lineTick);
    loopData.linePosition = tracker.data.position;
    loopData.isLineDetected = tracker.data.isLineDetected;
}

LogicLoop2Route LogicLoop2GetRoute()
{
    return route;
}

uint8_t LogicLoop2SetRoute(const LogicLoop2Route* config)
{
    if (!config)
        return 0;
    if (!isfinite(config->straightSpeed) || config->straightSpeed < 0.05f || config->straightSpeed > 0.4f ||
        !isfinite(config->arcSpeed) || config->arcSpeed < 0.05f || config->arcSpeed > 0.4f ||
        !isfinite(config->brakeMargin) || config->brakeMargin < 0.0f || config->brakeMargin > 0.5f ||
        !isfinite(config->laps) || config->laps < 1.0f || config->laps > 4.0f)
        return 0;

    route = *config;
    route.laps = (float)((int)(route.laps + 0.5f));
    return 1;
}

uint8_t LogicLoop2Init()
{
    isInitialized = 0;

    if (!TrackerInit(&tracker, NULL) || !SteeringInit(&steering) || !AnchorInit(&anchor))
        return 0;

    loopData = (LogicLoop2Data){0};
    loopData.targetLaps = LogicLoop2TargetLaps();
    isInitialized = 1;
    return 1;
}

void LogicLoop2Arm()
{
    if (!isInitialized || loopData.state != loop2Idle || BalanceGet()->state != balanceStopped)
        return;

    BalanceStart();
    if (BalanceGet()->state != balanceWaiting)
        return;
    ReporterBegin(reporterModeLoop2);
    if (!TaskRegister(LOOP2_PERIOD_MS, LogicLoop2Task))
    {
        ReporterSet(reporterSystem, ERR_SYS_TASK_REGISTER);
        BalanceStop();
        return;
    }
    settle.isTiming = 0;
    isPositionCaptured = 0;
    loopData.state = loop2Waiting;
    loopData.targetLaps = LogicLoop2TargetLaps();
    loopData.isActive = 1;
}

void LogicLoop2Start()
{
    const EstimatorData* input;
    const GreyscaleData* grey;
    uint32_t now;

    if (loopData.state == loop2Idle)
    {
        LogicLoop2Arm();
        return;
    }
    if (!loopData.isActive || BalanceGet()->state != balanceRunning ||
        (loopData.state != loop2Ready && loopData.state != loop2Finished && loopData.state != loop2Fault))
        return;

    input = EstimatorGet();
    grey = GreyscaleGetData();
    now = TimerGetTick();
    if (input->isFault || fabsf(input->odometry.speed) > LOOP2_STOP_SPEED_EPS)
        return;
    loopData.isGreyValid = LogicLoop2GreyReady(grey, now);
    if (!loopData.isGreyValid)
    {
        loopData.error = EXC_L2_GREY;
        LogicLoop2Report(EXC_L2_GREY);
        return;
    }

    if (loopData.state == loop2Finished || loopData.state == loop2Fault)
        ReporterBegin(reporterModeLoop2);

    SteeringReset(&steering);
    NavigatorReset(&navigator, input->odometry.position, input->attitude.yaw);

    greyFrame = grey->frame;
    startTick = now;
    lastTick = now;
    loopData.currentLap = 1U;
    loopData.targetLaps = LogicLoop2TargetLaps();
    loopData.elapsedMs = 0;
    loopData.error = ERR_NONE;
    loopData.posX = 0.0f;
    loopData.posY = 0.0f;
    loopData.isPositionSet = 0;
    loopData.isLineDetected = 0;
    loopData.linePosition = 0.0f;
    loopData.isGoalValid = 0;
    loopData.goalError = 0.0f;
    LogicLoop2EnterSegment(loop2AlignA, input, now, 0);
}

void LogicLoop2Stop()
{
    if (loopData.isActive || loopData.error == ERR_L2_BALANCE)
    {
        BalanceStop();
        IndicatorStop();
    }
    TaskUnregister(LogicLoop2Task);
    loopData = (LogicLoop2Data){0};
    loopData.targetLaps = LogicLoop2TargetLaps();
}

void LogicLoop2Task()
{
    const BalanceData* balance;
    const EstimatorData* input;
    const GreyscaleData* grey;
    SteeringInput steerInput;
    LogicLoop2State state;
    LogicLoop2State next;
    uint32_t now;
    uint32_t elapsed;
    uint32_t maxTimeMs;
    float dt;
    float dist;
    float yawDelta;
    float speed = 0.0f;
    float goalX;
    float goalY;
    float targetYaw;
    float yawErr;
    float distToGoal;
    float arcSign;
    uint8_t isNewFrame;

    if (!loopData.isActive)
        return;

    balance = BalanceGet();
    input = EstimatorGet();
    now = TimerGetTick();
    if (balance->state == balanceStopped || balance->state == balanceFault || input->isFault)
    {
        LogicLoop2BalanceFailed(ERR_L2_BALANCE);
        return;
    }
    if (balance->state != balanceRunning)
        return;

    if (loopData.state == loop2Waiting)
    {
        if (!isPositionCaptured)
        {
            loopData.targetPosition = MotionCapturePosition(&anchor, input->odometry.position, now,
                &loopData.isPositionSet);
            isPositionCaptured = 1;
        }
        if (MotionIsSettled(&settle, input->odometry.speed, LOOP2_STOP_SPEED_EPS, now, LOOP2_SETTLE_MS))
            loopData.state = loop2Ready;
    }

    if (loopData.state == loop2Waiting || loopData.state == loop2Ready || loopData.state == loop2Finished || loopData.state == loop2Fault)
    {
        if (!MotionHold(&anchor, input->odometry.position, now, &loopData.targetSpeed, &loopData.steeringDuty))
            LogicLoop2BalanceFailed(ERR_L2_HOLD);
        return;
    }

    loopData.elapsedMs = now - startTick;
    maxTimeMs = (uint32_t)loopData.targetLaps * LOOP2_LAP_TIME_LIMIT_MS;
    if (loopData.state == loop2Stopping)
    {
        if (!NavigatorUpdate(&navigator, input->odometry.position, input->attitude.yaw))
        {
            LogicLoop2BalanceFailed(ERR_L2_NAVIGATION);
            return;
        }
        loopData.posX = navigator.pose.x;
        loopData.posY = navigator.pose.y;
        if (loopData.isGoalValid)
            loopData.goalError = NavigatorDistanceTo(&navigator, 0.0f, 0.0f);
        if (loopData.elapsedMs >= maxTimeMs && loopData.error == ERR_NONE)
        {
            loopData.error = ERR_L2_TIMEOUT;
            LogicLoop2Report(loopData.error);
        }
        LogicLoop2Command(0.0f, 0.0f);
        if (loopData.isActive && MotionIsSettled(&settle, input->odometry.speed, LOOP2_STOP_SPEED_EPS, now, LOOP2_SETTLE_MS))
        {
            if (loopData.error == ERR_NONE && loopData.goalError > LOOP2_GOAL_TOLERANCE_M)
                loopData.error = ERR_L2_GOAL;
            LogicLoop2Report(loopData.error);
            loopData.targetPosition = MotionCapturePosition(&anchor, input->odometry.position, now,
                &loopData.isPositionSet);
            loopData.state = loopData.error == ERR_NONE ? loop2Finished : loop2Fault;
        }
        return;
    }

    if (loopData.elapsedMs >= maxTimeMs - LOOP2_BRAKE_RESERVE_MS)
        LogicLoop2Brake(ERR_L2_TIMEOUT);
    grey = GreyscaleGetData();
    loopData.isGreyValid = LogicLoop2GreyReady(grey, now);
    if (loopData.state != loop2Stopping && !loopData.isGreyValid)
    {
        loopData.isLineDetected = 0;
        LogicLoop2Brake(EXC_L2_GREY);
    }
    if (loopData.state == loop2Stopping)
    {
        LogicLoop2Command(0.0f, 0.0f);
        return;
    }

    elapsed = now - lastTick;
    if (!elapsed)
        return;
    lastTick = now;
    dt = elapsed * 0.001f;

    if (!NavigatorUpdate(&navigator, input->odometry.position, input->attitude.yaw))
    {
        LogicLoop2BalanceFailed(ERR_L2_NAVIGATION);
        return;
    }
    loopData.posX = navigator.pose.x;
    loopData.posY = navigator.pose.y;

    state = loopData.state;
    dist = input->odometry.position - segmentStartPos;
    loopData.segmentDistance = dist;
    isNewFrame = grey->frame != greyFrame;
    if (isNewFrame)
        LogicLoop2UpdateLine(grey);

    switch (state)
    {
        case loop2AlignA:
        case loop2AlignB:
        case loop2AlignC:
        case loop2AlignD:

            if (state == loop2AlignA || state == loop2AlignB)
            {
                goalX = state == loop2AlignA ? TRACK_STRAIGHT_LENGTH_M : -TRACK_STRAIGHT_LENGTH_M;
                targetYaw = atan2f(LOOP2_TURN_SIGN * TRACK_WIDTH_M, goalX);
                next = state == loop2AlignA ? loop2SegAC : loop2SegBD;
            }
            else
            {
                targetYaw = state == loop2AlignC ? 0.0f : TRACK_ARC_ANGLE_RAD;
                next = state == loop2AlignC ? loop2SegCB : loop2SegDA;
            }
            targetYaw += navigator.baseYaw;
            SteeringSetYawTarget(&steering, targetYaw);
            yawErr = fabsf(SteeringWrapAngle(targetYaw - input->attitude.yaw));
            loopData.segmentYaw = yawErr;
            if (yawErr <= LOOP2_ALIGN_ANGLE && fabsf(input->attitude.yawRate) <= LOOP2_ALIGN_RATE &&
                fabsf(input->odometry.speed) <= LOOP2_STOP_SPEED_EPS)
                LogicLoop2EnterSegment(next, input, now, 0);
            else if (now - segmentTick >= LOOP2_ALIGN_TIMEOUT_MS)
                LogicLoop2Brake(ERR_L2_ALIGN_TIMEOUT);
            break;

        case loop2SegAC:
        case loop2SegBD:
            goalX = state == loop2SegAC ? TRACK_STRAIGHT_LENGTH_M : 0.0f;
            goalY = LOOP2_TURN_SIGN * TRACK_WIDTH_M;
            distToGoal = NavigatorDistanceTo(&navigator, goalX, goalY);

            targetYaw = distToGoal <= LOOP2_POINT_RADIUS_M
                ? navigator.baseYaw + atan2f(goalY, state == loop2SegAC ? TRACK_STRAIGHT_LENGTH_M : -TRACK_STRAIGHT_LENGTH_M)
                : NavigatorHeadingTo(&navigator, goalX, goalY);
            SteeringSetYawTarget(&steering, targetYaw);
            yawErr = fabsf(SteeringWrapAngle(targetYaw - input->attitude.yaw));
            loopData.segmentYaw = yawErr;
            speed = route.straightSpeed;
            if (distToGoal <= fmaxf(route.brakeMargin, LOOP2_POINT_RADIUS_M))
                speed = fminf(route.arcSpeed, speed);
            if (yawErr > LOOP2_STRAIGHT_ALIGN_ANGLE)
                speed = fminf(LOOP2_SPEED_ALIGN, speed);

            if (dist > LOOP2_DIAG_ENTRY_MAX)
                LogicLoop2Brake(ERR_L2_ENTRY);
            else if (isNewFrame)
            {
                lineFrames = dist >= LOOP2_DIAG_ENTRY_MIN && distToGoal <= LOOP2_POINT_RADIUS_M &&
                    loopData.isLineDetected ? lineFrames + 1U : 0U;
                if (lineFrames >= LOOP2_LINE_CONFIRM_FRAMES)
                {
                    NavigatorCorrect(&navigator, goalX, goalY, LOOP2_CORRECTION_ALPHA);
                    LogicLoop2EnterSegment(state == loop2SegAC ? loop2AlignC : loop2AlignD, input, now, 1);
                }
            }
            break;

        case loop2SegCB:
        case loop2SegDA:
            arcSign = state == loop2SegCB ? -LOOP2_TURN_SIGN : LOOP2_TURN_SIGN;
            yawDelta = arcSign * (input->attitude.yaw - segmentStartYaw);
            loopData.segmentYaw = yawDelta;
            speed = route.arcSpeed;
            if (state == loop2SegDA && loopData.currentLap == loopData.targetLaps)
                speed = MotionApproachSpeed(speed, TRACK_ARC_LENGTH_M - dist, route.brakeMargin, LOOP2_APPROACH_SPEED);
            SteeringSetYawRateTarget(&steering,
                arcSign * MathClamp(balance->targetSpeed, 0.0f, speed) / TRACK_ARC_RADIUS_M + lineCorrection);

            goalX = state == loop2SegCB ? TRACK_STRAIGHT_LENGTH_M : 0.0f;
            targetYaw = navigator.baseYaw + (state == loop2SegCB ? TRACK_ARC_ANGLE_RAD : 0.0f);
            yawErr = fabsf(SteeringWrapAngle(targetYaw - input->attitude.yaw));
            distToGoal = NavigatorDistanceTo(&navigator, goalX, 0.0f);
            if (dist > LOOP2_EXIT_MAX_DIST || yawDelta > LOOP2_EXIT_MAX_YAW || now - lineTick > LOOP2_LINE_LOST_MS)
            {
                LogicLoop2Brake(EXC_L2_EXIT);
                break;
            }
            if (isNewFrame)
            {
                lineFrames = dist >= LOOP2_EXIT_MIN_DIST && yawDelta >= LOOP2_EXIT_MIN_YAW &&
                    yawErr <= LOOP2_STRAIGHT_ALIGN_ANGLE && distToGoal <= LOOP2_POINT_RADIUS_M &&
                    !loopData.isLineDetected ? lineFrames + 1U : 0U;
            }
            if (lineFrames < LOOP2_LINE_CONFIRM_FRAMES)
                break;

            if (state == loop2SegCB)
            {
                NavigatorCorrect(&navigator, goalX, 0.0f, LOOP2_CORRECTION_ALPHA);
                LogicLoop2EnterSegment(loop2AlignB, input, now, 1);
            }
            else if (loopData.currentLap < loopData.targetLaps)
            {
                NavigatorCorrect(&navigator, goalX, 0.0f, LOOP2_CORRECTION_ALPHA);
                loopData.currentLap++;
                LogicLoop2EnterSegment(loop2AlignA, input, now, 1);
            }
            else
            {

                loopData.isGoalValid = 1;
                loopData.goalError = distToGoal;
                IndicatorTrigger(LOOP2_CUE_MS);
                LogicLoop2Brake(ERR_NONE);
            }
            break;

        default:
            return;
    }

    if (loopData.state != state)
    {
        LogicLoop2Command(0.0f, 0.0f);
        return;
    }

    steerInput.yaw = input->attitude.yaw;
    steerInput.yawRate = input->attitude.yawRate;
    if (!SteeringUpdate(&steering, &steerInput, dt))
        LogicLoop2BalanceFailed(ERR_L2_STEERING);
    else
        LogicLoop2Command(speed, steering.data.outputDuty);
}

LogicLoop2State LogicLoop2GetState()
{
    return loopData.state;
}

const LogicLoop2Data* LogicLoop2Get()
{
    return &loopData;
}
