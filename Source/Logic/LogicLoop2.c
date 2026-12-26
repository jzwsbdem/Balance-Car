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

#define LOOP2_PERIOD_MS 5U
#define LOOP2_CUE_MS 150U
#define LOOP2_SETTLE_MS 300U
#define LOOP2_LAP_TIME_LIMIT_MS 35000U
#define LOOP2_BRAKE_RESERVE_MS 1000U
#define LOOP2_GREY_MAX_AGE_MS 65U
#define LOOP2_LINE_CONFIRM_FRAMES 3U
#define LOOP2_ENTRY_CONFIRM_FRAMES 2U
#define LOOP2_FINAL_EXIT_CONFIRM_FRAMES 2U
#define LOOP2_SENSOR_OFFSET_M 0.070f
#define LOOP2_RECOVERY_MS 600U
#define LOOP2_RECOVERY_DIST_M 0.10f
#define LOOP2_RECOVERY_SPEED 0.12f
#define LOOP2_RECOVERY_YAW_RATE 1.4f
#define LOOP2_SEARCH_SPEED 0.16f
#define LOOP2_SEARCH_YAW_RATE 1.6f
#define LOOP2_SEARCH_TRIGGER_M (-0.02f)
#define LOOP2_LINE_SIDE_MIN 0.12f
#define LOOP2_LINE_EXIT_CENTER 0.30f
#define LOOP2_ROLLING_EXIT_RADIUS_M 0.12f
#define LOOP2_ROLLING_EXIT_ANGLE MATH_DEG2RAD(12.0f)
#define LOOP2_STEERING_BLEND_S 0.025f

#define LOOP2_DIAG_EARLY_M 0.25f
#define LOOP2_DIAG_LATE_M 0.32f
#define LOOP2_DIAG_LOOKAHEAD_M 0.10f
#define LOOP2_DIAG_LATERAL_GAIN 2.0f
#define LOOP2_DIAG_MIN_STANLEY_SPEED 0.20f
#define LOOP2_BRAKE_LAG_S 0.20f
#define LOOP2_BRAKE_ENVELOPE_SCALE 0.85f
#define LOOP2_ARC_ENTRY_BLEND_M 0.12f
#define LOOP2_ARC_JOIN_M 0.080f
#define LOOP2_MIN_SPEED 0.05f
#define LOOP2_MAX_SPEED 1.20f
#define LOOP2_MIN_RAMP 0.20f
#define LOOP2_MAX_RAMP 3.00f
#define LOOP2_EXIT_EARLY_M 0.156637f
#define LOOP2_EXIT_LATE_M 0.193363f
#define LOOP2_EXIT_EARLY_DEG 15.0f
#define LOOP2_EXIT_LATE_DEG 20.0f

#define LOOP2_EXIT_MIN_DIST (TRACK_ARC_LENGTH_M - LOOP2_EXIT_EARLY_M)
#define LOOP2_EXIT_MAX_DIST (TRACK_ARC_LENGTH_M + LOOP2_EXIT_LATE_M)
#define LOOP2_EXIT_MIN_YAW (TRACK_ARC_ANGLE_RAD - MATH_DEG2RAD(LOOP2_EXIT_EARLY_DEG))
#define LOOP2_EXIT_MAX_YAW (TRACK_ARC_ANGLE_RAD + MATH_DEG2RAD(LOOP2_EXIT_LATE_DEG))
#define LOOP2_FINAL_EXIT_MIN_DIST 0.95f
#define LOOP2_FINAL_EXIT_MIN_YAW MATH_DEG2RAD(120.0f)
#define LOOP2_FINAL_EXIT_RADIUS_M 0.40f

#define LOOP2_SPEED_STRAIGHT 0.28f
#define LOOP2_SPEED_ARC 0.20f
#define LOOP2_SPEED_ALIGN 0.06f
#define LOOP2_BRAKE_MARGIN 0.25f
#define LOOP2_DEFAULT_LAPS 4.0f
#define LOOP2_DEFAULT_TURN_LEAD_M 0.15f
#define LOOP2_STOP_SPEED_EPS 0.03f
#define LOOP2_APPROACH_SPEED 0.05f
#define LOOP2_GOAL_TOLERANCE_M 0.05f
#define LOOP2_STRAIGHT_ALIGN_ANGLE MATH_DEG2RAD(15.0f)
#define LOOP2_ENTRY_ALIGN_ANGLE MATH_DEG2RAD(25.0f)
#define LOOP2_FINAL_EXIT_ALIGN_ANGLE MATH_DEG2RAD(35.0f)
#define LOOP2_SEARCH_ALIGN_ANGLE MATH_DEG2RAD(45.0f)
#define LOOP2_ALIGN_ANGLE MATH_DEG2RAD(6.0f)
#define LOOP2_ALIGN_RATE MATH_DEG2RAD(12.0f)
#define LOOP2_ALIGN_TIMEOUT_MS 4000U
#define LOOP2_POINT_RADIUS_M 0.28f

#define LOOP2_TURN_SIGN (-1.0f)
#define LOOP2_CORRECTION_ALPHA_X 0.50f
#define LOOP2_CORRECTION_ALPHA_Y_ENTRY 0.75f
#define LOOP2_CORRECTION_ALPHA_Y_EXIT 0.90f
#define LOOP2_CORRECTION_ALPHA_YAW 0.45f
#define LOOP2_CORRECTION_MAX_YAW MATH_DEG2RAD(12.0f)

static LogicLoop2Route route =
{
    LOOP2_SPEED_STRAIGHT, LOOP2_SPEED_ARC, LOOP2_BRAKE_MARGIN, LOOP2_DEFAULT_LAPS,
    LOOP2_DEFAULT_TURN_LEAD_M, MOTION_DEFAULT_GOAL_DECEL,
    BALANCE_DEFAULT_ACCEL, BALANCE_DEFAULT_DECEL
};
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
static float arcEntrySpeed;
static TrackDiagonal diagonal;
static float lineCorrection;
static float feedForwardYawRate;
static float lastLinePosition;
static float recoveryStartPos;
static float recoveryYawRate;
static uint32_t recoveryTick;
static uint8_t lineFrames;
static uint8_t recoveryFrames;
static uint8_t hasLine;
static uint8_t isRecovering;
static uint8_t isEntrySearching;
static uint8_t segmentHadRecovery;
static MotionSettle settle;
static MotionParking parking;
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
    hasLine = state == loop2SegCB || state == loop2SegDA;
    isRecovering = 0;
    isEntrySearching = 0;
    segmentHadRecovery = 0;
    if (!hasLine)
    {
        lineTick = now;
        lineCorrection = 0.0f;
        lastLinePosition = 0.0f;
        TrackerReset(&tracker);
    }
    loopData.state = state;
    segmentTick = now;
    segmentStartPos = input->odometry.position;
    segmentStartYaw = input->attitude.yaw;
    loopData.segmentDistance = 0.0f;
    loopData.segmentYaw = 0.0f;
    lineFrames = 0;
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
    float accel = route.accel;
    float decel = route.cornerDecel;
    if (loopData.state == loop2Stopping)
    {
        accel = BALANCE_DEFAULT_ACCEL;
        decel = MotionParkDecel(loopData.error == ERR_NONE ? route.goalDecel : MOTION_DEFAULT_GOAL_DECEL, BalanceGet());
        duty = MotionParkSteering(loopData.steeringDuty);
    }
    else if (loopData.state == loop2SegDA && parking.brakeDistance > 0.0f)
    {
        accel = BALANCE_DEFAULT_ACCEL;
        decel = MotionParkDecel(route.goalDecel, BalanceGet());
    }

    if (!BalanceSetSpeedWithRamp(speed, accel, decel) || !BalanceSetSteering(duty))
    {
        LogicLoop2BalanceFailed(ERR_L2_COMMAND);
        return;
    }
    loopData.targetSpeed = speed;
    loopData.steeringDuty = duty;
}

static void LogicLoop2UpdateLine(const GreyscaleData* grey)
{
    greyFrame = grey->frame;
    lineCorrection = TrackerUpdateCorrection(&tracker, grey, &lineTick);
    loopData.linePosition = tracker.data.position;
    loopData.isLineDetected = tracker.data.isLineDetected;
}

static uint8_t LogicLoop2RecoverLine(float pos, uint32_t now, uint8_t isNewFrame, ReporterCode error,
                                    float* speed, float* yawRate)
{
    if (!isRecovering)
    {
        if (loopData.isLineDetected)
        {
            hasLine = 1;
            lastLinePosition = loopData.linePosition;
            return 0;
        }
        if (!hasLine)
            return 0;

        isRecovering = 1;
        segmentHadRecovery = 1;
        recoveryFrames = 0;
        recoveryStartPos = pos;
        recoveryTick = now;
        recoveryYawRate = fabsf(lastLinePosition) >= LOOP2_LINE_SIDE_MIN ?
            copysignf(LOOP2_RECOVERY_YAW_RATE, -lastLinePosition) : *yawRate;
    }

    if (isNewFrame)
        recoveryFrames = loopData.isLineDetected ? recoveryFrames + 1U : 0U;
    if (recoveryFrames >= LOOP2_LINE_CONFIRM_FRAMES)
    {
        isRecovering = 0;
        lastLinePosition = loopData.linePosition;
        return 0;
    }
    if (now - recoveryTick >= LOOP2_RECOVERY_MS || fabsf(pos - recoveryStartPos) >= LOOP2_RECOVERY_DIST_M)
        LogicLoop2Brake(error);

    *speed = fminf(*speed, LOOP2_RECOVERY_SPEED);
    float blend = (float)recoveryFrames / LOOP2_LINE_CONFIRM_FRAMES;
    *yawRate = recoveryYawRate + blend * (*yawRate - recoveryYawRate);
    return 1;
}

static float LogicLoop2Blend(float value)
{
    float ratio = MathClamp(value, 0.0f, 1.0f);
    return ratio * ratio * (3.0f - 2.0f * ratio);
}

static void LogicLoop2CorrectPose(float refX, float refY, float alphaX, float alphaY)
{
    NavigatorCorrect(&navigator, refX, navigator.pose.y, alphaX);
    NavigatorCorrect(&navigator, navigator.pose.x, refY, alphaY);
}

static void LogicLoop2CorrectExitPose(float goalX, float arcSign, float exitBaseLocalYaw, float speed)
{
    float confirmDist = fmaxf(0.0f, speed) * ((float)LOOP2_LINE_CONFIRM_FRAMES * 0.01f);
    float axleBack = fmaxf(0.0f, LOOP2_SENSOR_OFFSET_M - confirmDist);
    float leadAngle = asinf(MathClamp(axleBack / TRACK_ARC_RADIUS_M, 0.0f, 0.5f));
    float expectedLocalYaw = exitBaseLocalYaw - arcSign * leadAngle;

    if (!segmentHadRecovery && fabsf(lastLinePosition) <= LOOP2_LINE_EXIT_CENTER &&
        fabsf(SteeringWrapAngle(navigator.pose.yaw - expectedLocalYaw)) <= LOOP2_CORRECTION_MAX_YAW)
        NavigatorCorrectYaw(&navigator, expectedLocalYaw, LOOP2_CORRECTION_ALPHA_YAW);

    float refX = goalX - axleBack * cosf(navigator.pose.yaw);
    float refY = -axleBack * sinf(navigator.pose.yaw);
    LogicLoop2CorrectPose(refX, refY, LOOP2_CORRECTION_ALPHA_X, LOOP2_CORRECTION_ALPHA_Y_EXIT);
}

static uint8_t LogicLoop2CanLeaveArc(float dist, float yawDelta, float distToGoal, float yawError, uint8_t isFinalArc)
{
    if (loopData.isLineDetected)
        return 0;

    if (isFinalArc)
        return dist >= LOOP2_FINAL_EXIT_MIN_DIST && yawDelta >= LOOP2_FINAL_EXIT_MIN_YAW &&
            yawError <= LOOP2_FINAL_EXIT_ALIGN_ANGLE && distToGoal <= LOOP2_FINAL_EXIT_RADIUS_M;

    if (dist < LOOP2_EXIT_MIN_DIST)
        return 0;

    if (distToGoal <= LOOP2_ROLLING_EXIT_RADIUS_M && yawError <= LOOP2_ROLLING_EXIT_ANGLE)
        return 1;

    return fabsf(lastLinePosition) <= LOOP2_LINE_EXIT_CENTER && yawDelta >= LOOP2_EXIT_MIN_YAW &&
        yawError <= LOOP2_STRAIGHT_ALIGN_ANGLE && distToGoal <= LOOP2_POINT_RADIUS_M;
}

static float LogicLoop2TurnToPoint(float targetX, float targetY, float speed, float* yawError)
{
    float targetYaw = NavigatorHeadingTo(&navigator, targetX, targetY);
    float distance = NavigatorDistanceTo(&navigator, targetX, targetY);
    *yawError = SteeringWrapAngle(targetYaw - navigator.baseYaw - navigator.pose.yaw);
    return 2.0f * speed * sinf(MathClamp(*yawError, -MATH_PI / 2.0f, MATH_PI / 2.0f)) /
        fmaxf(distance, LOOP2_DIAG_LOOKAHEAD_M);
}

static float LogicLoop2LeadTurn(float remaining, float goalX, float goalY, float direction, float speed, float yawRate)
{
    if (route.turnLead <= 0.0f || remaining >= route.turnLead)
        return yawRate;

    float angle = LOOP2_DIAG_LOOKAHEAD_M / TRACK_ARC_RADIUS_M;
    float targetX = goalX + direction * TRACK_ARC_RADIUS_M * sinf(angle);
    float targetY = goalY + copysignf(TRACK_ARC_RADIUS_M * (1.0f - cosf(angle)),
        goalY < 0.0f ? 1.0f : -1.0f);
    float yawError;
    float previewRate = LogicLoop2TurnToPoint(targetX, targetY, speed, &yawError);
    float blend = LogicLoop2Blend(1.0f - remaining / route.turnLead);
    return yawRate + blend * (previewRate - yawRate);
}

static float LogicLoop2FollowDiagonal(float speed, const TrackDiagonalPoint* point, float* yawError)
{
    float yawKp = 2.5f;
    float lateralError = (navigator.pose.x - point->x) * (-sinf(point->heading)) +
        (navigator.pose.y - point->y) * cosf(point->heading);
    float stanleySpeed = fmaxf(speed, LOOP2_DIAG_MIN_STANLEY_SPEED);
    float targetLocalYaw = point->heading - atan2f(LOOP2_DIAG_LATERAL_GAIN * lateralError, stanleySpeed);

    SteeringGetSharedYawKp(&yawKp);
    *yawError = SteeringWrapAngle(targetLocalYaw - navigator.pose.yaw);
    return speed * point->curvature + yawKp * (*yawError);
}

LogicLoop2Route LogicLoop2GetRoute()
{
    return route;
}

uint8_t LogicLoop2SetRoute(const LogicLoop2Route* config)
{
    if (!config)
        return 0;
    if (!isfinite(config->straightSpeed) || config->straightSpeed < LOOP2_MIN_SPEED || config->straightSpeed > LOOP2_MAX_SPEED ||
        !isfinite(config->arcSpeed) || config->arcSpeed < LOOP2_MIN_SPEED || config->arcSpeed > LOOP2_MAX_SPEED ||
        !isfinite(config->brakeMargin) || config->brakeMargin < 0.0f ||
        !isfinite(config->laps) || config->laps < 1.0f || config->laps > 4.0f ||
        !isfinite(config->turnLead) || config->turnLead < 0.0f ||
        !isfinite(config->goalDecel) || config->goalDecel < 0.01f ||
        !isfinite(config->accel) || config->accel < LOOP2_MIN_RAMP || config->accel > LOOP2_MAX_RAMP ||
        !isfinite(config->cornerDecel) || config->cornerDecel < LOOP2_MIN_RAMP || config->cornerDecel > LOOP2_MAX_RAMP)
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
    diagonal = TrackDiagonalCalculate();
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
    feedForwardYawRate = 0.0f;
    NavigatorReset(&navigator, input->odometry.position, input->attitude.yaw);
    parking = (MotionParking){0};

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
    feedForwardYawRate = 0.0f;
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
    float direction;
    float arcEntryYaw;
    float remaining;
    float blend;
    float steerSpeed;
    float targetYawRate = 0.0f;
    float lineTerm = 0.0f;
    uint8_t isNewFrame;
    uint8_t canFindLine;
    uint8_t isLeavingArc;
    uint8_t isFinalArc;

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
            loopData.targetPosition = MotionCapturePosition(&anchor, input->odometry.position, now, &loopData.isPositionSet);
            isPositionCaptured = 1;
        }
        if (!MotionHold(&anchor, input->odometry.position, now, &loopData.targetSpeed, &loopData.steeringDuty))
            LogicLoop2BalanceFailed(ERR_L2_HOLD);
        else if (MotionIsSettled(&settle, input->odometry.speed, LOOP2_STOP_SPEED_EPS, now, LOOP2_SETTLE_MS))
        {
            MotionCaptureHeading(&steering, input->attitude.yaw, now, &lastTick);
            loopData.state = loop2Ready;
        }
        return;
    }

    if (loopData.state == loop2Ready || loopData.state == loop2Finished || loopData.state == loop2Fault)
    {
        if (!MotionHoldPose(&anchor, &steering, input, now, &lastTick, &loopData.targetSpeed, &loopData.steeringDuty))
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
        if (loopData.isActive && MotionParkIsSettled(&settle, input, LOOP2_STOP_SPEED_EPS, now, LOOP2_SETTLE_MS))
        {
            if (loopData.error == ERR_NONE && loopData.goalError > LOOP2_GOAL_TOLERANCE_M)
                loopData.error = ERR_L2_GOAL;
            LogicLoop2Report(loopData.error);
            loopData.targetPosition = MotionCapturePose(&anchor, &steering, input, now, &lastTick, &loopData.isPositionSet);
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
            targetYaw = navigator.baseYaw;
            SteeringSetYawTarget(&steering, targetYaw);
            yawErr = fabsf(SteeringWrapAngle(targetYaw - input->attitude.yaw));
            loopData.segmentYaw = yawErr;
            if (yawErr <= LOOP2_ALIGN_ANGLE && fabsf(input->attitude.yawRate) <= LOOP2_ALIGN_RATE &&
                fabsf(input->odometry.speed) <= LOOP2_STOP_SPEED_EPS)
                LogicLoop2EnterSegment(loop2SegAC, input, now, 0);
            else if (now - segmentTick >= LOOP2_ALIGN_TIMEOUT_MS)
                LogicLoop2Brake(ERR_L2_ALIGN_TIMEOUT);
            break;

        case loop2SegAC:
        case loop2SegBD:
        {
            float sensorX = navigator.pose.x + LOOP2_SENSOR_OFFSET_M * cosf(navigator.pose.yaw);
            float sensorRemaining;
            float entryAlignLimit;

            goalX = state == loop2SegAC ? TRACK_STRAIGHT_LENGTH_M : 0.0f;
            goalY = -TRACK_WIDTH_M;
            direction = state == loop2SegAC ? 1.0f : -1.0f;
            arcEntryYaw = navigator.baseYaw + (state == loop2SegAC ? 0.0f : TRACK_ARC_ANGLE_RAD);
            distToGoal = NavigatorDistanceTo(&navigator, goalX, goalY);
            remaining = direction * (goalX - navigator.pose.x);
            sensorRemaining = direction * (goalX - sensorX);
            if (!isEntrySearching && !hasLine && !loopData.isLineDetected &&
                dist >= diagonal.length - LOOP2_DIAG_EARLY_M && sensorRemaining <= LOOP2_SEARCH_TRIGGER_M)
                isEntrySearching = 1;
            canFindLine = dist >= diagonal.length - LOOP2_DIAG_EARLY_M &&
                (distToGoal <= LOOP2_POINT_RADIUS_M || isEntrySearching);
            if (isNewFrame)
            {
                if (!canFindLine || !loopData.isLineDetected)
                    lineFrames = 0;
                else if (lineFrames < LOOP2_ENTRY_CONFIRM_FRAMES)
                    lineFrames++;
            }

            TrackDiagonalPoint diagPoint = TrackDiagonalProject(&diagonal, navigator.pose.x, navigator.pose.y,
                direction, route.turnLead);
            float actualSpeed = fmaxf(input->odometry.speed, 0.05f);
            float remainingBrake = fmaxf(0.0f, diagonal.length * (1.0f - diagPoint.u) -
                LOOP2_SENSOR_OFFSET_M - LOOP2_BRAKE_LAG_S * fmaxf(input->odometry.speed, 0.0f));
            if (route.straightSpeed > route.arcSpeed)
            {
                float brakeSpeed = sqrtf(route.arcSpeed * route.arcSpeed +
                    2.0f * (LOOP2_BRAKE_ENVELOPE_SCALE * route.cornerDecel) * remainingBrake);
                speed = fminf(route.straightSpeed, brakeSpeed);
            }
            else
                speed = route.straightSpeed;
            steerSpeed = actualSpeed;
            arcSign = direction;
            if (isEntrySearching)
            {
                speed = fminf(speed, LOOP2_SEARCH_SPEED);
                if (loopData.isLineDetected)
                {
                    targetYawRate = arcSign * actualSpeed / TRACK_ARC_RADIUS_M;
                    lineTerm = lineCorrection;
                }
                else
                {
                    targetYawRate = arcSign * LOOP2_SEARCH_YAW_RATE;
                    lineTerm = 0.0f;
                }
            }
            else
            {
                targetYawRate = LogicLoop2FollowDiagonal(steerSpeed, &diagPoint, &yawErr);
                loopData.segmentYaw = fabsf(yawErr);
                blend = LogicLoop2Blend((loopData.segmentYaw - LOOP2_STRAIGHT_ALIGN_ANGLE) / MATH_DEG2RAD(40.0f));
                speed += blend * (fminf(speed, LOOP2_SPEED_ALIGN) - speed);

                blend = LogicLoop2Blend(1.0f - distToGoal / LOOP2_POINT_RADIUS_M) *
                    ((float)lineFrames / LOOP2_ENTRY_CONFIRM_FRAMES);
                targetYawRate += blend * (arcSign * actualSpeed /
                    TRACK_ARC_RADIUS_M - targetYawRate);
                lineTerm = blend * lineCorrection;

                if ((canFindLine || hasLine) && LogicLoop2RecoverLine(dist, now, isNewFrame,
                    ERR_L2_ENTRY, &speed, &targetYawRate))
                {
                    lineTerm = 0.0f;
                    break;
                }
            }
            if (dist > diagonal.length + LOOP2_DIAG_LATE_M)
            {
                LogicLoop2Brake(ERR_L2_ENTRY);
                break;
            }

            entryAlignLimit = isEntrySearching ? LOOP2_SEARCH_ALIGN_ANGLE : LOOP2_ENTRY_ALIGN_ANGLE;
            if (lineFrames >= LOOP2_ENTRY_CONFIRM_FRAMES && sensorRemaining <= LOOP2_ARC_JOIN_M &&
                fabsf(SteeringWrapAngle(arcEntryYaw - input->attitude.yaw)) <= entryAlignLimit)
            {
                float refX = goalX - LOOP2_SENSOR_OFFSET_M * cosf(navigator.pose.yaw);
                float refY = goalY - LOOP2_SENSOR_OFFSET_M * sinf(navigator.pose.yaw);
                arcEntrySpeed = speed;
                if (isEntrySearching)
                    LogicLoop2CorrectPose(refX, refY, 0.20f, 0.35f);
                else
                    LogicLoop2CorrectPose(refX, refY, LOOP2_CORRECTION_ALPHA_X, LOOP2_CORRECTION_ALPHA_Y_ENTRY);
                state = state == loop2SegAC ? loop2SegCB : loop2SegDA;
                LogicLoop2EnterSegment(state, input, now, 1);
            }
            break;
        }

        case loop2SegCB:
        case loop2SegDA:
            arcSign = state == loop2SegCB ? -LOOP2_TURN_SIGN : LOOP2_TURN_SIGN;
            isFinalArc = state == loop2SegDA && loopData.currentLap == loopData.targetLaps;
            yawDelta = arcSign * (input->attitude.yaw - segmentStartYaw);
            loopData.segmentYaw = yawDelta;
            speed = route.arcSpeed;
            if (arcEntrySpeed < speed)
            {
                blend = LogicLoop2Blend(dist / LOOP2_ARC_ENTRY_BLEND_M);
                speed = arcEntrySpeed + blend * (speed - arcEntrySpeed);
            }
            if (isFinalArc)
                speed = MotionParkApproach(&parking, speed, input->odometry.speed, TRACK_ARC_LENGTH_M - dist,
                    route.brakeMargin, route.goalDecel, LOOP2_APPROACH_SPEED);
            steerSpeed = fmaxf(input->odometry.speed, 0.0f);
            targetYawRate = arcSign * steerSpeed / TRACK_ARC_RADIUS_M;

            goalX = state == loop2SegCB ? TRACK_STRAIGHT_LENGTH_M : 0.0f;
            targetYaw = navigator.baseYaw + (state == loop2SegCB ? TRACK_ARC_ANGLE_RAD : 0.0f);
            yawErr = fabsf(SteeringWrapAngle(targetYaw - input->attitude.yaw));
            distToGoal = NavigatorDistanceTo(&navigator, goalX, 0.0f);
            if (!isFinalArc)
            {
                remaining = TRACK_ARC_LENGTH_M - dist;
                if (dist > TRACK_ARC_LENGTH_M / 2.0f)
                    remaining = TRACK_ARC_RADIUS_M * atan2f(arcSign * (navigator.pose.x - goalX),
                        navigator.pose.y + TRACK_ARC_RADIUS_M);
                targetYawRate = LogicLoop2LeadTurn(remaining, goalX, 0.0f, -arcSign, steerSpeed, targetYawRate);
            }
            lineTerm = lineCorrection;
            isLeavingArc = LogicLoop2CanLeaveArc(dist, yawDelta, distToGoal, yawErr, isFinalArc);
            uint8_t isFinalEndZone = isFinalArc && dist >= LOOP2_FINAL_EXIT_MIN_DIST && yawDelta >= LOOP2_FINAL_EXIT_MIN_YAW;
            if (isLeavingArc)
            {
                isRecovering = 0;
                if (isFinalArc)
                {
                    targetYawRate = 0.0f;
                    feedForwardYawRate = 0.0f;
                    lineTerm = 0.0f;
                }
            }
            if (!isLeavingArc && isFinalEndZone && !loopData.isLineDetected)
            {
                targetYawRate = 0.0f;
                feedForwardYawRate = 0.0f;
                lineTerm = 0.0f;
            }
            if (!isLeavingArc && !isFinalEndZone && LogicLoop2RecoverLine(dist, now, isNewFrame, EXC_L2_EXIT, &speed, &targetYawRate))
            {
                lineFrames = 0;
                lineTerm = 0.0f;
                break;
            }
            if (!isLeavingArc && (dist > LOOP2_EXIT_MAX_DIST || yawDelta > LOOP2_EXIT_MAX_YAW))
            {
                LogicLoop2Brake(EXC_L2_EXIT);
                break;
            }
            if (isNewFrame)
                lineFrames = isLeavingArc ? lineFrames + 1U : 0U;
            if (lineFrames < (isFinalArc ? LOOP2_FINAL_EXIT_CONFIRM_FRAMES : LOOP2_LINE_CONFIRM_FRAMES))
                break;

            if (!isFinalArc)
            {
                LogicLoop2CorrectExitPose(goalX, arcSign, state == loop2SegCB ? TRACK_ARC_ANGLE_RAD : 0.0f,
                    input->odometry.speed);
                if (state == loop2SegDA)
                    loopData.currentLap++;
                state = state == loop2SegCB ? loop2SegBD : loop2SegAC;
                lineTerm = 0.0f;
                LogicLoop2EnterSegment(state, input, now, 1);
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

    if (loopData.state == loop2Stopping || loopData.state != state)
    {
        feedForwardYawRate = 0.0f;
        LogicLoop2Command(0.0f, 0.0f);
        return;
    }

    if (state != loop2AlignA)
    {
        blend = MathClamp(dt / LOOP2_STEERING_BLEND_S, 0.0f, 1.0f);
        feedForwardYawRate += blend * (targetYawRate - feedForwardYawRate);
        SteeringSetYawRateTarget(&steering, feedForwardYawRate + lineTerm);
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
