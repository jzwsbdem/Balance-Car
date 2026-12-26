#include "LogicLoop1.h"
#include "Board.h"
#include "Estimator.h"
#include "Tracker.h"
#include "Steering.h"
#include "Motion.h"
#include "Indicator.h"
#include "Scheduler.h"
#include "Timer.h"
#include "MathUtil.h"
#include "Reporter.h"
#include "TrackCalculator.h"

#define LOOP1_PERIOD_MS 10U
#define LOOP1_INDICATOR_MS 150U
#define LOOP1_SETTLE_MS 300U
#define LOOP1_MAX_TIME_MS 30000U
#define LOOP1_GREY_MAX_AGE_MS 65U
#define LOOP1_LINE_LOST_MS 200U
#define LOOP1_LINE_CONFIRM_FRAMES 3U


#define LOOP1_ENTRY_SLOWDOWN_M 0.20f
#define LOOP1_ENTRY_OFFSET_M 0.075f
#define LOOP1_ENTRY_MIN_DIST (TRACK_STRAIGHT_LENGTH_M - 0.25f)
#define LOOP1_EXIT_EARLY_M 0.156637f
#define LOOP1_EXIT_LATE_M 0.193363f
#define LOOP1_EXIT_EARLY_DEG 15.0f
#define LOOP1_EXIT_LATE_DEG 20.0f
#define LOOP1_BRAKE_MARGIN 0.20f

#define LOOP1_EXIT_MIN_DIST (TRACK_ARC_LENGTH_M - LOOP1_EXIT_EARLY_M)
#define LOOP1_EXIT_MAX_DIST (TRACK_ARC_LENGTH_M + LOOP1_EXIT_LATE_M)
#define LOOP1_EXIT_MIN_YAW (TRACK_ARC_ANGLE_RAD - MATH_DEG2RAD(LOOP1_EXIT_EARLY_DEG))
#define LOOP1_EXIT_MAX_YAW (TRACK_ARC_ANGLE_RAD + MATH_DEG2RAD(LOOP1_EXIT_LATE_DEG))

#define LOOP1_SPEED_STRAIGHT 0.28f
#define LOOP1_SPEED_ARC 0.20f
#define LOOP1_STOP_SPEED_EPS 0.03f
#define LOOP1_APPROACH_SPEED 0.05f
#define LOOP1_GOAL_TOLERANCE_M 0.05f
#define LOOP1_GOAL_YAW_TOLERANCE MATH_DEG2RAD(10.0f)
#define LOOP1_TURN_SIGN (-1.0f)

static LogicLoop1Route route = { LOOP1_SPEED_STRAIGHT, LOOP1_SPEED_ARC, LOOP1_BRAKE_MARGIN, MOTION_DEFAULT_GOAL_DECEL };
static LogicLoop1Data loopData;
static Anchor anchor;
static Tracker lineTrack;
static Steering steering;
static uint32_t startTick;
static uint32_t lastTick;
static uint32_t greyFrame;
static uint32_t lineTick;
static float baseYaw;
static float segmentStartPos;
static float segmentStartYaw;
static float entryLinePosition;
static float lineCorrection;
static uint8_t lineFrames;
static uint8_t isEntryArmed;
static MotionSettle settle;
static MotionParking parking;
static uint8_t isInitialized;

static uint8_t LogicLoop1GreyReady(const GreyscaleData* grey, uint32_t now)
{
    return grey && grey->isValid && now - grey->tick <= LOOP1_GREY_MAX_AGE_MS;
}

static void LogicLoop1EnterSegment(LogicLoop1State state, const EstimatorData* input, uint32_t now)
{
    loopData.state = state;
    segmentStartPos = input->odometry.position;
    segmentStartYaw = input->attitude.yaw;
    loopData.segmentDistance = 0.0f;
    loopData.segmentYaw = 0.0f;
    lineFrames = 0;
    isEntryArmed = 0;
    lineTick = now;
    lineCorrection = 0.0f;
    if (state != loop1SegAB)
        IndicatorTrigger(LOOP1_INDICATOR_MS);
}

static void LogicLoop1Report(ReporterCode code)
{
    if (code == ERR_NONE)
        return;
    ReporterSnapshot snapshot = { .type = reporterSnapshotMotion, .state = (uint8_t)loopData.state, .detail = reporterLoop1 };
    snapshot.data.motion.distance = loopData.segmentDistance;
    snapshot.data.motion.error = loopData.goalError;
    snapshot.data.motion.angle = loopData.isGoalValid ? loopData.goalYawError : loopData.segmentYaw;
    ReporterSetSnapshot(reporterLoop1, code, &snapshot);
}

static void LogicLoop1BalanceFailed(ReporterCode code)
{
    LogicLoop1Report(code);
    MotionStopOnFault(LogicLoop1Task);
    loopData.state = loop1Fault;
    loopData.error = code;
    loopData.isActive = 0;
    loopData.isPositionSet = 0;
    loopData.targetSpeed = 0.0f;
    loopData.steeringDuty = 0.0f;
}

static void LogicLoop1Brake(LogicLoop1Error error)
{
    LogicLoop1Report(error);
    loopData.state = loop1Stopping;
    loopData.error = error;
    settle.isTiming = 0;
}

static void LogicLoop1Command(float speed, float duty)
{
    float decel = BALANCE_DEFAULT_DECEL;
    if (loopData.state == loop1Stopping)
    {
        decel = MotionParkDecel(loopData.error == ERR_NONE ? route.goalDecel : MOTION_DEFAULT_GOAL_DECEL, BalanceGet());
        duty = MotionParkSteering(loopData.steeringDuty);
    }
    else if (loopData.state == loop1SegDA && parking.brakeDistance > 0.0f)
        decel = MotionParkDecel(route.goalDecel, BalanceGet());

    if (!BalanceSetSpeedWithRamp(speed, BALANCE_DEFAULT_ACCEL, decel) || !BalanceSetSteering(duty))
    {
        LogicLoop1BalanceFailed(ERR_L1_COMMAND);
        return;
    }
    loopData.targetSpeed = speed;
    loopData.steeringDuty = duty;
}

static void LogicLoop1UpdateLine(const GreyscaleData* grey)
{
    greyFrame = grey->frame;
    lineCorrection = TrackerUpdateCorrection(&lineTrack, grey, &lineTick);
    loopData.linePosition = lineTrack.data.position;
    loopData.isLineDetected = lineTrack.data.isLineDetected;
}

LogicLoop1Route LogicLoop1GetRoute()
{
    return route;
}

uint8_t LogicLoop1SetRoute(const LogicLoop1Route* config)
{
    if (!config)
        return 0;
    if (!isfinite(config->straightSpeed) || config->straightSpeed < 0.05f || config->straightSpeed > 1.2f ||
        !isfinite(config->arcSpeed) || config->arcSpeed < 0.05f || config->arcSpeed > 1.2f ||
        !isfinite(config->brakeMargin) || config->brakeMargin < 0.0f ||
        !isfinite(config->goalDecel) || config->goalDecel < 0.01f)
        return 0;

    route = *config;
    return 1;
}

uint8_t LogicLoop1Init()
{
    isInitialized = 0;

    if (!TrackerInit(&lineTrack, NULL) || !SteeringInit(&steering) || !AnchorInit(&anchor))
        return 0;

    loopData = (LogicLoop1Data){0};
    isInitialized = 1;
    return 1;
}

void LogicLoop1Arm()
{
    if (!isInitialized || loopData.state != loop1Idle || BalanceGet()->state != balanceStopped)
        return;

    BalanceStart();
    if (BalanceGet()->state != balanceWaiting)
        return;
    ReporterBegin(reporterModeLoop1);
    if (!TaskRegister(LOOP1_PERIOD_MS, LogicLoop1Task))
    {
        ReporterSet(reporterSystem, ERR_SYS_TASK_REGISTER);
        BalanceStop();
        return;
    }
    settle.isTiming = 0;
    loopData.state = loop1Waiting;
    loopData.isActive = 1;
}

void LogicLoop1Start()
{
    const EstimatorData* input;
    const GreyscaleData* grey;
    uint32_t now;

    if (loopData.state == loop1Idle)
    {
        LogicLoop1Arm();
        return;
    }
    if (!loopData.isActive || BalanceGet()->state != balanceRunning || (loopData.state != loop1Ready && loopData.state != loop1Finished && loopData.state != loop1Fault))
        return;

    input = EstimatorGet();
    grey = GreyscaleGetData();
    now = TimerGetTick();
    if (input->isFault || fabsf(input->odometry.speed) > LOOP1_STOP_SPEED_EPS)
        return;
    loopData.isGreyValid = LogicLoop1GreyReady(grey, now);
    if (!loopData.isGreyValid)
    {
        loopData.error = EXC_L1_GREY;
        LogicLoop1Report(EXC_L1_GREY);
        return;
    }

    if (loopData.state == loop1Finished || loopData.state == loop1Fault)
        ReporterBegin(reporterModeLoop1);

    loopData.isPositionSet = 0;
    TrackerReset(&lineTrack);
    parking = (MotionParking){0};
    SteeringReset(&steering);
    greyFrame = grey->frame;
    startTick = now;
    lastTick = now;
    baseYaw = input->attitude.yaw;
    loopData.elapsedMs = 0;
    loopData.error = ERR_NONE;
    loopData.isLineDetected = 0;
    loopData.linePosition = 0.0f;
    loopData.isGoalValid = 0;
    loopData.goalError = 0.0f;
    loopData.goalYawError = 0.0f;
    LogicLoop1EnterSegment(loop1SegAB, input, now);
}

void LogicLoop1Stop()
{
    if (loopData.isActive || loopData.error == ERR_L1_BALANCE)
    {
        BalanceStop();
        IndicatorStop();
    }
    TaskUnregister(LogicLoop1Task);
    loopData = (LogicLoop1Data){0};
}

uint8_t LogicLoop1GetGains(PIDGains* gains)
{
    return isInitialized && AnchorGetGains(gains);
}

uint8_t LogicLoop1SetGains(float kp, float ki, float kd)
{
    return isInitialized && AnchorSetGains(kp, ki, kd);
}

uint8_t LogicLoop1GetTuning(LogicLoop1Tuning id, float* value)
{
    if (!isInitialized || !value)
        return 0;
    switch (id)
    {
        case loop1YawKp: return SteeringGetSharedYawKp(value);
        case loop1RateKp: return SteeringGetSharedRateKp(value);
        case loop1LineKp: return TrackerGetCorrectionGain(trackerCorrectionKp, value);
        case loop1LineKd: return TrackerGetCorrectionGain(trackerCorrectionKd, value);
        default: return 0;
    }
}

uint8_t LogicLoop1SetTuning(LogicLoop1Tuning id, float value)
{
    if (!isInitialized || !isfinite(value) || value < 0.0f || value > 20.0f)
        return 0;
    switch (id)
    {
        case loop1YawKp: return SteeringSetSharedYawKp(value);
        case loop1RateKp: return SteeringSetSharedRateKp(value);
        case loop1LineKp: return TrackerSetCorrectionGain(trackerCorrectionKp, value);
        case loop1LineKd: return TrackerSetCorrectionGain(trackerCorrectionKd, value);
        default: return 0;
    }
}

void LogicLoop1Task()
{
    const BalanceData* balance;
    const EstimatorData* input;
    const GreyscaleData* grey;
    SteeringInput steerInput;
    uint32_t now;
    uint32_t elapsed;
    float dt;
    float dist;
    float yawDelta;
    float speed;
    uint8_t isNewFrame;
    uint8_t isStraight;
    uint8_t isNearExit;

    if (!loopData.isActive)
        return;

    balance = BalanceGet();
    input = EstimatorGet();
    now = TimerGetTick();
    if (balance->state == balanceStopped || balance->state == balanceFault || input->isFault)
    {
        LogicLoop1BalanceFailed(ERR_L1_BALANCE);
        return;
    }
    if (balance->state != balanceRunning)
        return;

    if (loopData.state == loop1Waiting)
    {
        if (!loopData.isPositionSet)
        {
            loopData.targetPosition = MotionCapturePosition(&anchor, input->odometry.position, now, &loopData.isPositionSet);
        }
        if (!MotionHold(&anchor, input->odometry.position, now, &loopData.targetSpeed, &loopData.steeringDuty))
            LogicLoop1BalanceFailed(ERR_L1_HOLD);
        else if (MotionIsSettled(&settle, input->odometry.speed, LOOP1_STOP_SPEED_EPS, now, LOOP1_SETTLE_MS))
        {
            MotionCaptureHeading(&steering, input->attitude.yaw, now, &lastTick);
            loopData.state = loop1Ready;
        }
        return;
    }

    if (loopData.state == loop1Ready || loopData.state == loop1Finished || loopData.state == loop1Fault)
    {
        if (!MotionHoldPose(&anchor, &steering, input, now, &lastTick, &loopData.targetSpeed, &loopData.steeringDuty))
            LogicLoop1BalanceFailed(ERR_L1_HOLD);
        return;
    }

    loopData.elapsedMs = now - startTick;
    if (loopData.state == loop1Stopping)
    {
        if (loopData.isGoalValid)
        {
            loopData.segmentDistance = input->odometry.position - segmentStartPos;
            loopData.segmentYaw = LOOP1_TURN_SIGN * (input->attitude.yaw - segmentStartYaw);
            loopData.goalError = fabsf(loopData.segmentDistance - TRACK_ARC_LENGTH_M);
            loopData.goalYawError = fabsf(MathWrapAngle(input->attitude.yaw - baseYaw));
        }
        if (loopData.elapsedMs >= LOOP1_MAX_TIME_MS && loopData.error == ERR_NONE)
        {
            loopData.error = ERR_L1_TIMEOUT;
            LogicLoop1Report(loopData.error);
        }
        LogicLoop1Command(0.0f, 0.0f);
        if (loopData.isActive && MotionParkIsSettled(&settle, input, LOOP1_STOP_SPEED_EPS, now, LOOP1_SETTLE_MS))
        {
            if (loopData.error == ERR_NONE &&
                (loopData.goalError > LOOP1_GOAL_TOLERANCE_M || loopData.goalYawError > LOOP1_GOAL_YAW_TOLERANCE))
                loopData.error = ERR_L1_GOAL;
            LogicLoop1Report(loopData.error);
            loopData.targetPosition = MotionCapturePose(&anchor, &steering, input, now, &lastTick, &loopData.isPositionSet);
            loopData.state = loopData.error == ERR_NONE ? loop1Finished : loop1Fault;
        }
        return;
    }

    if (loopData.elapsedMs >= LOOP1_MAX_TIME_MS)
        LogicLoop1Brake(ERR_L1_TIMEOUT);
    grey = GreyscaleGetData();
    loopData.isGreyValid = LogicLoop1GreyReady(grey, now);
    if (loopData.state != loop1Stopping && !loopData.isGreyValid)
    {
        loopData.isLineDetected = 0;
        LogicLoop1Brake(EXC_L1_GREY);
    }
    if (loopData.state == loop1Stopping)
    {
        LogicLoop1Command(0.0f, 0.0f);
        return;
    }

    elapsed = now - lastTick;
    if (!elapsed)
        return;
    lastTick = now;
    dt = elapsed * 0.001f;
    dist = input->odometry.position - segmentStartPos;
    yawDelta = LOOP1_TURN_SIGN * (input->attitude.yaw - segmentStartYaw);
    loopData.segmentDistance = dist;
    loopData.segmentYaw = yawDelta;
    isNewFrame = grey->frame != greyFrame;
    if (isNewFrame)
        LogicLoop1UpdateLine(grey);

    isStraight = loopData.state == loop1SegAB || loopData.state == loop1SegCD;
    if (isStraight)
    {
        SteeringSetYawTarget(&steering, loopData.state == loop1SegAB ? baseYaw : baseYaw + LOOP1_TURN_SIGN * TRACK_ARC_ANGLE_RAD);
        speed = dist >= TRACK_STRAIGHT_LENGTH_M - LOOP1_ENTRY_SLOWDOWN_M ? fminf(route.arcSpeed, route.straightSpeed) : route.straightSpeed;
        if (isNewFrame && lineFrames < LOOP1_LINE_CONFIRM_FRAMES)
        {
            if (!loopData.isLineDetected)
            {
                isEntryArmed = 1;
                lineFrames = 0;
            }
            else if (isEntryArmed && dist >= LOOP1_ENTRY_MIN_DIST)
            {
                if (!lineFrames)
                    entryLinePosition = input->odometry.position;
                lineFrames++;
            }
            else
                lineFrames = 0;
        }
        if (lineFrames >= LOOP1_LINE_CONFIRM_FRAMES && input->odometry.position - entryLinePosition >= LOOP1_ENTRY_OFFSET_M)
            LogicLoop1EnterSegment(loopData.state == loop1SegAB ? loop1SegBC : loop1SegDA, input, now);
    }
    else
    {
        speed = route.arcSpeed;
        if (loopData.state == loop1SegDA)
        {
            speed = MotionParkApproach(&parking, speed, input->odometry.speed, TRACK_ARC_LENGTH_M - dist,
                route.brakeMargin, route.goalDecel, LOOP1_APPROACH_SPEED);
            SteeringSetYawRateTarget(&steering,
                LOOP1_TURN_SIGN * MathClamp(balance->targetSpeed, 0.0f, speed) / TRACK_ARC_RADIUS_M + lineCorrection);
        }
        else
            SteeringSetYawRateTarget(&steering, LOOP1_TURN_SIGN * (speed / TRACK_ARC_RADIUS_M) + lineCorrection);
        isNearExit = dist >= LOOP1_EXIT_MIN_DIST && yawDelta >= LOOP1_EXIT_MIN_YAW;
        if (isNewFrame)
            lineFrames = isNearExit && !loopData.isLineDetected ? lineFrames + 1U : 0U;
        if (dist > LOOP1_EXIT_MAX_DIST || yawDelta > LOOP1_EXIT_MAX_YAW || now - lineTick > LOOP1_LINE_LOST_MS)
            LogicLoop1Brake(EXC_L1_EXIT);
        else if (lineFrames >= LOOP1_LINE_CONFIRM_FRAMES && lineTrack.data.isLost)
        {
            if (loopData.state == loop1SegBC)
                LogicLoop1EnterSegment(loop1SegCD, input, now);
            else
            {
                loopData.isGoalValid = 1;
                IndicatorTrigger(LOOP1_INDICATOR_MS);
                LogicLoop1Brake(ERR_NONE);
            }
        }
    }

    if (loopData.state == loop1Stopping)
    {
        LogicLoop1Command(0.0f, 0.0f);
        return;
    }

    steerInput.yaw = input->attitude.yaw;
    steerInput.yawRate = input->attitude.yawRate;
    if (!SteeringUpdate(&steering, &steerInput, dt))
        LogicLoop1BalanceFailed(ERR_L1_STEERING);
    else
        LogicLoop1Command(speed, steering.data.outputDuty);
}

LogicLoop1State LogicLoop1GetState()
{
    return loopData.state;
}

const LogicLoop1Data* LogicLoop1Get()
{
    return &loopData;
}
