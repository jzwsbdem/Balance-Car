#include "LogicRemote.h"
#include "Board.h"
#include "Estimator.h"
#include "Steering.h"
#include "Motion.h"
#include "Indicator.h"
#include "Scheduler.h"
#include "Timer.h"
#include "MathUtil.h"
#include "Reporter.h"

#define REMOTE_PERIOD_MS 10U
#define REMOTE_CUE_MS 150U
#define REMOTE_SETTLE_MS 300U
#define REMOTE_DEFAULT_MAX_SPEED 0.30f
#define REMOTE_DEFAULT_MAX_TURN 2.00f
#define REMOTE_DEFAULT_TIMEOUT 0.50f
#define REMOTE_DEADZONE 0.05f
#define REMOTE_STOP_SPEED_EPS 0.03f
#define REMOTE_YAW_BRAKE_DEADBAND 0.20f
#define REMOTE_STOP_YAW_RATE_EPS 0.25f

static LogicRemoteConfig config =
{
    REMOTE_DEFAULT_MAX_SPEED, REMOTE_DEFAULT_MAX_TURN, REMOTE_DEFAULT_TIMEOUT,
    BALANCE_DEFAULT_ACCEL, BALANCE_DEFAULT_DECEL
};
static LogicRemoteData remoteData;
static Steering steering;
static uint32_t lastTick;
static uint32_t inputStartTick;
static MotionSettle settle;
static uint8_t isSettled;
static uint8_t isInitialized;

static void LogicRemoteReport(ReporterCode code)
{
    if (code == ERR_NONE)
        return;
    ReporterSnapshot snapshot = { .type = reporterSnapshotMotion, .state = (uint8_t)remoteData.state, .detail = reporterRemote };
    snapshot.data.motion.distance = EstimatorGet()->odometry.position;
    snapshot.data.motion.angle = EstimatorGet()->attitude.yaw;
    ReporterSetSnapshot(reporterRemote, code, &snapshot);
}

static void LogicRemoteBalanceFailed(ReporterCode code)
{
    LogicRemoteReport(code);
    MotionStopOnFault(LogicRemoteTask);
    remoteData.state = remoteFault;
    remoteData.isActive = 0;
    remoteData.isDriving = 0;
    remoteData.source = remoteSourceNone;
    remoteData.isLinked = 0;
    remoteData.throttle = 0.0f;
    remoteData.turn = 0.0f;
    remoteData.targetSpeed = 0.0f;
    remoteData.steeringDuty = 0.0f;
}

static void LogicRemoteCommand(float speed, float duty)
{
    if (!BalanceSetSpeedWithRamp(speed, config.accel, config.decel) || !BalanceSetSteering(duty))
    {
        LogicRemoteBalanceFailed(ERR_REM_COMMAND);
        return;
    }
    remoteData.targetSpeed = speed;
    remoteData.steeringDuty = duty;
}

LogicRemoteConfig LogicRemoteGetConfig()
{
    return config;
}

uint8_t LogicRemoteSetConfig(const LogicRemoteConfig* next)
{
    if (!next)
        return 0;
    if (!isfinite(next->maxSpeed) || next->maxSpeed < 0.05f || next->maxSpeed > 0.4f ||
        !isfinite(next->maxYawRate) || next->maxYawRate < 0.5f ||
        !isfinite(next->timeout) || next->timeout < REMOTE_MIN_TIMEOUT_S || next->timeout > 5.0f ||
        !isfinite(next->accel) || next->accel < REMOTE_MIN_RAMP || next->accel > REMOTE_MAX_RAMP ||
        !isfinite(next->decel) || next->decel < REMOTE_MIN_RAMP || next->decel > REMOTE_MAX_RAMP)
        return 0;

    config = *next;
    return 1;
}

uint8_t LogicRemoteInit()
{
    isInitialized = 0;
    if (!SteeringInit(&steering))
        return 0;

    remoteData = (LogicRemoteData){0};
    isInitialized = 1;
    return 1;
}

void LogicRemoteStart()
{
    if (!isInitialized || remoteData.isActive || BalanceGet()->state != balanceStopped)
        return;

    BalanceStart();
    if (BalanceGet()->state != balanceWaiting)
        return;
    ReporterBegin(reporterModeRemote);
    if (!TaskRegister(REMOTE_PERIOD_MS, LogicRemoteTask))
    {
        ReporterSet(reporterSystem, ERR_SYS_TASK_REGISTER);
        BalanceStop();
        return;
    }

    BluetoothReset(&bluetooth);
    SteeringReset(&steering);
    lastTick = TimerGetTick();
    inputStartTick = lastTick;
    isSettled = 0;
    settle.isTiming = 0;
    remoteData = (LogicRemoteData){0};
    remoteData.state = remoteWaiting;
    remoteData.isActive = 1;
}

void LogicRemoteStop()
{
    if (remoteData.isActive || remoteData.state == remoteFault)
    {
        BalanceStop();
        IndicatorStop();
    }
    TaskUnregister(LogicRemoteTask);
    remoteData = (LogicRemoteData){0};
}

static uint8_t LogicRemoteHasTimedOut(uint32_t now)
{
    uint32_t timeoutMs = (uint32_t)(config.timeout * 1000.0f + 0.5f);
    return remoteData.isLinked && now - remoteData.lastCommandTick >= timeoutMs;
}

static void LogicRemoteReleaseInput()
{
    remoteData.throttle = 0.0f;
    remoteData.turn = 0.0f;
    remoteData.source = remoteSourceNone;
    remoteData.isLinked = 0;
}

void LogicRemoteResetInput(LogicRemoteSource source)
{
    if (remoteData.source == source)
        LogicRemoteReleaseInput();
}

static void LogicRemoteInput(LogicRemoteSource source, float throttle, float turn,
                             uint8_t hasMotion, uint8_t isHorn, uint32_t tick)
{
    uint32_t now = TimerGetTick();
    uint32_t timeoutMs = (uint32_t)(config.timeout * 1000.0f + 0.5f);

    if (remoteData.state != remoteRunning || now - tick >= timeoutMs ||
        (int32_t)(tick - inputStartTick) < 0)
        return;
    if (LogicRemoteHasTimedOut(now))
        LogicRemoteReleaseInput();

    if (remoteData.source == remoteSourceNone)
    {
        if (!isSettled)
            return;
        if (hasMotion && (fabsf(throttle) >= REMOTE_DEADZONE || fabsf(turn) >= REMOTE_DEADZONE))
            remoteData.source = source;
        else
        {
            if (isHorn)
                IndicatorBeep(REMOTE_CUE_MS);
            return;
        }
    }
    if (remoteData.source != source)
        return;

    if (hasMotion)
    {
        remoteData.throttle = MathClamp(throttle, -1.0f, 1.0f);
        remoteData.turn = MathClamp(turn, -1.0f, 1.0f);
        remoteData.isLinked = 1;
        remoteData.lastCommandTick = tick;
    }
    if (isHorn)
        IndicatorBeep(REMOTE_CUE_MS);
}

void LogicRemoteSetInput(float throttle, float turn, uint8_t isHorn)
{
    LogicRemoteSetTimedInput(throttle, turn, isHorn, TimerGetTick());
}

void LogicRemoteSetTimedInput(float throttle, float turn, uint8_t isHorn, uint32_t tick)
{
    if (isfinite(throttle) && isfinite(turn))
        LogicRemoteInput(remoteSourceWeb, throttle, turn, 1U, isHorn, tick);
}

void LogicRemoteTask()
{
    const BalanceData* balance;
    const EstimatorData* input;
    BluetoothCommand btCmd;
    SteeringInput steerInput;
    uint32_t now;
    uint32_t elapsed;
    float dt;
    float throttle;
    float turn;

    if (!remoteData.isActive)
        return;

    balance = BalanceGet();
    input = EstimatorGet();
    now = TimerGetTick();

    if (balance->state == balanceStopped || balance->state == balanceFault || input->isFault)
    {
        LogicRemoteBalanceFailed(ERR_REM_BALANCE);
        return;
    }

    if (LogicRemoteHasTimedOut(now))
        LogicRemoteReleaseInput();

    if (BluetoothTakeCommand(&bluetooth, &btCmd))
        LogicRemoteInput(remoteSourceBluetooth, btCmd.throttle, btCmd.turn, btCmd.isValid, btCmd.isHorn, btCmd.tick);

    if (balance->state != balanceRunning)
        return;

    if (remoteData.state == remoteWaiting)
    {
        remoteData.state = remoteRunning;
        lastTick = now;
        isSettled = 1;
        settle.isTiming = 0;
    }

    elapsed = now - lastTick;
    if (!elapsed)
        return;
    lastTick = now;
    dt = elapsed * 0.001f;

    throttle = fabsf(remoteData.throttle) >= REMOTE_DEADZONE ? remoteData.throttle : 0.0f;
    turn = fabsf(remoteData.turn) >= REMOTE_DEADZONE ? remoteData.turn : 0.0f;
    remoteData.isDriving = throttle != 0.0f || turn != 0.0f;

    if (remoteData.isDriving)
    {
        isSettled = 0;
        settle.isTiming = 0;
        steerInput.yaw = input->attitude.yaw;
        steerInput.yawRate = input->attitude.yawRate;
        if (!SteeringSetYawRateCommand(&steering, turn * config.maxYawRate) || !SteeringUpdate(&steering, &steerInput, dt))
            LogicRemoteBalanceFailed(ERR_REM_STEERING);
        else
            LogicRemoteCommand(throttle * config.maxSpeed, steering.data.outputDuty);
        return;
    }

    if (!isSettled)
    {
        float steeringDuty = 0.0f;
        if (fabsf(input->attitude.yawRate) > REMOTE_STOP_YAW_RATE_EPS)
            settle.isTiming = 0;
        isSettled = MotionIsSettled(&settle, input->odometry.speed, REMOTE_STOP_SPEED_EPS, now, REMOTE_SETTLE_MS);
        if (isSettled || fabsf(input->attitude.yawRate) <= REMOTE_YAW_BRAKE_DEADBAND)
        {
            SteeringReset(&steering);
        }
        else
        {
            float yawRate = input->attitude.yawRate;
            steerInput.yaw = input->attitude.yaw;
            steerInput.yawRate = copysignf(fabsf(yawRate) - REMOTE_YAW_BRAKE_DEADBAND, yawRate);
            if (!SteeringSetYawRateBrake(&steering) || !SteeringUpdate(&steering, &steerInput, dt))
            {
                LogicRemoteBalanceFailed(ERR_REM_STEERING);
                return;
            }
            steeringDuty = steering.data.outputDuty;
        }
        if (isSettled && remoteData.source != remoteSourceNone)
            LogicRemoteReleaseInput();
        LogicRemoteCommand(0.0f, steeringDuty);
        return;
    }

    if (remoteData.source != remoteSourceNone)
        LogicRemoteReleaseInput();

    LogicRemoteCommand(0.0f, 0.0f);
}

LogicRemoteState LogicRemoteGetState()
{
    return remoteData.state;
}

const LogicRemoteData* LogicRemoteGet()
{
    return &remoteData;
}
