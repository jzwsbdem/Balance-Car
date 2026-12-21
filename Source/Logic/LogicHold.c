#include "LogicHold.h"
#include "Reporter.h"
#include "Indicator.h"
#include "Motion.h"
#include "Scheduler.h"
#include "Timer.h"

#define LOGIC_HOLD_PERIOD_MS 5U
#define LOGIC_HOLD_SETTLE_MS 300U
#define LOGIC_HOLD_STOP_SPEED_EPS 0.03f

static Anchor anchor;
static Steering steering;
static MotionSettle settle;
static uint32_t headingTick;
static LogicHoldData holdData;
static uint8_t isInitialized;

static void LogicHoldReset()
{
    TaskUnregister(LogicHoldTask);
    holdData = (LogicHoldData){0};
    settle = (MotionSettle){0};
    SteeringReset(&steering);
}

uint8_t LogicHoldInit()
{
    isInitialized = 0;
    LogicHoldReset();
    if (!AnchorInit(&anchor) || !SteeringInit(&steering))
        return 0;

    isInitialized = 1;
    return 1;
}

void LogicHoldStart()
{
    const BalanceData* balance = BalanceGet();

    if (!isInitialized || holdData.isActive || balance->state != balanceStopped)
        return;

    LogicHoldReset();
    BalanceStart();
    if (balance->state != balanceWaiting)
        return;
    ReporterBegin(reporterModeHold);
    if (!TaskRegister(LOGIC_HOLD_PERIOD_MS, LogicHoldTask))
    {
        ReporterSet(reporterSystem, ERR_SYS_TASK_REGISTER);
        BalanceStop();
        return;
    }
    holdData.isActive = 1;
}

void LogicHoldStop()
{
    if (holdData.isActive || BalanceGet()->state == balanceFault)
    {
        BalanceStop();
        IndicatorStop();
    }
    LogicHoldReset();
}

void LogicHoldTask()
{
    const BalanceData* balance = BalanceGet();
    const EstimatorData* input;
    uint32_t now;
    uint32_t previousTick;
    float steeringDuty;

    if (!isInitialized || !holdData.isActive)
        return;
    if (balance->state == balanceStopped || balance->state == balanceFault)
    {
        LogicHoldReset();
        return;
    }
    if (balance->state != balanceRunning)
        return;

    now = TimerGetTick();
    if (!holdData.isPositionSet)
    {
        holdData.targetPosition = MotionCapturePosition(&anchor, balance->currentPosition, now,
            &holdData.isPositionSet);
        return;
    }

    input = EstimatorGet();
    if (steering.data.mode == steeringOff &&
        MotionIsSettled(&settle, balance->currentSpeed, LOGIC_HOLD_STOP_SPEED_EPS, now, LOGIC_HOLD_SETTLE_MS))
        MotionCaptureHeading(&steering, input->attitude.yaw, now, &headingTick);

    if (steering.data.mode == steeringYawHold)
    {
        if (!MotionHoldPose(&anchor, &steering, input, now, &headingTick, &holdData.targetSpeed, &steeringDuty))
        {
            ReporterSet(reporterHold, ERR_HOLD_COMMAND);
            LogicHoldStop();
        }
        return;
    }

    previousTick = anchor.tick;
    if (!AnchorUpdate(&anchor, balance->currentPosition, now))
    {
        ReporterSet(reporterHold, ERR_HOLD_CALC);
        LogicHoldStop();
        return;
    }
    if (anchor.tick == previousTick)
        return;
    holdData.targetSpeed = anchor.pid.output;
    if (!BalanceSetSpeed(holdData.targetSpeed) || !BalanceSetSteering(0.0f))
    {
        ReporterSet(reporterHold, ERR_HOLD_COMMAND);
        LogicHoldStop();
    }
}

BalanceState LogicHoldGetState()
{
    return BalanceGet()->state;
}

const LogicHoldData* LogicHoldGet()
{
    return &holdData;
}

uint8_t LogicHoldSetGains(float kp, float ki, float kd)
{
    return isInitialized && AnchorSetGains(kp, ki, kd);
}

uint8_t LogicHoldGetGains(PIDGains* gains)
{
    return isInitialized && AnchorGetGains(gains);
}

float LogicHoldGetSpeedLimit()
{
    return AnchorGetSpeedLimit();
}

uint8_t LogicHoldSetSpeedLimit(float limit)
{
    return isInitialized && AnchorSetSpeedLimit(limit);
}
