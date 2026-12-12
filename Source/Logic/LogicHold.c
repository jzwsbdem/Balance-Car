#include "LogicHold.h"
#include "Reporter.h"
#include "Indicator.h"
#include "Motion.h"
#include "Scheduler.h"
#include "Timer.h"
#include <math.h>

#define LOGIC_HOLD_PERIOD_MS 5U

static Anchor anchor;
static LogicHoldData holdData;
static uint8_t isInitialized;

static void LogicHoldReset()
{
    TaskUnregister(LogicHoldTask);
    holdData = (LogicHoldData){0};
}

uint8_t LogicHoldInit()
{
    isInitialized = 0;
    LogicHoldReset();
    if (!AnchorInit(&anchor))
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
    uint32_t now;
    uint32_t previousTick;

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
