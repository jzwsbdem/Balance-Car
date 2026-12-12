#include "Monitor.h"
#include "LogicHold.h"
#include "Timer.h"

#define MONITOR_TIMEOUT_MS 30U

static MonitorData monitor;
const MonitorData* MonitorGet()
{
    uint8_t isPositionValid;
    uint8_t isSpeedValid;
    uint8_t isPitchValid;

    monitor = (MonitorData){0};
    monitor.balance = *BalanceGet();
    monitor.attitude = *AttitudeGet();
    monitor.lastTick = TimerGetTick();
    monitor.attitudeAgeMs = monitor.lastTick - monitor.attitude.lastTick;
    monitor.isAttitudeValid = monitor.attitude.isValid && monitor.attitude.isCalibrated && monitor.attitudeAgeMs <= MONITOR_TIMEOUT_MS;

    isPositionValid = LogicHoldGetGains(&monitor.positionGains);
    isSpeedValid = BalanceGetGains(balanceSpeed, &monitor.speedGains);
    isPitchValid = BalanceGetGains(balancePitch, &monitor.pitchGains);
    monitor.isGainsValid = isPositionValid && isSpeedValid && isPitchValid;
    return &monitor;
}
