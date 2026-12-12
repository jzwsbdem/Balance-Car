#include "Watchdog.h"
#include "stm32f4xx.h"
#include "Scheduler.h"
#include "Timer.h"
#include "Estimator.h"
#include "Balance.h"
#include "Reporter.h"

#define WATCHDOG_PERIOD_MS 100U
#define WATCHDOG_MAX_OUTPUT_AGE_MS 30U
#define IWDG_START_KEY 0xCCCCU
#define IWDG_WRITE_KEY 0x5555U
#define IWDG_RELOAD_KEY 0xAAAAU
#define IWDG_DIV32 3U
#define IWDG_RELOAD_4S 3999U
#define IWDG_SETUP_TIMEOUT_MS 50U

static uint32_t previousEstimatorRuns;
static uint32_t previousBalanceRuns;

uint8_t WatchdogInit()
{
    if (!TaskRegister(WATCHDOG_PERIOD_MS, WatchdogTask))
    {
        ReporterSet(reporterSystem, ERR_SYS_TASK_REGISTER);
        return 0;
    }
    previousEstimatorRuns = 0;
    previousBalanceRuns = 0;

    IWDG->KR = IWDG_START_KEY;
    IWDG->KR = IWDG_WRITE_KEY;
    IWDG->PR = IWDG_DIV32;
    IWDG->RLR = IWDG_RELOAD_4S;
    uint32_t start = TimerGetTick();
    while (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU))
    {
        if (TimerGetTick() - start >= IWDG_SETUP_TIMEOUT_MS)
        {
            TaskUnregister(WatchdogTask);
            return 0;
        }
    }
    IWDG->KR = IWDG_RELOAD_KEY;
    return 1;
}

void WatchdogTask()
{
    TaskStatus estimatorTask, balanceTask;
    const BalanceData* balance = BalanceGet();
    if (!TaskGetStatus(EstimatorTask, &estimatorTask) || !TaskGetStatus(BalanceTask, &balanceTask) ||
        estimatorTask.runCount == previousEstimatorRuns || balanceTask.runCount == previousBalanceRuns)
        return;
    if (balance->isOutputEnabled &&
        (balance->state != balanceRunning || TimerGetTick() - balance->lastOutputTick > WATCHDOG_MAX_OUTPUT_AGE_MS))
        return;
    previousEstimatorRuns = estimatorTask.runCount;
    previousBalanceRuns = balanceTask.runCount;
    IWDG->KR = IWDG_RELOAD_KEY;
}
