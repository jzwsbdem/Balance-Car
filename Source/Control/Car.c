#include "Car.h"
#include "main.h"
#include "Board.h"
#include "Estimator.h"
#include "Balance.h"
#include "LogicHold.h"
#include "LogicLoop1.h"
#include "LogicLoop2.h"
#include "LogicReplay.h"
#include "LogicRemote.h"
#include "MenuCore.h"
#include "Console.h"
#include "Indicator.h"
#include "Persister.h"
#include "Watchdog.h"
#include "Reporter.h"
#include "Calibrator.h"

static CarMode currentMode;

CarMode CarGetMode()
{
    return currentMode;
}

static uint8_t CarHasOtherMode()
{
    return (currentMode != carHold && LogicHoldGet()->isActive) ||
        (currentMode != carLoop1 && LogicLoop1Get()->isActive) ||
        (currentMode != carLoop2 && LogicLoop2Get()->isActive) ||
        (currentMode != carReplay && LogicReplayGet()->isActive) ||
        (currentMode != carRemote && LogicRemoteGet()->isActive);
}

CarResult CarSelectMode(CarMode mode)
{
    const BalanceData* balance = BalanceGet();
    if ((uint32_t)mode > carRemote)
        return carNoMode;
    if (mode == currentMode)
        return carOk;

    if (balance->isOutputEnabled || balance->state == balanceWaiting || balance->state == balanceRunning ||
        LogicHoldGet()->isActive || LogicLoop1Get()->isActive || LogicLoop2Get()->isActive ||
        LogicReplayGet()->isActive || LogicRemoteGet()->isActive || CalibratorGet()->state == calibratorRunning)
        return carBusy;
    currentMode = mode;
    return carOk;
}

uint8_t CarCanStart()
{
    const BalanceData* balance = BalanceGet();
    uint8_t isStopped = balance->state == balanceStopped && !balance->isOutputEnabled;

    if (CarHasOtherMode() || CalibratorGet()->state == calibratorRunning || BalanceGetConfigError())
        return 0;
    switch (currentMode)
    {
        case carHold:
            return !LogicHoldGet()->isActive && isStopped;
        case carLoop1:
        {
            const LogicLoop1Data* data = LogicLoop1Get();
            return (!data->isActive && data->state == loop1Idle && isStopped) ||
                (data->isActive && balance->state == balanceRunning &&
                (data->state == loop1Ready || data->state == loop1Finished || data->state == loop1Fault));
        }
        case carLoop2:
        {
            const LogicLoop2Data* data = LogicLoop2Get();
            return (!data->isActive && data->state == loop2Idle && isStopped) ||
                (data->isActive && balance->state == balanceRunning &&
                (data->state == loop2Ready || data->state == loop2Finished || data->state == loop2Fault));
        }
        case carReplay:
        {
            const LogicReplayData* data = LogicReplayGet();
            return data->pathState == replayPathValid &&
                ((!data->isActive && data->state == replayIdle && isStopped) ||
                (data->isActive && balance->state == balanceRunning && data->state == replayReady));
        }
        case carRemote:
            return !LogicRemoteGet()->isActive && isStopped;
        default:
            return 0;
    }
}

CarResult CarStart()
{
    if (currentMode == carNone)
        return carNoMode;
    if (CarHasOtherMode() || CalibratorGet()->state == calibratorRunning)
        return carBusy;
    if (currentMode == carReplay && LogicReplayGet()->pathState != replayPathValid &&
        LogicReplayGet()->state != replayRecording)
        return carNoPath;
    if (BalanceGetConfigError())
        return carFailed;
    if (!CarCanStart())
        return carBusy;

    uint8_t isPreparing = BalanceGet()->state == balanceStopped;
    switch (currentMode)
    {
        case carHold:
            LogicHoldStart();
            return LogicHoldGet()->isActive && BalanceGet()->state == balanceWaiting ? carOk : carFailed;
        case carLoop1:
            LogicLoop1Start();
            return LogicLoop1Get()->state == (isPreparing ? loop1Waiting : loop1SegAB) ? carOk : carFailed;
        case carLoop2:
            LogicLoop2Start();
            return LogicLoop2Get()->state == (isPreparing ? loop2Waiting : loop2AlignA) ? carOk : carFailed;
        case carReplay:
            LogicReplayStart();
            return LogicReplayGet()->state == (isPreparing ? replayWaiting : replayRunning) ? carOk : carFailed;
        case carRemote:
            LogicRemoteStart();
            return LogicRemoteGet()->state == remoteWaiting ? carOk : carFailed;
        default: return carNoMode;
    }
}

CarResult CarPrepare()
{
    if (currentMode == carNone)
        return carNoMode;
    if (currentMode == carReplay)
        return carOk;

    if (CarIsBusy())
        return carBusy;
    return CarStart();
}

CarResult CarStop()
{
    LogicHoldStop();
    LogicLoop1Stop();
    LogicLoop2Stop();
    LogicReplayStop();
    LogicRemoteStop();
    BalanceStop();
    IndicatorStop();
    const BalanceData* balance = BalanceGet();
    return !balance->isOutputEnabled && balance->state == balanceStopped ? carOk : carFailed;
}

CarResult CarRecordToggle()
{
    if (currentMode != carReplay)
        return carNoMode;

    if (LogicReplayGet()->state != replayRecording && CarIsBusy())
        return carBusy;
    if (CarHasOtherMode())
        return carBusy;
    return LogicReplayRecordToggle() ? carOk : carFailed;
}

CarResult CarCalibrate()
{
    if (CarIsBusy())
        return carBusy;
    return CalibratorStart() ? carOk : carFailed;
}

uint8_t CarIsBusy()
{
    const BalanceData* balance = BalanceGet();
    return balance->state != balanceStopped || balance->isOutputEnabled ||
        LogicHoldGet()->isActive || LogicLoop1Get()->isActive || LogicLoop2Get()->isActive ||
        LogicReplayGet()->isActive || LogicRemoteGet()->isActive || CalibratorGet()->state == calibratorRunning;
}

static void CarCheckInit(uint8_t isReady, ReporterCode code, ReporterObject object)
{
    if (isReady)
        return;
    ReporterSnapshot snapshot = { .type = reporterSnapshotSystem, .detail = (uint8_t)object };
    ReporterSetSnapshot(reporterSystem, code, &snapshot);
    Error_Handler();
}

void CarInit()
{
    currentMode = carNone;
    ReporterInit();
    BoardInit();
    CarCheckInit(BoardMotionInit(), ERR_SYS_HARDWARE_INIT, reporterObjectMotion);
    CarCheckInit(EstimatorInit(), ERR_SYS_MODULE_INIT, reporterObjectEstimator);
    CarCheckInit(MenuInit(), ERR_SYS_MODULE_INIT, reporterObjectMenu);
    CarCheckInit(ConsoleInit(&debugSerial, &oled), ERR_SYS_MODULE_INIT, reporterObjectConsole);
    CarCheckInit(BalanceInit(), ERR_SYS_MODULE_INIT, reporterObjectBalance);
    CarCheckInit(IndicatorInit(&buzzer, &led1, &led2), ERR_SYS_TASK_REGISTER, reporterObjectNone);
    CarCheckInit(LogicHoldInit(), ERR_SYS_MODULE_INIT, reporterObjectHold);
    CarCheckInit(LogicLoop1Init(), ERR_SYS_MODULE_INIT, reporterObjectLoop1);
    CarCheckInit(LogicLoop2Init(), ERR_SYS_MODULE_INIT, reporterObjectLoop2);
    CarCheckInit(LogicReplayInit(), ERR_SYS_MODULE_INIT, reporterObjectReplay);
    CarCheckInit(LogicRemoteInit(), ERR_SYS_MODULE_INIT, reporterObjectRemote);
    PersisterLoad();
    CarCheckInit(WatchdogInit(), ERR_SYS_HARDWARE_INIT, reporterObjectWatchdog);
}
