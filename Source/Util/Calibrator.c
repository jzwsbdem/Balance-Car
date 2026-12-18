#include "Calibrator.h"
#include "Balance.h"
#include "Estimator.h"
#include "Attitude.h"
#include "Timer.h"
#include "Car.h"
#include "Reporter.h"

static CalibratorData calibration;
static uint32_t startTick;

#define CALIBRATOR_TIMEOUT_MS 10000U

uint8_t CalibratorStart()
{
    if (CarIsBusy())
        return 0;
    ReporterBegin(reporterModeNone);
    if (!EstimatorCheckReady() || (EstimatorGet()->isFault && !EstimatorRecover()))
    {
        ReporterSet(reporterCalibrator, ERR_CAL_RECOVER);
        calibration.state = calibratorFault;
        calibration.elapsedMs = 0;
        calibration.isCalibrated = AttitudeGet()->isCalibrated;
        return 0;
    }

    AttitudeCalibrate();
    startTick = TimerGetTick();
    calibration = (CalibratorData){ .state = calibratorRunning };
    return 1;
}

const CalibratorData* CalibratorGet()
{
    calibration.isCalibrated = AttitudeGet()->isCalibrated;
    if (calibration.state != calibratorRunning)
        return &calibration;

    calibration.elapsedMs = TimerGetTick() - startTick;
    if (EstimatorGet()->isFault || BalanceGet()->state == balanceFault)
    {
        ReporterSet(reporterCalibrator, EXC_CAL_ABORT);
        calibration.state = calibratorFault;
    }
    else if (calibration.isCalibrated && AttitudeGet()->isValid)
        calibration.state = calibratorDone;
    else if (calibration.elapsedMs >= CALIBRATOR_TIMEOUT_MS)
    {
        ReporterSet(reporterCalibrator, ERR_CAL_TIMEOUT);
        calibration.state = calibratorFault;
    }

    return &calibration;
}
