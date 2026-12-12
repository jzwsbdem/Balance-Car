#include "PageMotion.h"
#include "Balance.h"
#include "Calibrator.h"
#include "Car.h"
#include <stddef.h>

static MenuPage calibrationPage = pageCount;

static uint8_t PageMotionCheckResult(CarResult result)
{
    if (result == carOk)
        return 1;
    if (result == carFailed && BalanceGetConfigError())
        MenuNotify(BalanceGetConfigError());
    else if (result == carNoMode)
        MenuNotify("Select a mode");
    else if (result == carNoPath)
        MenuNotify("Record a path first");
    else if (result == carBusy)
        MenuNotify("Wait or stop first");
    else
        MenuNotify("Start failed");
    return 0;
}

void PageMotionPrepare(MenuPage previousPage)
{
    if (previousPage == pageSelection)
        PageMotionCheckResult(CarPrepare());
}

uint8_t PageMotionStart()
{
    return PageMotionCheckResult(CarStart());
}

void PageMotionStop()
{
    MenuNotify(CarStop() == carOk ? NULL : "Stop failed");
}

void PageMotionCalibrate()
{
    CarResult result = CarCalibrate();
    if (result == carBusy)
    {
        MenuNotify("Stop before calibrate");
        return;
    }
    if (result != carOk)
    {
        MenuPopup("Calibration failed", "Unable to start", 2000);
        return;
    }

    calibrationPage = MenuGetPage();
    MenuPopup("Calibrating...", "Keep car still", 0);
}

void PageMotionUpdateCalibration()
{
    if (calibrationPage != MenuGetPage())
        return;
    CalibratorState state = CalibratorGet()->state;
    if (state == calibratorRunning)
        return;

    calibrationPage = pageCount;
    if (state == calibratorDone)
        MenuPopup("Calibration done", "Ready", 2000);
    else
        MenuPopup("Calibration failed", "Please retry", 2000);
}

uint8_t PageMotionCanLeave(MenuPage next, MenuPage status, MenuPage settings)
{
    if (next == status || next == settings)
        return 1;
    if (next != pageSelection)
        return 0;

    if (CarSelectMode(carNone) != carOk)
    {
        MenuNotify("Stop before exit");
        return 0;
    }
    return 1;
}
