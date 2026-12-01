#include "Car.h"

#include "Board.h"
#include "Scheduler.h"

#include "MenuCore.h"
#include "Attitude.h"

void CarInit()
{
    BoardInit();
    AttitudeInit();
    MenuInit();
}

void CarProcess()
{
    BoardProcess();
    TaskProcess();
}
