#include "Car.h"

#include "Board.h"
#include "Scheduler.h"

#include "CarMenuCore.h"

void CarInit()
{
    BoardInit();
    MenuInit();
}

void CarProcess()
{
    BoardProcess();
    TaskProcess();
}
