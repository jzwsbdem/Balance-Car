#include "Car.h"

#include "Board.h"
#include "Scheduler.h"

#include "MenuCore.h"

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
