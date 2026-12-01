#include "Scheduler.h"
#include "Timer.h"
#include "Delay.h"
#include <limits.h>

typedef struct
{
    uint32_t nextTick;
    uint32_t period;
    TaskFunction function;
    TaskStatus status;
}
SchedulerTask;

static SchedulerTask tasks[MAX_TASKS];
static uint8_t isProcessing;

static uint8_t TaskFind(TaskFunction function)
{
    uint8_t index;

    if (!function)
        return MAX_TASKS;

    for (index = 0; index < MAX_TASKS; index++)
        if (tasks[index].function == function)
            return index;

    return MAX_TASKS;
}

void SchedulerInit()
{
    uint8_t index;

    if (isProcessing)
        return;

    for (index = 0; index < MAX_TASKS; index++)
        tasks[index] = (SchedulerTask){0};
}

uint8_t TaskRegister(uint32_t period, TaskFunction function)
{
    uint8_t index;

    if (!function || !period || period > INT32_MAX)
        return 0;
    if (TaskFind(function) < MAX_TASKS)
        return 1;

    for (index = 0; index < MAX_TASKS; index++)
    {
        if (!tasks[index].function)
        {
            tasks[index] = (SchedulerTask){0};
            tasks[index].period = period;
            tasks[index].nextTick = TimerGetTick() + period;
            tasks[index].function = function;

            return 1;
        }
    }

    return 0;
}

void TaskUnregister(TaskFunction function)
{
    uint8_t index = TaskFind(function);

    if (index < MAX_TASKS)
        tasks[index] = (SchedulerTask){0};
}

uint8_t TaskSetPeriod(uint32_t period, TaskFunction function)
{
    uint8_t index = TaskFind(function);

    if (index == MAX_TASKS || !period || period > INT32_MAX)
        return 0;

    tasks[index].period = period;
    tasks[index].nextTick = TimerGetTick() + period;

    return 1;
}

uint32_t TaskGetPeriod(TaskFunction function)
{
    uint8_t index = TaskFind(function);

    return index < MAX_TASKS ? tasks[index].period : 0;
}

uint32_t TaskGetNextTick(TaskFunction function)
{
    uint8_t index = TaskFind(function);

    return index < MAX_TASKS ? tasks[index].nextTick : 0;
}

uint8_t TaskExists(TaskFunction function)
{
    return TaskFind(function) < MAX_TASKS;
}

uint8_t TaskGetCount()
{
    uint8_t index, count = 0;

    for (index = 0; index < MAX_TASKS; index++)
        if (tasks[index].function)
            count++;

    return count;
}

uint8_t TaskGetStatus(TaskFunction function, TaskStatus* status)
{
    uint8_t index = TaskFind(function);

    if (index == MAX_TASKS || !status)
        return 0;

    *status = tasks[index].status;

    return 1;
}

void TaskProcess()
{
    SchedulerTask* task;
    TaskFunction function;
    uint32_t now, late, start, runUs;
    uint8_t index;

    if (isProcessing)
        return;

    isProcessing = 1;

    for (index = 0; index < MAX_TASKS; index++)
    {
        task = &tasks[index];
        function = task->function;

        if (!function)
            continue;

        now = TimerGetTick();
        late = now - task->nextTick;

        if (late > INT32_MAX)
            continue;

        task->status.missedCount += late / task->period;
        task->nextTick = now + task->period - late % task->period;

        start = DelayGetCycleCount();
        function();
        runUs = DelayCyclesToUs(DelayGetCycleCount() - start);

        if (task->function != function)
            continue;

        task->status.runCount++;
        if (runUs > task->status.maxRunUs)
            task->status.maxRunUs = runUs;
    }

    isProcessing = 0;
}
