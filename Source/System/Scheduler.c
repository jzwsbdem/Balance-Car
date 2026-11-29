#include "Scheduler.h"
#include "Timer.h"
#include "Delay.h"
#include <limits.h>

// clang-format off
typedef struct
{
    uint32_t nextTick;
    uint32_t period;
    TaskFunction function;
    TaskStatus status;
}
SchedulerTask;
// clang-format on

static SchedulerTask tasks[maxTasks];
static uint8_t processing;

static uint8_t TaskFind(TaskFunction function)
{
    uint8_t index;

    if (!function)
        return maxTasks;

    for (index = 0; index < maxTasks; index++)
        if (tasks[index].function == function)
            return index;

    return maxTasks;
}

void SchedulerInit()
{
    uint8_t index;

    if (processing)
        return;

    for (index = 0; index < maxTasks; index++)
        tasks[index] = (SchedulerTask){0};
}

uint8_t TaskRegister(uint32_t period, TaskFunction function)
{
    uint8_t index;

    if (!function || !period || period > INT32_MAX)
        return 0;
    if (TaskFind(function) < maxTasks)
        return 1;

    for (index = 0; index < maxTasks; index++)
    {
        if (!tasks[index].function)
        {
            tasks[index] = (SchedulerTask){0};
            tasks[index].period = period;
            tasks[index].nextTick = GetTimerTick() + period;
            tasks[index].function = function;

            return 1;
        }
    }

    return 0;
}

void TaskUnregister(TaskFunction function)
{
    uint8_t index = TaskFind(function);

    if (index < maxTasks)
        tasks[index] = (SchedulerTask){0};
}

uint8_t TaskSetPeriod(uint32_t period, TaskFunction function)
{
    uint8_t index = TaskFind(function);

    if (index == maxTasks || !period || period > INT32_MAX)
        return 0;

    tasks[index].period = period;
    tasks[index].nextTick = GetTimerTick() + period;

    return 1;
}

uint32_t TaskGetPeriod(TaskFunction function)
{
    uint8_t index = TaskFind(function);

    return index < maxTasks ? tasks[index].period : 0;
}

uint32_t TaskGetNextTick(TaskFunction function)
{
    uint8_t index = TaskFind(function);

    return index < maxTasks ? tasks[index].nextTick : 0;
}

uint8_t TaskIsExist(TaskFunction function)
{
    return TaskFind(function) < maxTasks;
}

uint8_t TaskGetCount()
{
    uint8_t index, count = 0;

    for (index = 0; index < maxTasks; index++)
        if (tasks[index].function)
            count++;

    return count;
}

uint8_t TaskGetStatus(TaskFunction function, TaskStatus* status)
{
    uint8_t index = TaskFind(function);

    if (index == maxTasks || !status)
        return 0;

    *status = tasks[index].status;

    return 1;
}

void TaskProcess()
{
    uint8_t index;

    if (processing)
        return;

    processing = 1;

    for (index = 0; index < maxTasks; index++)
    {
        SchedulerTask* task = &tasks[index];
        TaskFunction function = task->function;
        uint32_t now, late, start, runUs;

        if (!function)
            continue;

        now = GetTimerTick();
        late = now - task->nextTick;

        if (late > INT32_MAX)
            continue;

        task->status.missedCount += late / task->period;
        task->nextTick = now + task->period - late % task->period;

        start = DelayGetCycleCount();
        function();
        runUs = DelayCyclesToUs(DelayGetCycleCount() - start);

        /* Callback may unregister itself; do not corrupt a replacement slot. */
        if (task->function == function)
        {
            task->status.runCount++;
            if (runUs > task->status.maxRunUs)
                task->status.maxRunUs = runUs;
        }
    }

    processing = 0;
}
