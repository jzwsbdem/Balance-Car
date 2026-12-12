#include "Scheduler.h"
#include "Timer.h"
#include "Delay.h"
#include <limits.h>

typedef struct
{
    uint32_t nextTick;
    uint32_t period;
    TaskFunction function;
    TaskPriority priority;
    TaskStatus status;
}
SchedulerTask;

static SchedulerTask tasks[MAX_TASKS];
static uint8_t isProcessing;
static uint8_t nextBackground;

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
    nextBackground = 0;
}

uint8_t TaskRegister(uint32_t period, TaskFunction function)
{
    return TaskRegisterPriority(period, function, taskPriorityNormal);
}

uint8_t TaskRegisterPriority(uint32_t period, TaskFunction function, TaskPriority priority)
{
    uint8_t index;

    if (!function || !period || period > INT32_MAX || priority > taskPriorityBackground)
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
            tasks[index].priority = priority;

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
    uint32_t ran = 0;
    uint8_t ranBackground = 0;

    if (isProcessing)
        return;

    isProcessing = 1;
    for (;;)
    {
        uint32_t now = TimerGetTick();
        uint8_t selected = MAX_TASKS;
        uint8_t criticalDueAgain = 0;


        for (uint8_t offset = 0; offset < MAX_TASKS; offset++)
        {
            uint8_t index = (nextBackground + offset) % MAX_TASKS;
            const SchedulerTask* task = &tasks[index];

            if (!task->function || now - task->nextTick > INT32_MAX)
                continue;
            if (ran & (1UL << index))
            {
                if (task->priority <= taskPriorityBalance)
                    criticalDueAgain = 1;
                continue;
            }
            if (ranBackground && task->priority == taskPriorityBackground)
                continue;
            if (selected == MAX_TASKS || task->priority < tasks[selected].priority)
                selected = index;
        }
        if (selected == MAX_TASKS || (criticalDueAgain && tasks[selected].priority > taskPriorityBalance))
            break;

        SchedulerTask* task = &tasks[selected];
        TaskFunction function = task->function;
        uint32_t late = now - task->nextTick;

        ran |= 1UL << selected;
        if (task->priority == taskPriorityBackground)
        {
            ranBackground = 1;
            nextBackground = (selected + 1U) % MAX_TASKS;
        }
        task->status.missedCount += late / task->period;
        if (late > task->status.maxLateMs)
            task->status.maxLateMs = late;
        task->nextTick = now + task->period - late % task->period;

        uint32_t start = DelayGetCycleCount();
        function();
        uint32_t runUs = DelayCyclesToUs(DelayGetCycleCount() - start);

        if (task->function == function)
        {
            task->status.runCount++;
            if (runUs > task->status.maxRunUs)
                task->status.maxRunUs = runUs;
        }
    }
    isProcessing = 0;
}
