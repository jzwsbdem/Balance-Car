#pragma once
#include <stdint.h>
typedef void (*TaskFunction)();

#define MAX_TASKS 15

typedef enum
{
    taskPriorityEstimator,
    taskPriorityBalance,
    taskPriorityNormal,
    taskPriorityBackground
}
TaskPriority;

typedef struct
{
    uint32_t runCount;
    uint32_t missedCount;
    uint32_t maxRunUs;
    uint32_t maxLateMs;
}
TaskStatus;

void SchedulerInit();
void TaskProcess();
uint8_t TaskRegister(uint32_t period, TaskFunction function);
uint8_t TaskRegisterPriority(uint32_t period, TaskFunction function, TaskPriority priority);
void TaskUnregister(TaskFunction function);
uint8_t TaskSetPeriod(uint32_t period, TaskFunction function);
uint32_t TaskGetPeriod(TaskFunction function);
uint32_t TaskGetNextTick(TaskFunction function);
uint8_t TaskExists(TaskFunction function);
uint8_t TaskGetCount();
uint8_t TaskGetStatus(TaskFunction function, TaskStatus* status);
