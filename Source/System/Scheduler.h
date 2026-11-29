#pragma once
#include <stdint.h>
typedef void (*TaskFunction)();

enum
{
    maxTasks = 15
};

// clang-format off
typedef struct
{
    uint32_t runCount;
    uint32_t missedCount;
    uint32_t maxRunUs;
}
TaskStatus;
// clang-format on

/* All task-table operations and TaskProcess run in foreground only. */
void SchedulerInit();
void TaskProcess();
uint8_t TaskRegister(uint32_t period, TaskFunction function);
void TaskUnregister(TaskFunction function);
uint8_t TaskSetPeriod(uint32_t period, TaskFunction function);
uint32_t TaskGetPeriod(TaskFunction function);
uint32_t TaskGetNextTick(TaskFunction function);
uint8_t TaskIsExist(TaskFunction function);
uint8_t TaskGetCount();
uint8_t TaskGetStatus(TaskFunction function, TaskStatus* status);
