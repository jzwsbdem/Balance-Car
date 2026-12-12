#pragma once
#include <stdint.h>

typedef enum
{
    persisterRamOnly,
    persisterUnsaved,
    persisterSaved
}
PersisterStatus;

PersisterStatus PersisterGetStatus();
uint8_t PersisterSave();
uint8_t PersisterLoad();
