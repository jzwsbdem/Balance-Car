#include "Flash.h"
#include "stm32f4xx_hal.h"
#include <stddef.h>
#include <string.h>

#define FLASH_LEGACY_MAGIC 0x53434631UL
#define FLASH_MAGIC 0x53434632UL
#define FLASH_COMMITTED 0x434F4D54UL
#define FLASH_SECTOR_SIZE 0x00020000UL
#define FLASH_IWDG_RELOAD_KEY 0xAAAAUL

typedef struct
{
    uint32_t address;
    uint32_t sector;
}
FlashSlotInfo;

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    uint32_t length;
    uint32_t crc32;
}
FlashLegacyHeader;

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    uint32_t length;
    uint32_t sequence;
    uint32_t crc32;
    uint32_t committed;
}
FlashHeader;

typedef struct
{
    const uint8_t* data;
    uint32_t length;
    uint32_t sequence;
    uint16_t version;
}
FlashRecord;


static const FlashSlotInfo slotTable[flashSlotCount][2] =
{
    [flashSlotParams] = { { 0x080C0000UL, FLASH_SECTOR_10 }, { 0x08080000UL, FLASH_SECTOR_8 } },
    [flashSlotPath] = { { 0x080E0000UL, FLASH_SECTOR_11 }, { 0x080A0000UL, FLASH_SECTOR_9 } }
};

static uint32_t FlashUpdateCRC32(uint32_t crc, const uint8_t* data, uint32_t length)
{
    for (uint32_t i = 0; i < length; i++)
    {
        crc ^= (uint32_t)data[i];
        for (uint8_t bit = 0; bit < 8U; bit++)
            crc = (crc & 1UL) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
    }
    return crc;
}

static uint32_t FlashRecordCRC32(const FlashHeader* header, const uint8_t* data)
{
    uint32_t crc = FlashUpdateCRC32(0xFFFFFFFFUL, (const uint8_t*)header, offsetof(FlashHeader, crc32));
    return ~FlashUpdateCRC32(crc, data, header->length);
}

static uint8_t FlashSlotValid(FlashSlot slot)
{
    return (uint32_t)slot < (uint32_t)flashSlotCount;
}

static uint8_t FlashReadRecord(const FlashSlotInfo* info, FlashRecord* record)
{
    const FlashHeader* header = (const FlashHeader*)(uintptr_t)info->address;
    const uint8_t* data = (const uint8_t*)(header + 1);

    if (header->magic != FLASH_MAGIC || header->reserved != 0U || header->committed != FLASH_COMMITTED ||
        header->length > FLASH_SECTOR_SIZE - sizeof(FlashHeader) || (!header->length && header->version != 0U))
        return 0;
    if (FlashRecordCRC32(header, data) != header->crc32)
        return 0;
    *record = (FlashRecord){ data, header->length, header->sequence, header->version };
    return 1;
}

static uint8_t FlashReadLegacy(const FlashSlotInfo* info, FlashRecord* record)
{
    const FlashLegacyHeader* header = (const FlashLegacyHeader*)(uintptr_t)info->address;
    const uint8_t* data = (const uint8_t*)(header + 1);

    if (header->magic != FLASH_LEGACY_MAGIC || !header->length || header->length > FLASH_SECTOR_SIZE - sizeof(FlashLegacyHeader))
        return 0;
    if (~FlashUpdateCRC32(0xFFFFFFFFUL, data, header->length) != header->crc32)
        return 0;
    *record = (FlashRecord){ data, header->length, 0U, header->version };
    return 1;
}

static int8_t FlashFindRecord(FlashSlot slot, FlashRecord* record)
{
    FlashRecord a, b;
    uint8_t validA = FlashReadRecord(&slotTable[slot][0], &a);
    uint8_t validB = FlashReadRecord(&slotTable[slot][1], &b);

    if (validA || validB)
    {

        uint8_t index = validB && (!validA || (int32_t)(b.sequence - a.sequence) > 0);
        *record = index ? b : a;
        return (int8_t)index;
    }
    if (FlashReadLegacy(&slotTable[slot][0], record))
        return 0;
    return -1;
}

static uint8_t FlashEraseSector(const FlashSlotInfo* info)
{
    FLASH_EraseInitTypeDef eraseInit = {0};
    uint32_t sectorError = 0;

    eraseInit.TypeErase = FLASH_TYPEERASE_SECTORS;
    eraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    eraseInit.Sector = info->sector;
    eraseInit.NbSectors = 1U;

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    return HAL_FLASHEx_Erase(&eraseInit, &sectorError) == HAL_OK && sectorError == 0xFFFFFFFFUL;
}

static uint8_t FlashProgramBuffer(uint32_t address, const uint8_t* data, uint32_t length)
{
    uint32_t offset = 0;

    while (offset < length)
    {
        uint32_t word = 0xFFFFFFFFUL;
        uint32_t chunk = length - offset;
        if (chunk > 4U)
            chunk = 4U;

        memcpy(&word, data + offset, chunk);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, address + offset, word) != HAL_OK)
            return 0;
        offset += 4U;
    }
    return 1;
}

static uint8_t FlashSaveRecord(FlashSlot slot, uint16_t version, const void* data, uint32_t length)
{
    FlashRecord current = {0};
    int8_t active = FlashFindRecord(slot, &current);
    uint8_t target = active < 0 ? 0U : (uint8_t)(1 - active);
    const FlashSlotInfo* info = &slotTable[slot][target];
    FlashHeader header =
    {
        .magic = FLASH_MAGIC,
        .version = version,
        .length = length,
        .sequence = active < 0 ? 1U : current.sequence + 1U,
        .committed = 0xFFFFFFFFUL
    };
    uint8_t ok = 0;

    header.crc32 = FlashRecordCRC32(&header, (const uint8_t*)data);
    if (HAL_FLASH_Unlock() != HAL_OK)
        return 0;

    IWDG->KR = FLASH_IWDG_RELOAD_KEY;
    if (FlashEraseSector(info) && (IWDG->KR = FLASH_IWDG_RELOAD_KEY, 1U) &&
        FlashProgramBuffer(info->address, (const uint8_t*)&header, offsetof(FlashHeader, committed)) &&
        FlashProgramBuffer(info->address + sizeof(header), (const uint8_t*)data, length))
    {
        const FlashHeader* stored = (const FlashHeader*)(uintptr_t)info->address;

        IWDG->KR = FLASH_IWDG_RELOAD_KEY;
        FLASH_FlushCaches();
        if (memcmp(stored, &header, offsetof(FlashHeader, committed)) == 0 &&
            FlashRecordCRC32(stored, (const uint8_t*)(stored + 1)) == header.crc32)
            ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, info->address + offsetof(FlashHeader, committed), FLASH_COMMITTED) == HAL_OK;
    }
    IWDG->KR = FLASH_IWDG_RELOAD_KEY;
    FLASH_FlushCaches();
    HAL_FLASH_Lock();
    return ok && FlashReadRecord(info, &current);
}

uint8_t FlashWrite(FlashSlot slot, uint16_t version, const void* data, uint32_t length)
{
    if (!FlashSlotValid(slot) || !data || !length || length > FLASH_SECTOR_SIZE - sizeof(FlashHeader))
        return 0;
    return FlashSaveRecord(slot, version, data, length);
}

uint8_t FlashRead(FlashSlot slot, uint16_t version, void* data, uint32_t maxLength, uint32_t* outLength)
{
    FlashRecord record;

    if (!FlashSlotValid(slot) || !data || FlashFindRecord(slot, &record) < 0 ||
        !record.length || record.version != version || record.length > maxLength)
        return 0;
    memcpy(data, record.data, record.length);
    if (outLength)
        *outLength = record.length;
    return 1;
}

uint8_t FlashErase(FlashSlot slot)
{
    if (!FlashSlotValid(slot))
        return 0;

    return FlashSaveRecord(slot, 0U, NULL, 0U);
}

uint8_t FlashValid(FlashSlot slot, uint16_t version)
{
    FlashRecord record;

    return FlashSlotValid(slot) && FlashFindRecord(slot, &record) >= 0 && record.length && record.version == version;
}

FlashStatus FlashGetStatus(FlashSlot slot)
{
    FlashRecord record;

    if (!FlashSlotValid(slot))
        return flashInvalid;
    if (FlashFindRecord(slot, &record) >= 0)
        return record.length ? flashReady : flashEmpty;


    for (uint8_t copy = 0; copy < 2U; copy++)
    {
        const uint32_t* words = (const uint32_t*)(uintptr_t)slotTable[slot][copy].address;
        for (uint32_t i = 0; i < FLASH_SECTOR_SIZE / sizeof(uint32_t); i++)
            if (words[i] != 0xFFFFFFFFUL)
                return flashInvalid;
    }
    return flashEmpty;
}
