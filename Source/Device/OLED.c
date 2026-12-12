#include "OLED.h"
#include "OLEDFont.h"
#include "Delay.h"
#include "Scheduler.h"
#include <string.h>

#define OLED_TILE_WIDTH 16U
#define OLED_TILES_PER_PAGE (OLED_WIDTH / OLED_TILE_WIDTH)
#define OLED_TILE_FULL_MASK ((1U << OLED_TILES_PER_PAGE) - 1U)
#define OLED_TOTAL_TILES (OLED_PAGES * OLED_TILES_PER_PAGE)
#define OLED_REFRESH_PERIOD_MS 5U

static const OLED* activeOLED;
static uint8_t gram[OLED_PAGES][OLED_WIDTH];
static uint8_t sentGram[OLED_PAGES][OLED_WIDTH];
static uint8_t dirtyTiles[OLED_PAGES];
static uint8_t uncertainTiles[OLED_PAGES];
static uint8_t nextTile;

static uint8_t OLEDValid(const OLED* oled)
{
    return oled && oled->bus && oled->address <= 0x7FU;
}

static void OLEDMarkDirty(uint8_t page, uint8_t x)
{
    dirtyTiles[page] |= (uint8_t)(1U << (x / OLED_TILE_WIDTH));
}

static void OLEDMarkAllDirty()
{
    memset(dirtyTiles, OLED_TILE_FULL_MASK, sizeof(dirtyTiles));
}

static uint8_t OLEDTilePending(uint8_t page, uint8_t tile)
{
    uint8_t mask = (uint8_t)(1U << tile);
    uint8_t col = (uint8_t)(tile * OLED_TILE_WIDTH);

    return (dirtyTiles[page] & mask) && ((uncertainTiles[page] & mask) || memcmp(&gram[page][col], &sentGram[page][col], OLED_TILE_WIDTH) != 0);
}

static uint8_t OLEDWriteCommand(const OLED* oled, uint8_t command)
{
    return I2CBusWriteByte(oled->bus, oled->address, 0x00, command);
}

static uint8_t OLEDFlushTile(const OLED* oled, uint8_t page, uint8_t tile)
{
    uint8_t col = (uint8_t)(tile * OLED_TILE_WIDTH);
    const uint8_t commands[] = { (uint8_t)(0xB0U | page), (uint8_t)(0x10U | (col >> 4)), (uint8_t)(col & 0x0FU) };

    if (!I2CBusWriteArray(oled->bus, oled->address, 0x00, commands, sizeof(commands)))
        return 0;

    return I2CBusWriteArray(oled->bus, oled->address, 0x40, &gram[page][col], OLED_TILE_WIDTH);
}

static uint8_t OLEDFlushPage(const OLED* oled, uint8_t page)
{
    if (!OLEDWriteCommand(oled, (uint8_t)(0xB0U | page)) || !OLEDWriteCommand(oled, 0x10U) || !OLEDWriteCommand(oled, 0x00U))
        return 0;

    return I2CBusWriteArray(oled->bus, oled->address, 0x40, gram[page], OLED_WIDTH);
}

static uint32_t OLEDPow(uint32_t x, uint32_t y)
{
    uint32_t result = 1;
    while (y--)
        result *= x;
    return result;
}

uint8_t OLEDInit(const OLED* oled)
{
    static const uint8_t commands[] =
    {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF,
        0xD9, 0xF1, 0xDB, 0x30, 0xA4, 0xA6, 0x8D, 0x14
    };
    uint8_t i;

    activeOLED = NULL;
    if (!OLEDValid(oled))
        return 0;

    if (!I2CBusInit(oled->bus))
        return 0;

    DelayMs(100);

    for (i = 0; i < sizeof(commands); i++)
    {
        if (!OLEDWriteCommand(oled, commands[i]))
            return 0;
    }

    memset(gram, 0, sizeof(gram));
    memset(dirtyTiles, 0, sizeof(dirtyTiles));
    nextTile = 0;
    for (i = 0; i < OLED_PAGES; i++)
    {
        if (!OLEDFlushPage(oled, i))
            return 0;
    }

    if (!OLEDWriteCommand(oled, 0xAF) || !TaskRegisterPriority(OLED_REFRESH_PERIOD_MS, OLEDRefreshTask, taskPriorityBackground))
        return 0;
    memset(sentGram, 0, sizeof(sentGram));
    memset(uncertainTiles, 0, sizeof(uncertainTiles));
    activeOLED = oled;
    return 1;
}

void OLEDRefreshTask()
{
    uint8_t offset;
    uint8_t slot;
    uint8_t page;
    uint8_t tile;
    uint8_t mask;
    uint8_t col;

    if (!activeOLED)
        return;

    for (offset = 0; offset < OLED_TOTAL_TILES; offset++)
    {
        slot = (uint8_t)((nextTile + offset) % OLED_TOTAL_TILES);
        page = (uint8_t)(slot / OLED_TILES_PER_PAGE);
        tile = (uint8_t)(slot % OLED_TILES_PER_PAGE);
        mask = (uint8_t)(1U << tile);
        if (!OLEDTilePending(page, tile))
        {
            dirtyTiles[page] &= (uint8_t)~mask;
            continue;
        }

        nextTile = (uint8_t)((slot + 1U) % OLED_TOTAL_TILES);
        if (!OLEDFlushTile(activeOLED, page, tile))
        {
            uncertainTiles[page] |= mask;
            return;
        }
        col = (uint8_t)(tile * OLED_TILE_WIDTH);
        memcpy(&sentGram[page][col], &gram[page][col], OLED_TILE_WIDTH);
        dirtyTiles[page] &= (uint8_t)~mask;
        uncertainTiles[page] &= (uint8_t)~mask;
        return;
    }
}

uint8_t OLEDProbe(const OLED* oled)
{
    if (!OLEDValid(oled))
        return 0;

    return I2CBusProbe(oled->bus, oled->address);
}

void OLEDClear(const OLED* oled)
{
    if (!OLEDValid(oled))
        return;

    memset(gram, 0, sizeof(gram));
    OLEDMarkAllDirty();
}

uint8_t OLEDGetCenterColumn(const char* string)
{
    size_t length;

    if (!string)
        return 1U;

    length = strlen(string);
    if (length > 21U)
        length = 21U;

    return (uint8_t)((22U - length) / 2U + 1U);
}

void OLEDShowChar(const OLED* oled, uint8_t line, uint8_t column, char ch)
{
    OLEDShowCharEx(oled, line, column, ch, 0);
}

static void OLEDWriteChar(uint8_t line, uint8_t column, char ch, uint8_t isInverted)
{
    uint8_t data;
    uint8_t page;
    uint8_t x;
    uint8_t mask;
    uint8_t i;

    if ((uint8_t)ch < 32 || (uint8_t)ch > 126)
        ch = '?';

    page = (uint8_t)(line - 1U);
    x = (uint8_t)((column - 1U) * 6U);
    mask = isInverted ? 0xFFU : 0x00U;

    for (i = 0; i < 6; i++)
    {
        data = (uint8_t)(oledFont6x8[(uint8_t)ch - 32U][i] ^ mask);
        if (gram[page][x + i] != data)
        {
            gram[page][x + i] = data;
            OLEDMarkDirty(page, (uint8_t)(x + i));
        }
    }
}

void OLEDShowCharEx(const OLED* oled, uint8_t line, uint8_t column, char ch, uint8_t isInverted)
{
    if (!OLEDValid(oled) || line < 1 || line > 8 || column < 1 || column > 21)
        return;

    OLEDWriteChar(line, column, ch, isInverted);
}

void OLEDShowString(const OLED* oled, uint8_t line, uint8_t column, const char* string)
{
    uint8_t i;

    if (!OLEDValid(oled) || !string || line < 1 || line > 8 || column < 1 || column > 21)
        return;

    for (i = 0; i < 22 - column && string[i] != '\0'; i++)
        OLEDWriteChar(line, (uint8_t)(column + i), string[i], 0);
}

void OLEDShowLine(const OLED* oled, uint8_t line, uint8_t column, const char* string, uint8_t isInverted)
{
    char ch;
    uint8_t data;
    uint8_t page;
    uint8_t x = 0;
    uint8_t startX;
    uint8_t mask;
    uint8_t i;

    if (!OLEDValid(oled) || line < 1 || line > 8 || column < 1 || column > 21)
        return;

    page = (uint8_t)(line - 1U);
    startX = (uint8_t)((column - 1U) * 6U);
    mask = isInverted ? 0xFFU : 0x00U;

    while (x < startX)
    {
        if (gram[page][x] != mask)
        {
            gram[page][x] = mask;
            OLEDMarkDirty(page, x);
        }
        x++;
    }

    if (string)
    {
        while (*string != '\0' && x + 6U <= OLED_WIDTH)
        {
            ch = *string++;
            if ((uint8_t)ch < 32U || (uint8_t)ch > 126U)
                ch = '?';
            for (i = 0; i < 6; i++)
            {
                data = (uint8_t)(oledFont6x8[(uint8_t)ch - 32U][i] ^ mask);
                if (gram[page][x] != data)
                {
                    gram[page][x] = data;
                    OLEDMarkDirty(page, x);
                }
                x++;
            }
        }
    }

    while (x < OLED_WIDTH)
    {
        if (gram[page][x] != mask)
        {
            gram[page][x] = mask;
            OLEDMarkDirty(page, x);
        }
        x++;
    }
}

void OLEDInvertRows(const OLED* oled, uint8_t y, uint8_t height)
{
    uint8_t page;
    uint8_t bit;
    uint8_t row;
    uint8_t x;

    if (!OLEDValid(oled) || height == 0 || y >= 64U)
        return;

    if ((uint16_t)y + height > 64U)
        height = (uint8_t)(64U - y);

    for (row = y; row < (uint8_t)(y + height); row++)
    {
        page = (uint8_t)(row / 8U);
        bit = (uint8_t)(1U << (row % 8U));

        for (x = 0; x < OLED_WIDTH; x++)
            gram[page][x] ^= bit;

        dirtyTiles[page] = OLED_TILE_FULL_MASK;
    }
}

void OLEDShowNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
    uint8_t i;

    if (!OLEDValid(oled) || line < 1 || line > 8 || column < 1 || column > 21)
        return;

    if (length > 10)
        length = 10;

    for (i = 0; i < length && column + i <= 21U; i++)
        OLEDWriteChar(line, (uint8_t)(column + i), (char)(number / OLEDPow(10, length - i - 1) % 10 + '0'), 0);
}

void OLEDShowSignedNum(const OLED* oled, uint8_t line, uint8_t column, int32_t number, uint8_t length)
{
    uint8_t i;
    uint32_t absNumber;

    if (!OLEDValid(oled) || line < 1 || line > 8 || column < 1 || column > 21)
        return;

    OLEDWriteChar(line, column, number >= 0 ? '+' : '-', 0);
    absNumber = number >= 0 ? (uint32_t)number : 0U - (uint32_t)number;

    if (length > 10)
        length = 10;

    for (i = 0; i < length && column + i < 21U; i++)
        OLEDWriteChar(line, (uint8_t)(column + i + 1), (char)(absNumber / OLEDPow(10, length - i - 1) % 10 + '0'), 0);
}

void OLEDShowHexNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
    uint8_t i;
    uint8_t singleNumber;

    if (!OLEDValid(oled) || line < 1 || line > 8 || column < 1 || column > 21)
        return;

    if (length > 8)
        length = 8;

    for (i = 0; i < length && column + i <= 21U; i++)
    {
        singleNumber = (uint8_t)((number >> (4U * (length - i - 1))) & 15U);
        OLEDWriteChar(line, (uint8_t)(column + i), (char)(singleNumber < 10 ? singleNumber + '0' : singleNumber - 10 + 'A'), 0);
    }
}

void OLEDShowBinNum(const OLED* oled, uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
    uint8_t i;

    if (!OLEDValid(oled) || line < 1 || line > 8 || column < 1 || column > 21)
        return;

    if (length > 32)
        length = 32;

    for (i = 0; i < length && column + i <= 21U; i++)
        OLEDWriteChar(line, (uint8_t)(column + i), (char)(((number >> (length - i - 1)) & 1U) + '0'), 0);
}

void OLEDReadBuffer(const OLED* oled, uint8_t buffer[OLED_PAGES][OLED_WIDTH])
{
    if (!OLEDValid(oled) || !buffer)
        return;

    memcpy(buffer, gram, sizeof(gram));
}

void OLEDWritePage(const OLED* oled, uint8_t page, const uint8_t data[OLED_WIDTH])
{
    uint8_t x;

    if (!OLEDValid(oled) || page >= OLED_PAGES || !data)
        return;

    for (x = 0; x < OLED_WIDTH; x++)
    {
        if (gram[page][x] != data[x])
        {
            gram[page][x] = data[x];
            OLEDMarkDirty(page, x);
        }
    }
}

void OLEDRequestFullRefresh(const OLED* oled)
{
    if (!OLEDValid(oled))
        return;

    memset(uncertainTiles, OLED_TILE_FULL_MASK, sizeof(uncertainTiles));
    OLEDMarkAllDirty();
}
