#include "OLED.h"
#include "OLEDFont.h"
#include "Delay.h"
#include "Scheduler.h"
#include <string.h>

static const OLED* activeOLED;
static uint8_t gram[8][128];
static uint8_t dirtyMask;
static uint8_t slideSource[8][128];
static uint8_t slideTarget[8][128];
static uint8_t isFullRefresh;

static uint8_t OLEDValid(const OLED* oled)
{
    return oled && oled->bus && oled->address <= 0x7FU;
}

static uint8_t OLEDWriteCommand(const OLED* oled, uint8_t command)
{
    return I2CBusWriteByte(oled->bus, oled->address, 0x00, command);
}

static uint8_t OLEDFlushPage(const OLED* oled, uint8_t page)
{
    if (!OLEDWriteCommand(oled, (uint8_t)(0xB0U | page)) || !OLEDWriteCommand(oled, 0x10U) || !OLEDWriteCommand(oled, 0x00U))
        return 0;

    return I2CBusWriteArray(oled->bus, oled->address, 0x40, gram[page], 128);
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
    dirtyMask = 0;
    for (i = 0; i < 8; i++)
    {
        if (!OLEDFlushPage(oled, i))
            return 0;
    }

    if (!OLEDWriteCommand(oled, 0xAF))
        return 0;

    activeOLED = oled;
    return TaskRegister(10, OLEDRefreshTask);
}

void OLEDRefreshTask()
{
    uint8_t page;
    uint8_t flushed = 0;

    if (!activeOLED || dirtyMask == 0)
        return;

    for (page = 0; page < 8; page++)
    {
        if (!(dirtyMask & (1U << page)))
            continue;

        if (!OLEDFlushPage(activeOLED, page))
            return;

        dirtyMask &= (uint8_t)~(1U << page);
        if (++flushed >= 2U && !isFullRefresh)
            return;
    }
    isFullRefresh = 0;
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
    dirtyMask = 0xFFU;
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
            dirtyMask |= (uint8_t)(1U << page);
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
    uint8_t isChanged = 0;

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
            isChanged = 1;
        }
        x++;
    }

    if (string)
    {
        while (*string != '\0' && x + 6U <= 128U)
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
                    isChanged = 1;
                }
                x++;
            }
        }
    }

    while (x < 128U)
    {
        if (gram[page][x] != mask)
        {
            gram[page][x] = mask;
            isChanged = 1;
        }
        x++;
    }

    if (isChanged)
        dirtyMask |= (uint8_t)(1U << page);
}

void OLEDShowPopup(const OLED* oled, const char* line1, const char* line2)
{
    uint8_t isChanged;
    uint8_t data;
    uint8_t page;
    uint8_t x;

    if (!OLEDValid(oled))
        return;

    for (page = 2; page <= 6; page++)
    {
        isChanged = 0;

        for (x = 0; x < 128; x++)
        {
            data = 0x00U;

            if (x == 4 || x == 123)
                data = 0xFFU;
            else if (x > 4 && x < 123)
            {
                if (page == 2)
                    data = 0x01U;
                else if (page == 6)
                    data = 0x80U;
            }

            if (gram[page][x] != data)
            {
                gram[page][x] = data;
                isChanged = 1;
            }
        }

        if (isChanged)
            dirtyMask |= (uint8_t)(1U << page);
    }

    if (line1)
        OLEDShowString(oled, 4, OLEDGetCenterColumn(line1), line1);
    if (line2)
        OLEDShowString(oled, 6, OLEDGetCenterColumn(line2), line2);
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

        for (x = 0; x < 128U; x++)
            gram[page][x] ^= bit;

        dirtyMask |= (uint8_t)(1U << page);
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

void OLEDSlideCaptureSource(const OLED* oled)
{
    if (OLEDValid(oled))
        memcpy(slideSource, gram, sizeof(gram));
}

void OLEDSlideCaptureTarget(const OLED* oled)
{
    if (OLEDValid(oled))
        memcpy(slideTarget, gram, sizeof(gram));
}

void OLEDSlideCompose(const OLED* oled, uint8_t offset, uint8_t isRight)
{
    uint16_t x;
    uint8_t page;
    uint8_t data;

    if (!OLEDValid(oled))
        return;
    if (offset > 128U)
        offset = 128U;
    for (page = 0; page < 8U; page++)
        for (x = 0; x < 128U; x++)
        {
            if (isRight)
                data = x < offset ? slideTarget[page][128U - offset + x] : slideSource[page][x - offset];
            else
                data = x < 128U - offset ? slideSource[page][x + offset] : slideTarget[page][x - (128U - offset)];
            if (gram[page][x] != data)
            {
                gram[page][x] = data;
                dirtyMask |= (uint8_t)(1U << page);
            }
        }
    isFullRefresh = 1;
}
