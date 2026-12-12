#include "Bluetooth.h"
#include "Timer.h"
#include "MathUtil.h"
#include <string.h>

static uint8_t BluetoothParseInt(const char* text, int32_t* value, const char** next)
{
    int32_t sign = 1;
    int32_t result = 0;
    uint8_t hasDigit = 0;

    if (!text || !value)
        return 0;

    if (*text == '-')
    {
        sign = -1;
        text++;
    }
    else if (*text == '+')
    {
        text++;
    }

    while (*text >= '0' && *text <= '9')
    {
        if (result <= 1000)
            result = result * 10 + (int32_t)(*text - '0');
        hasDigit = 1;
        text++;
    }

    if (!hasDigit)
        return 0;

    *value = sign * result;
    if (next)
        *next = text;
    return 1;
}

static uint8_t BluetoothParseLine(Bluetooth* bt, uint32_t now)
{
    const char* p = bt->lineBuffer;
    int32_t thr;
    int32_t turn;

    if (bt->lineLength == 0U)
        return 0;

    if (p[0] == 'S' || p[0] == 's')
    {
        bt->command.throttle = 0.0f;
        bt->command.turn = 0.0f;
        bt->command.tick = now;
        bt->command.isValid = 1;
        return 1;
    }

    if (p[0] == 'H' || p[0] == 'h')
    {
        if (!bt->command.isValid)
            bt->command.tick = now;
        bt->command.isHorn = 1;
        return 1;
    }

    if ((p[0] == 'J' || p[0] == 'j') && p[1] == ',')
    {
        p += 2;
        if (!BluetoothParseInt(p, &thr, &p) || *p != ',')
            return 0;
        p++;
        if (!BluetoothParseInt(p, &turn, &p))
            return 0;

        bt->command.throttle = MathClamp((float)thr * 0.01f, -1.0f, 1.0f);
        bt->command.turn = MathClamp((float)turn * 0.01f, -1.0f, 1.0f);
        bt->command.tick = now;
        bt->command.isValid = 1;
        return 1;
    }

    return 0;
}

static uint8_t BluetoothHandleByte(Bluetooth* bt, uint8_t byte, uint32_t now)
{
    if (byte == '$')
    {
        bt->isCapturing = 1;
        bt->lineLength = 0;
        bt->lineTick = now;
        return 0;
    }

    if (bt->isCapturing)
    {
        if (byte == '\n' || byte == '\r')
        {
            bt->lineBuffer[bt->lineLength] = '\0';
            bt->isCapturing = 0;
            return BluetoothParseLine(bt, bt->lineTick);
        }
        if (bt->lineLength + 1U < BLUETOOTH_LINE_SIZE)
            bt->lineBuffer[bt->lineLength++] = (char)byte;
        else
            bt->isCapturing = 0;
        return 0;
    }

    switch (byte)
    {
        case '0':
            bt->command.throttle = 0.0f;
            bt->command.turn = 0.0f;
            break;
        case '1':
            bt->command.throttle = 1.0f;
            bt->command.turn = 0.0f;
            break;
        case '2':
            bt->command.throttle = -1.0f;
            bt->command.turn = 0.0f;
            break;
        case '3':
            bt->command.throttle = 0.0f;
            bt->command.turn = 1.0f;
            break;
        case '4':
            bt->command.throttle = 0.0f;
            bt->command.turn = -1.0f;
            break;
        case '5':
            if (!bt->command.isValid)
                bt->command.tick = now;
            bt->command.isHorn = 1;
            return 1;
        default:
            return 0;
    }

    bt->command.tick = now;
    bt->command.isValid = 1;
    return 1;
}

uint8_t BluetoothInit(Bluetooth* bt)
{
    if (!bt || !bt->serial)
        return 0;

    bt->isInitialized = 0;
    BluetoothReset(bt);
    bt->isInitialized = 1;
    return 1;
}

void BluetoothReset(Bluetooth* bt)
{
    if (!bt)
        return;

    bt->command = (BluetoothCommand){0};
    memset(bt->lineBuffer, 0, sizeof(bt->lineBuffer));
    bt->lineLength = 0;
    bt->lineTick = 0;
    bt->isCapturing = 0;
}

void BluetoothFeedByte(Bluetooth* bt, uint8_t byte)
{
    BluetoothFeedTimedByte(bt, byte, TimerGetTick());
}

void BluetoothFeedTimedByte(Bluetooth* bt, uint8_t byte, uint32_t tick)
{
    if (bt && bt->isInitialized)
        BluetoothHandleByte(bt, byte, tick);
}

uint8_t BluetoothTakeCommand(Bluetooth* bt, BluetoothCommand* out)
{
    if (!bt || !bt->isInitialized || !out || (!bt->command.isValid && !bt->command.isHorn))
        return 0;

    *out = bt->command;
    bt->command.isHorn = 0;
    bt->command.isValid = 0;
    return 1;
}
