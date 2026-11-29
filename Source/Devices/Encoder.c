#include "Encoder.h"

static uint8_t EncoderValid(const Encoder* encoder)
{
    return encoder && encoder->handle && encoder->handle->Instance &&
           __HAL_TIM_GET_AUTORELOAD(encoder->handle) == 65535U;
}

uint8_t EncoderInit(Encoder* encoder)
{
    if (!EncoderValid(encoder) || encoder->started)
        return 0;

    __HAL_TIM_SET_COUNTER(encoder->handle, 0);
    encoder->previousCounter = 0;
    encoder->countDelta = 0;
    encoder->speedRPM = 0.0f;
    encoder->speedValid = 0;
    encoder->initialized = 1;

    return 1;
}

uint8_t EncoderStart(Encoder* encoder)
{
    if (!EncoderValid(encoder) || !encoder->initialized)
        return 0;

    if (encoder->started)
        return 1;

    __HAL_TIM_SET_COUNTER(encoder->handle, 0);
    encoder->previousCounter = 0;
    encoder->countDelta = 0;
    encoder->speedRPM = 0.0f;
    encoder->speedValid = 0;

    if (HAL_TIM_Encoder_Start(encoder->handle, TIM_CHANNEL_ALL) != HAL_OK)
        return 0;

    encoder->started = 1;

    return 1;
}

uint8_t EncoderStop(Encoder* encoder)
{
    if (!EncoderValid(encoder) || !encoder->initialized)
        return 0;

    if (encoder->started && HAL_TIM_Encoder_Stop(encoder->handle, TIM_CHANNEL_ALL) != HAL_OK)
        return 0;

    encoder->started = 0;
    encoder->countDelta = 0;
    encoder->speedRPM = 0.0f;
    encoder->speedValid = 0;

    return 1;
}

uint8_t EncoderUpdate(Encoder* encoder, uint32_t sampleMs)
{
    uint16_t currentCounter, difference;
    int32_t delta;

    if (!encoder)
        return 0;

    encoder->speedValid = 0;
    encoder->speedRPM = 0.0f;

    if (!EncoderValid(encoder) || !encoder->initialized || !encoder->started || !sampleMs)
        return 0;

    currentCounter = (uint16_t)__HAL_TIM_GET_COUNTER(encoder->handle);
    difference = (uint16_t)(currentCounter - encoder->previousCounter);

    if (difference == 32768U)
    {
        encoder->previousCounter = currentCounter;
        encoder->countDelta = 0;

        return 0;
    }

    delta = difference < 32768U ? (int32_t)difference : (int32_t)difference - 65536;

    if (encoder->invertDir)
        delta = -delta;

    encoder->previousCounter = currentCounter;
    encoder->countDelta = delta;
    encoder->speedValid = 0;
    encoder->speedRPM = 0.0f;

    if (!encoder->countsPerRev)
        return 0;

    encoder->speedRPM = (float)delta * 60000.0f /
                        ((float)encoder->countsPerRev * (float)sampleMs);
    encoder->speedValid = 1;

    return 1;
}

int32_t EncoderGetCounter(const Encoder* encoder)
{
    uint32_t raw;
    int32_t counter;

    if (!EncoderValid(encoder) || !encoder->initialized)
        return 0;

    raw = __HAL_TIM_GET_COUNTER(encoder->handle) & 65535U;
    counter = raw < 32768U ? (int32_t)raw : (int32_t)raw - 65536;

    return encoder->invertDir ? -counter : counter;
}

int32_t EncoderGetDelta(const Encoder* encoder)
{
    return encoder ? encoder->countDelta : 0;
}

float EncoderGetSpeedRPM(const Encoder* encoder)
{
    return encoder && encoder->speedValid ? encoder->speedRPM : 0.0f;
}
