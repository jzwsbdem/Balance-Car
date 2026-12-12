#include "Encoder.h"
#include <math.h>

uint8_t EncoderInit(Encoder* encoder)
{
    if (!encoder || !encoder->handle || !encoder->handle->Instance || encoder->isStarted)
        return 0;

    if (__HAL_TIM_GET_AUTORELOAD(encoder->handle) != 65535U || !isfinite(encoder->countsPerRev) || encoder->countsPerRev <= 0.0f)
        return 0;

    __HAL_TIM_SET_COUNTER(encoder->handle, 0);
    encoder->previousCounter = 0;
    encoder->countDelta = 0;
    encoder->speedRPM = 0.0f;
    encoder->isSpeedValid = 0;
    encoder->isInitialized = 1;

    return 1;
}

uint8_t EncoderStart(Encoder* encoder)
{
    if (!encoder || !encoder->isInitialized)
        return 0;

    if (encoder->isStarted)
        return 1;

    __HAL_TIM_SET_COUNTER(encoder->handle, 0);
    encoder->previousCounter = 0;
    encoder->countDelta = 0;
    encoder->speedRPM = 0.0f;
    encoder->isSpeedValid = 0;

    if (HAL_TIM_Encoder_Start(encoder->handle, TIM_CHANNEL_ALL) != HAL_OK)
        return 0;

    encoder->isStarted = 1;

    return 1;
}

uint8_t EncoderStop(Encoder* encoder)
{
    if (!encoder || !encoder->isInitialized)
        return 0;

    if (encoder->isStarted && HAL_TIM_Encoder_Stop(encoder->handle, TIM_CHANNEL_ALL) != HAL_OK)
        return 0;

    encoder->isStarted = 0;
    encoder->countDelta = 0;
    encoder->speedRPM = 0.0f;
    encoder->isSpeedValid = 0;

    return 1;
}

void EncoderReset(Encoder* encoder)
{
    if (!encoder || !encoder->isInitialized)
        return;
    encoder->previousCounter = (uint16_t)__HAL_TIM_GET_COUNTER(encoder->handle);
    encoder->countDelta = 0;
    encoder->speedRPM = 0.0f;
    encoder->isSpeedValid = 0;
}

uint8_t EncoderUpdate(Encoder* encoder, uint32_t sampleMs)
{
    uint16_t currentCounter, difference;
    int32_t delta;

    if (!encoder)
        return 0;

    encoder->isSpeedValid = 0;
    encoder->speedRPM = 0.0f;

    if (!encoder->isInitialized || !encoder->isStarted || !sampleMs)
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

    delta = encoder->isDirInverted ? -delta : delta;

    encoder->previousCounter = currentCounter;
    encoder->countDelta = delta;
    encoder->speedRPM = (float)delta * 60000.0f / (encoder->countsPerRev * (float)sampleMs);
    encoder->isSpeedValid = 1;

    return 1;
}

int32_t EncoderGetCounter(const Encoder* encoder)
{
    uint32_t raw;
    int32_t counter;

    if (!encoder || !encoder->isInitialized)
        return 0;

    raw = __HAL_TIM_GET_COUNTER(encoder->handle) & 65535U;
    counter = raw < 32768U ? (int32_t)raw : (int32_t)raw - 65536;

    return encoder->isDirInverted ? -counter : counter;
}

int32_t EncoderGetDelta(const Encoder* encoder)
{
    return encoder ? encoder->countDelta : 0;
}

float EncoderGetSpeedRPM(const Encoder* encoder)
{
    return encoder && encoder->isSpeedValid ? encoder->speedRPM : 0.0f;
}
