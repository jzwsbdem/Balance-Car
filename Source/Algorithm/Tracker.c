#include "Tracker.h"
#include "MathUtil.h"

#define TRACKER_DEFAULT_DARK_THRESHOLD 85U
#define TRACKER_DEFAULT_MIN_CONTRAST 45U
#define TRACKER_DEFAULT_LOST_FRAMES 3U
#define TRACKER_DIGITAL_CONFIDENCE 0.6f
#define TRACKER_RATE_TAU 0.02f

static const float channelPositions[GREYSCALE_CHANNEL_COUNT] =
{
    -1.0f,
    -5.0f / 7.0f,
    -3.0f / 7.0f,
    -1.0f / 7.0f,
     1.0f / 7.0f,
     3.0f / 7.0f,
     5.0f / 7.0f,
     1.0f
};

uint8_t TrackerInit(Tracker* track, const TrackerConfig* config)
{
    if (!track)
        return 0;

    track->isInitialized = 0;

    if (config)
    {
        if (config->darkThreshold == 0U || config->lostFrames == 0U)
            return 0;
        track->config = *config;
    }
    else
    {
        track->config.darkThreshold = TRACKER_DEFAULT_DARK_THRESHOLD;
        track->config.minContrast = TRACKER_DEFAULT_MIN_CONTRAST;
        track->config.lostFrames = TRACKER_DEFAULT_LOST_FRAMES;
        track->config.useDigitalFallback = 1U;
    }

    track->isInitialized = 1;
    TrackerReset(track);
    return 1;
}

void TrackerReset(Tracker* track)
{
    if (!track)
        return;

    track->data = (TrackerData){0};
    FLowPassInit(&track->rateFilter, TRACKER_RATE_TAU, 0.0f);
    track->data.isLost = 1;
    track->lostCount = track->config.lostFrames;
}

uint8_t TrackerUpdate(Tracker* track, const GreyscaleData* input)
{
    uint8_t i;
    uint8_t minVal = 255U;
    uint8_t maxVal = 0U;
    uint8_t activeCount = 0;
    float weightSum = 0.0f;
    float posSum = 0.0f;
    float position = 0.0f;
    float confidence = 0.0f;
    uint8_t isDetected = 0;

    if (!track || !track->isInitialized)
        return 0;

    if (!input || !input->isValid)
    {
        track->data.isValid = 0;
        track->data.isLineDetected = 0;
        track->data.confidence = 0.0f;
        track->data.activeCount = 0;
        if (track->lostCount < track->config.lostFrames)
            track->lostCount++;
        track->data.isLost = track->lostCount >= track->config.lostFrames ? 1U : 0U;
        track->data.position = track->data.lastPosition;
        return 0;
    }

    for (i = 0; i < GREYSCALE_CHANNEL_COUNT; i++)
    {
        uint8_t val = input->values[i];
        if (val < minVal)
            minVal = val;
        if (val > maxVal)
            maxVal = val;

        if (val < track->config.darkThreshold)
        {
            float weight = (float)(track->config.darkThreshold - val) / (float)track->config.darkThreshold;
            weightSum += weight;
            posSum += weight * channelPositions[i];
            activeCount++;
        }
    }

    if (activeCount > 0U && weightSum > 0.0f &&
        ((uint8_t)(maxVal - minVal) >= track->config.minContrast ||
         (uint8_t)(track->config.darkThreshold - minVal) >= track->config.minContrast))
    {
        float darkness = (float)(track->config.darkThreshold - minVal) / (float)track->config.darkThreshold;
        float contrast = (float)(maxVal - minVal) / 255.0f;

        position = MathClamp(posSum / weightSum, -1.0f, 1.0f);
        confidence = MathClamp(darkness * 0.6f + contrast * 0.4f, 0.0f, 1.0f);
        isDetected = 1U;
    }
    else if (track->config.useDigitalFallback && input->digital != 0xFFU &&
        (uint8_t)(maxVal - minVal) >= track->config.minContrast)
    {
        activeCount = 0;
        posSum = 0.0f;
        for (i = 0; i < GREYSCALE_CHANNEL_COUNT; i++)
        {
            if (((input->digital >> i) & 1U) == 0U)
            {
                posSum += channelPositions[i];
                activeCount++;
            }
        }
        if (activeCount > 0U)
        {
            position = MathClamp(posSum / (float)activeCount, -1.0f, 1.0f);
            confidence = TRACKER_DIGITAL_CONFIDENCE;
            isDetected = 1U;
        }
    }

    track->data.isValid = 1U;
    track->data.activeCount = activeCount;
    track->data.isLineDetected = isDetected;

    if (isDetected && isfinite(position) && isfinite(confidence))
    {
        track->lostCount = 0;
        track->data.position = position;
        track->data.lastPosition = track->data.position;
        track->data.confidence = confidence;
        track->data.isLost = 0;
    }
    else
    {
        if (track->lostCount < track->config.lostFrames)
            track->lostCount++;
        track->data.position = track->data.lastPosition;
        track->data.confidence = 0.0f;
        track->data.isLost = track->lostCount >= track->config.lostFrames ? 1U : 0U;
    }

    return 1;
}

static float correctionGains[trackerCorrectionGainCount] = { 2.2f, 0.15f };

uint8_t TrackerGetCorrectionGain(TrackerCorrectionGain id, float* value)
{
    if ((unsigned)id >= trackerCorrectionGainCount || !value)
        return 0;
    *value = correctionGains[id];
    return 1;
}

uint8_t TrackerSetCorrectionGain(TrackerCorrectionGain id, float value)
{
    if ((unsigned)id >= trackerCorrectionGainCount || !isfinite(value) || value < 0.0f || value > 20.0f)
        return 0;
    correctionGains[id] = value;
    return 1;
}

float TrackerUpdateCorrection(Tracker* tracker, const GreyscaleData* grey, uint32_t* lastLineTickMs)
{
    uint8_t wasDetected = tracker->data.isLineDetected;
    float previous = tracker->data.position;
    uint32_t elapsed = grey->tick - *lastLineTickMs;
    float rate = 0.0f;

    TrackerUpdate(tracker, grey);
    if (!tracker->data.isLineDetected)
    {
        FLowPassReset(&tracker->rateFilter, 0.0f);
        return 0.0f;
    }

    if (wasDetected && elapsed)
    {
        float dt = elapsed * 0.001f;
        float rawRate = (tracker->data.position - previous) / dt;
        if (FLowPassUpdate(&tracker->rateFilter, rawRate, dt))
            rate = tracker->rateFilter.value;
    }
    else
        FLowPassReset(&tracker->rateFilter, 0.0f);
    *lastLineTickMs = grey->tick;
    return -correctionGains[trackerCorrectionKp] * tracker->data.position - correctionGains[trackerCorrectionKd] * rate;
}
