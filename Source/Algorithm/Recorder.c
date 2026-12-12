#include "Recorder.h"
#include "MathUtil.h"

#define RECORDER_DEFAULT_STEP 0.03f
#define RECORDER_SEARCH_WINDOW 12U
#define RECORDER_END_MARGIN 0.10f
#define RECORDER_TURN_STEP MATH_DEG2RAD(15.0f)
#define RECORDER_TURN_SPAN MATH_DEG2RAD(45.0f)
#define RECORDER_TURN_RADIUS 0.03f
#define RECORDER_POSITION_EPS 0.0001f

static uint8_t RecorderPoseValid(const NavigatorPose* pose)
{
    return pose && pose->isValid && isfinite(pose->x) && isfinite(pose->y) && isfinite(pose->yaw) && isfinite(pose->distance);
}

static float RecorderDist(float x1, float y1, float x2, float y2)
{
    return hypotf(x2 - x1, y2 - y1);
}

uint8_t RecorderInit(Recorder* recorder, float stepDistance)
{
    if (!recorder || !isfinite(stepDistance) || stepDistance < 0.0f)
        return 0;

    recorder->isInitialized = 0;
    recorder->stepDistance = stepDistance > 0.0f ? stepDistance : RECORDER_DEFAULT_STEP;
    recorder->isInitialized = 1;
    RecorderClear(recorder);
    return 1;
}

void RecorderClear(Recorder* recorder)
{
    if (!recorder)
        return;

    recorder->count = 0;
    recorder->cursor = 0;
    recorder->isFull = 0;
    recorder->isTurning = 0;
}

static uint8_t RecorderPush(Recorder* recorder, RecorderPoint point)
{
    if (recorder->count >= RECORDER_MAX_POINTS)
    {
        recorder->isFull = 1;
        return 0;
    }
    recorder->points[recorder->count++] = point;
    recorder->isFull = recorder->count >= RECORDER_MAX_POINTS;
    return 1;
}

static uint8_t RecorderIsTurn(const Recorder* recorder, uint16_t index)
{
    return index > 0U && recorder->points[index].distance == recorder->points[index - 1U].distance;
}

static uint8_t RecorderRecordTurn(Recorder* recorder, const NavigatorPose* pose)
{
    RecorderPoint* last = &recorder->points[recorder->count - 1U];
    float gap = RecorderDist(last->x, last->y, pose->x, pose->y);


    if (!recorder->isTurning && gap > RECORDER_POSITION_EPS)
    {
        if (!RecorderPush(recorder, (RecorderPoint){ pose->x, pose->y, last->yaw, last->distance + gap }))
            return 0;
        last = &recorder->points[recorder->count - 1U];
    }
    recorder->isTurning = 1;
    if (fabsf(pose->yaw - last->yaw) < 0.0001f)
        return 1;


    if (RecorderIsTurn(recorder, recorder->count - 1U))
    {
        const RecorderPoint* previous = &recorder->points[recorder->count - 2U];
        if ((pose->yaw - last->yaw) * (last->yaw - previous->yaw) >= 0.0f &&
            fabsf(pose->yaw - previous->yaw) <= RECORDER_TURN_SPAN)
        {
            last->yaw = pose->yaw;
            return 1;
        }
    }
    return RecorderPush(recorder, (RecorderPoint){ last->x, last->y, pose->yaw, last->distance });
}

uint8_t RecorderAppend(Recorder* recorder, const NavigatorPose* pose, uint8_t isStopped)
{
    const RecorderPoint* last;
    float gap;

    if (!recorder || !recorder->isInitialized || !RecorderPoseValid(pose))
        return 0;
    if (recorder->count == 0U)
        return RecorderPush(recorder, (RecorderPoint){ pose->x, pose->y, pose->yaw, 0.0f });

    last = &recorder->points[recorder->count - 1U];
    gap = RecorderDist(last->x, last->y, pose->x, pose->y);
    if (!isfinite(gap))
        return 0;

    if (recorder->isTurning)
    {
        if (!RecorderRecordTurn(recorder, pose))
            return 0;
        if (isStopped && gap < recorder->stepDistance)
            return 1;
        recorder->isTurning = 0;
        last = &recorder->points[recorder->count - 1U];
    }
    if (isStopped && gap < recorder->stepDistance && fabsf(pose->yaw - last->yaw) >= RECORDER_TURN_STEP)
        return RecorderRecordTurn(recorder, pose);
    if (gap < recorder->stepDistance)
        return 1;

    return RecorderPush(recorder, (RecorderPoint){ pose->x, pose->y, pose->yaw, last->distance + gap });
}

uint8_t RecorderFinish(Recorder* recorder, const NavigatorPose* pose, uint8_t isStopped)
{
    if (!RecorderAppend(recorder, pose, isStopped))
        return 0;

    const RecorderPoint* last = &recorder->points[recorder->count - 1U];
    if (isStopped && fabsf(pose->yaw - last->yaw) >= MATH_DEG2RAD(1.0f))
        return RecorderRecordTurn(recorder, pose);
    if (recorder->isTurning)
        return 1;

    float gap = RecorderDist(last->x, last->y, pose->x, pose->y);
    if (gap <= RECORDER_POSITION_EPS)
        return 1;
    return RecorderPush(recorder, (RecorderPoint){ pose->x, pose->y, pose->yaw, last->distance + gap });
}

void RecorderResetFollow(Recorder* recorder)
{
    if (!recorder)
        return;

    recorder->cursor = 0;
}

uint8_t RecorderFollow(Recorder* recorder, const NavigatorPose* pose, float lookahead, float goalRadius, RecorderOutput* out)
{
    uint16_t endSearch;
    uint16_t stopIndex;
    uint16_t turnIndex;
    uint16_t bestIdx;
    uint16_t targetIdx;
    uint16_t i;
    float bestDist;
    float goalDist;
    float remaining;
    float dx;
    float dy;
    float heading;
    const RecorderPoint* last;
    const RecorderPoint* target;

    if (!out)
        return 0;

    *out = (RecorderOutput){0};
    if (!recorder || !recorder->isInitialized || recorder->count == 0U || !RecorderPoseValid(pose))
        return 0;
    if (!isfinite(lookahead) || lookahead <= 0.0f || !isfinite(goalRadius) || goalRadius < 0.0f)
        return 0;

    if (recorder->cursor >= recorder->count)
        recorder->cursor = (uint16_t)(recorder->count - 1U);

    turnIndex = recorder->count;
    stopIndex = (uint16_t)(recorder->count - 1U);
    for (i = (uint16_t)(recorder->cursor + 1U); i < recorder->count; i++)
    {
        if (RecorderIsTurn(recorder, i))
        {
            turnIndex = i;
            stopIndex = i - 1U;
            break;
        }
    }

    endSearch = (uint16_t)(recorder->cursor + RECORDER_SEARCH_WINDOW);
    if (endSearch > stopIndex)
        endSearch = stopIndex;

    bestIdx = recorder->cursor;
    bestDist = RecorderDist(pose->x, pose->y, recorder->points[bestIdx].x, recorder->points[bestIdx].y);
    for (i = (uint16_t)(recorder->cursor + 1U); i <= endSearch; i++)
    {
        float d = RecorderDist(pose->x, pose->y, recorder->points[i].x, recorder->points[i].y);
        if (d < bestDist)
        {
            bestDist = d;
            bestIdx = i;
        }
    }
    recorder->cursor = bestIdx;

    targetIdx = stopIndex;
    for (i = bestIdx; i <= stopIndex; i++)
    {
        if (RecorderDist(pose->x, pose->y, recorder->points[i].x, recorder->points[i].y) >= lookahead)
        {
            targetIdx = i;
            break;
        }
    }

    last = &recorder->points[recorder->count - 1U];
    target = &recorder->points[targetIdx];
    goalDist = RecorderDist(pose->x, pose->y, last->x, last->y);
    remaining = last->distance - recorder->points[bestIdx].distance;
    if (remaining < 0.0f)
        remaining = 0.0f;

    dx = target->x - pose->x;
    dy = target->y - pose->y;
    heading = (dx == 0.0f && dy == 0.0f) ? pose->yaw : atan2f(dy, dx);
    if (!isfinite(bestDist) || !isfinite(goalDist) || !isfinite(remaining) || !isfinite(heading))
        return 0;

    out->targetX = target->x;
    out->targetY = target->y;
    out->targetHeading = heading;
    out->remainingDist = remaining;
    out->crossTrackError = bestDist;
    out->cursor = bestIdx;
    out->stopDistance = fmaxf(0.0f, recorder->points[stopIndex].distance - recorder->points[bestIdx].distance);
    out->isReached = turnIndex == recorder->count && remaining <= RECORDER_END_MARGIN && goalDist <= goalRadius;
    if (turnIndex < recorder->count && out->stopDistance <= RECORDER_END_MARGIN &&
        RecorderDist(pose->x, pose->y, recorder->points[stopIndex].x, recorder->points[stopIndex].y) <= RECORDER_TURN_RADIUS)
    {
        out->isTurn = 1;
        out->cursor = turnIndex;
        out->targetHeading = recorder->points[turnIndex].yaw;
    }
    out->isValid = 1U;
    return 1;
}
