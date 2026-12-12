#include "Anchor.h"
#include <math.h>

#define ANCHOR_PERIOD_MS 40U
#define ANCHOR_MIN_SPEED 0.05f
#define ANCHOR_MAX_SPEED 0.40f

static float sharedKp = 0.0f;
static float sharedSpeedLimit = ANCHOR_MAX_SPEED;

static void AnchorSync(Anchor* anchor)
{
    anchor->pid.kp = sharedKp;
    anchor->pid.ki = 0.0f;
    anchor->pid.kd = 0.0f;
    anchor->pid.outputLimit = sharedSpeedLimit;
}

uint8_t AnchorInit(Anchor* anchor)
{
    if (!anchor)
        return 0;

    *anchor = (Anchor){ .pid = { .kp = sharedKp, .outputLimit = sharedSpeedLimit } };
    return PIDInit(&anchor->pid);
}

void AnchorCapture(Anchor* anchor, float position, uint32_t now)
{
    AnchorSync(anchor);
    PIDReset(&anchor->pid);
    anchor->target = position;
    anchor->tick = now;
}

uint8_t AnchorUpdate(Anchor* anchor, float position, uint32_t now)
{
    uint32_t elapsed = now - anchor->tick;

    AnchorSync(anchor);
    if (elapsed < ANCHOR_PERIOD_MS)
        return 1;
    anchor->tick = now;
    return PIDUpdate(&anchor->pid, anchor->target - position, 0.0f, elapsed * 0.001f);
}

uint8_t AnchorGetGains(PIDGains* gains)
{
    if (!gains)
        return 0;

    *gains = (PIDGains){ sharedKp, 0.0f, 0.0f };
    return 1;
}

uint8_t AnchorSetGains(float kp, float ki, float kd)
{
    if (!isfinite(kp) || ki != 0.0f || kd != 0.0f)
        return 0;

    sharedKp = kp;
    return 1;
}

float AnchorGetSpeedLimit()
{
    return sharedSpeedLimit;
}

uint8_t AnchorSetSpeedLimit(float limit)
{
    if (!isfinite(limit) || limit < ANCHOR_MIN_SPEED || limit > ANCHOR_MAX_SPEED)
        return 0;

    sharedSpeedLimit = limit;
    return 1;
}
