#pragma once

#include <math.h>
#include <stdint.h>

namespace drive {
constexpr float wheelSpacing = 0.324f;
constexpr float maxSpeed = 1.5f;
constexpr uint32_t commandTimeoutMs = 500;
constexpr uint32_t holdMs = 1000;

// Integer micrometres/s keep the 1 kHz ramp deterministic through zero.
struct Wheels {
    int32_t left = 0;
    int32_t right = 0;
};

inline bool wheelTargets(float linear, float angular, Wheels &out)
{
    const float turn = angular * (wheelSpacing * 0.5f);
    const float left = linear - turn;
    const float right = linear + turn;
    if (!isfinite(left) || !isfinite(right))
        return false;
    const float peak = fmaxf(fabsf(left), fabsf(right));
    const float scale = peak > maxSpeed ? maxSpeed / peak : 1.0f;
    out.left = lroundf(left * scale * 1e6f);
    out.right = lroundf(right * scale * 1e6f);
    return true;
}

inline int32_t ramp(int32_t speed, int32_t target)
{
    constexpr int32_t delta = 2000; // 2 m/s² over 1 ms
    if ((speed > 0 && target < 0) || (speed < 0 && target > 0))
        target = 0; // Always allow a stopped tick before changing DIR.
    if (target > speed + delta) return speed + delta;
    if (target < speed - delta) return speed - delta;
    return target;
}

struct Controller {
    Wheels speed, target;
    uint32_t powerMs = 0;
    uint32_t commandMs = 0;
    uint32_t holdRemaining = 0;

    void stop()
    {
        speed = target = Wheels{};
        commandMs = holdRemaining = 0;
    }

    void power(uint32_t ms)
    {
        if (!ms || !powerMs) stop();
        powerMs = ms;
    }

    void command(Wheels request)
    {
        if (!powerMs) return;
        target = request;
        commandMs = commandTimeoutMs;
    }

    void tick()
    {
        if (!powerMs) return;
        if (--powerMs == 0) {
            stop();
            return;
        }
        if (commandMs) --commandMs;
        if (!commandMs && (target.left || target.right || speed.left || speed.right)) {
            stop();
            return;
        }
        speed.left = ramp(speed.left, target.left);
        speed.right = ramp(speed.right, target.right);
        if (speed.left || speed.right)
            holdRemaining = holdMs;
        else if (holdRemaining)
            --holdRemaining;
    }
};
} // namespace drive
