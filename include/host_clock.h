#pragma once

#include <stdint.h>

class HostClock {
    uint32_t lastTick = 0;
    uint64_t timeMs = 0;
    bool synchronized = false;

public:
    // Unsigned deltas extend millis() through rollover. Called every odom sample.
    uint64_t now(uint32_t tick)
    {
        timeMs += tick - lastTick;
        lastTick = tick;
        return timeMs;
    }

    bool sync(uint32_t tick, uint32_t sec, uint32_t ns)
    {
        synchronized = sec <= INT32_MAX && ns < 1000000000u;
        if (synchronized) {
            lastTick = tick;
            timeMs = uint64_t(sec) * 1000 + ns / 1000000;
        }
        return synchronized;
    }

    bool fresh(uint32_t tick, int32_t sec, uint32_t ns)
    {
        if (!synchronized || sec < 0 || ns >= 1000000000u) return false;
        const uint64_t current = now(tick);
        const uint64_t stamp = uint64_t(sec) * 1000 + ns / 1000000;
        return stamp <= current + 100 && current <= stamp + 500;
    }
};
