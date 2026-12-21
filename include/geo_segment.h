#pragma once

#include <drive_control.h>

namespace drive {

struct Segment {
    float linear, rot;
    uint32_t ns;
    int32_t id, after;
    float fraction;
};

struct Progress {
    int32_t id;
    float fraction;
    uint32_t remainingNs;
};

struct Steps { int64_t left, right; };

constexpr float wheelDiameter = .10715f;
constexpr float gearRatio = 59.f / 13.f;
constexpr unsigned stepsPerRevolution = 3200;
constexpr float stepMetres = wheelDiameter * 3.14159265f / (gearRatio * stepsPerRevolution);

// All distances in metres, rates in m/s except at the integer motor interface.
// Access from the foreground with the control timer masked.
class Trajectory {
    static constexpr unsigned capacity = 50;
    static constexpr float junctionDelta = 0.010f;
    static constexpr float acceleration = 2.f;
    static constexpr float dt = .001f;

    struct Arc {
        Segment cmd;
        float l, r;             // signed wheel speeds per unit peak wheel speed
        float speed, length;    // full, uncut distance of the faster wheel
        float end, exitSpeed;
        bool stop;
    };
    Arc buffer[capacity];
    unsigned first = 0;
    Arc &arc(unsigned i) { return buffer[(first+i)%capacity]; }
    const Arc &arc(unsigned i) const { return buffer[(first+i)%capacity]; }
    unsigned count = 0;
    bool braking = false, started = false;
    Steps origin = {};
    float carryL = 0, carryR = 0;
    uint32_t elapsed = 0;

    static float peak(float l, float r) { return fmaxf(fabsf(l), fabsf(r)); }
    static float velocity(Wheels w) { return peak(w.left, w.right) * 1e-6f; }

    static float junction(const Arc &a, const Arc &b, float entry)
    {
        if (!a.speed || !b.speed || a.stop || a.l*b.l < 0 || a.r*b.r < 0) return 0;
        // Preserve both cruise rates if the complete wheel change fits.
        if (entry >= b.speed && peak(a.l*a.speed-b.l*b.speed,
                                    a.r*a.speed-b.r*b.speed) <= junctionDelta + .5e-6f)
            return a.speed;
        float limit = fminf(entry, fminf(a.speed, b.speed));
        const float diff = peak(a.l-b.l, a.r-b.r);
        // Reserve one normal control increment for acceleration on entry.
        if (diff > 0) limit = fminf(limit, (junctionDelta - acceleration*dt)/diff);
        return limit;
    }

    float position(Steps s, float &left, float &right) const
    {
        const Arc &a = arc(0);
        left = (s.left-origin.left)*stepMetres + carryL;
        right = (s.right-origin.right)*stepMetres + carryR;
        return (a.l*left + a.r*right)/(a.l*a.l + a.r*a.r);
    }

    float fraction(Steps s) const
    {
        if (!started) return 0;
        const Arc &a = arc(0);
        float l, r;
        float f = a.length ? position(s,l,r)/a.length : float(elapsed)/a.cmd.ns;
        return fmaxf(0, fminf(1, f));
    }

    void replan(Steps s, Wheels speed)
    {
        // Backward pass propagates braking through short arcs. The forward
        // acceleration bound is applied every tick from the actual motor speed.
        float entry = 0;
        for (unsigned i = count; i-- > 0;) {
            Arc &a = arc(i);
            a.exitSpeed = i+1 == count ? 0 : junction(a, arc(i+1), entry);
            float distance = a.end*a.length;
            if (!i && started) {
                const float f = fraction(s);
                if (f > a.end) { cancel(); return; }
                distance -= f*a.length;
            }
            entry = sqrtf(a.exitSpeed*a.exitSpeed + 2*acceleration*distance);
        }
        if (started && velocity(speed) > entry + acceleration*dt) cancel();
    }

    void advance(Steps s)
    {
        const Arc &a = arc(0);
        // Carry sub-step and tick rounding across joins, without altering odometry.
        carryL += (s.left-origin.left)*stepMetres - a.l*a.length*a.end;
        carryR += (s.right-origin.right)*stepMetres - a.r*a.length*a.end;
        origin = s;
        elapsed = 0;
        --count;
        first = (first+1)%capacity;
        if (!count) clear();
    }

public:
    void clear()
    {
        count = elapsed = 0;
        started = braking = false;
        carryL = carryR = 0;
    }

    void cancel() { clear(); braking = true; }

    Progress progress(Steps s) const
    {
        if (!started) return {-1, 1, 0};
        const Arc &a = arc(0);
        const float f = fraction(s);
        return {a.cmd.id < 0 ? -1 : a.cmd.id, f,
                uint32_t(fmaxf(0, a.end-f)*a.cmd.ns)};
    }

    void submit(Segment cmd, Steps s, Wheels speed)
    {
        if (cmd.ns > 1000000000u || !isfinite(cmd.linear) || !isfinite(cmd.rot)) return;
        if (cmd.after >= 0 && !(cmd.fraction >= 0 && cmd.fraction <= 1)) return;
        if (!cmd.ns && cmd.after < 0) { cancel(); return; }
        unsigned replace = count, parent = count;
        for (unsigned i = 0; i < count; ++i) {
            if (cmd.id >= 0 && arc(i).cmd.id == cmd.id) replace = i;
            if (cmd.after >= 0 && arc(i).cmd.id == cmd.after) parent = i;
        }
        if (replace == 0 && count && started) { cancel(); return; }
        if (cmd.after >= 0 && (parent == count || parent >= replace)) {
            cancel();
            return;
        }
        float l = cmd.linear - wheelSpacing*.5f*cmd.rot;
        float r = cmd.linear + wheelSpacing*.5f*cmd.rot;
        float v = peak(l,r);
        if (!isfinite(v) || (v && v < 1e-6f)) return;
        if (cmd.after < 0 && replace == capacity) return;
        // A scheduled stop has no queue slot of its own. Preserve it when
        // appending later work, so the next segment starts from rest.
        if (cmd.after >= 0) {
            count = parent+1;
            arc(parent).end = cmd.fraction;
            arc(parent).stop = !cmd.ns;
        } else {
            count = replace;
        }
        if (cmd.ns && count < capacity) {
            arc(count++) = {cmd, v ? l/v : 0, v ? r/v : 0, fminf(v,maxSpeed),
                              v*(cmd.ns*1e-9f), 1, 0, false};
        }
        if (!started && velocity(speed)) braking = true;
        replan(s,speed);
    }

    // Run before Controller::tick. Refresh only while owning the motors.
    void tick(Controller &control, Steps s)
    {
        if (braking) {
            control.command(Wheels{});
            if (velocity(control.speed)) return;
            braking = false;
        }
        if (!count) return;
        if (!started) { origin = s; started = true; }
        bool joining = false;
        while (count) {
            Arc &a = arc(0);
            float l, r;
            const float x = a.length ? position(s,l,r) : 0;
            const float remaining = a.end*a.length - x;
            const float speed = velocity(control.speed);
            if (!a.length) {
                if (elapsed < a.cmd.ns*a.end) {
                    elapsed += 1000000;
                    control.command(Wheels{});
                    return;
                }
            } else if (remaining > fmaxf(stepMetres*.5f, speed*dt*.5f) ||
                       (!a.exitSpeed && speed)) {
                // Solve v*dt + (v² - exit²)/(2*a) <= remaining for
                // the next tick, accounting for discrete braking increments.
                const float dv = acceleration*dt;
                const float bound = sqrtf(a.exitSpeed*a.exitSpeed + dv*dv +
                                          2*acceleration*fmaxf(0,remaining)) - dv;
                const float desired = fmaxf(a.exitSpeed, bound);
                float v = fminf(a.speed, fminf(speed+dv, fmaxf(speed-dv,desired)));
                if (remaining <= stepMetres*.5f) v = 0;
                // Correct differential pulse rounding perpendicular to the arc.
                const float correctionL = fabsf(a.l) == 1 ? 0 : (a.l*x-l)*50;
                const float correctionR = fabsf(a.r) == 1 ? 0 : (a.r*x-r)*50;
                Wheels target;
                target.left = wheel(a.l,v,correctionL);
                target.right = wheel(a.r,v,correctionR);
                if (joining) {
                    // Try the next cruise rate first. For slower joins use
                    // the planned entry speed, keeping DIR changes at zero.
                    const float entry = fminf(a.speed, bound);
                    Wheels cruise;
                    cruise.left = wheel(a.l,entry,0);
                    cruise.right = wheel(a.r,entry,0);
                    if (canJump(control.speed, cruise)) target = cruise;
                    if (canJump(control.speed, target)) control.speed = target;
                }
                control.command(target);
                return;
            }
            joining = a.exitSpeed > 0 && speed > 0;
            advance(s);
        }
        control.command(Wheels{});
    }

private:
    static bool canJump(Wheels from, Wheels to)
    {
        return abs(to.left-from.left) <= junctionDelta*1e6f &&
               abs(to.right-from.right) <= junctionDelta*1e6f &&
               int64_t(from.left)*to.left >= 0 && int64_t(from.right)*to.right >= 0;
    }

    static int32_t wheel(float ratio, float v, float correction)
    {
        if (!ratio || !v) return 0;
        const float value = ratio*v + fmaxf(-.001f,fminf(.001f,correction));
        if (value*ratio <= 0) return 0;
        return lroundf(fmaxf(-maxSpeed,fminf(maxSpeed,value))*1e6f);
    }
};
} // namespace drive
