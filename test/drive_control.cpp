// Run on the host: g++ -std=c++11 -Iinclude test/drive_control.cpp -o /tmp/drive-test && /tmp/drive-test
#include <cassert>
#include <drive_control.h>
#include <host_clock.h>

int main()
{
    using namespace drive;
    Wheels request;
    assert(!wheelTargets(NAN, 0, request));
    assert(!wheelTargets(0, INFINITY, request));
    assert(wheelTargets(-1.25f, 1.5f / wheelSpacing, request));
    assert(request.left == -1500000 && request.right == -375000);
    assert(wheelTargets(0, -4.0f / wheelSpacing, request));
    assert(request.left == 1500000 && request.right == -1500000);

    Controller c;
    assert(wheelTargets(0.2f, 0, request));
    c.command(request);
    c.power(3000);
    c.tick();
    assert(!c.speed.left && !c.speed.right && !c.commandMs);
    c.command(request);
    for (int i = 1; i <= 100; ++i) {
        c.tick();
        assert(c.speed.left == i * 2000 && c.speed.right == i * 2000);
    }
    c.power(3000); // Renewing power does not restart the ramp.
    assert(c.speed.left == 200000);
    assert(wheelTargets(-0.2f, 0, request));
    c.command(request);
    for (int i = 1; i <= 200; ++i) {
        c.tick();
        assert(c.speed.left == 200000 - i * 2000);
    }
    c.command(Wheels{});
    for (int i = 0; i < 100; ++i) c.tick();
    assert(!c.speed.left && c.holdRemaining);
    for (unsigned i = 0; i < holdMs; ++i) {
        c.command(Wheels{});
        c.tick();
    }
    assert(!c.holdRemaining);
    c.command(request);
    for (unsigned i = 1; i < commandTimeoutMs; ++i) c.tick();
    assert(c.speed.left == -200000);
    c.tick();
    assert(!c.speed.left && !c.target.left && !c.holdRemaining && c.powerMs);
    c.power(2);
    c.command(request);
    c.tick();
    assert(c.speed.left == -2000);
    c.tick();
    assert(!c.speed.left && !c.target.left && !c.powerMs);
    c.power(1000);
    c.tick();
    assert(!c.speed.left);
    c.command(request);
    c.tick();
    c.power(0);
    assert(!c.speed.left && !c.commandMs && !c.holdRemaining);

    HostClock clock;
    assert(!clock.fresh(0, 0, 0));
    assert(clock.sync(UINT32_MAX - 9, 10, 990000000));
    assert(clock.now(0) == 11000);
    assert(clock.fresh(0, 10, 500000000));
    assert(!clock.fresh(1, 10, 500000000));
    assert(clock.fresh(1, 11, 101000000));
    assert(!clock.fresh(1, 11, 102000000));
    assert(!clock.fresh(1, 11, 1000000000));
    assert(!clock.sync(1, 11, 1000000000));
    assert(!clock.fresh(1, 11, 0));
}
