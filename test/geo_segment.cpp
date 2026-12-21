#include <initializer_list>
#include <geo_segment.h>
#include <cassert>
#include <cstdio>

using namespace drive;

struct Sim {
    Controller c;
    Trajectory plan;
    Steps s = {};
    double l = 0, r = 0, x = 0, y = 0, yaw = 0;
    Sim() { c.power(120000); }

    void send(Segment a) { plan.submit(a,s,c.speed); }
    Progress progress() { return plan.progress(s); }
    void run(int ms) {
        while (ms--) {
            auto prev = c.speed;
            int id = progress().id;
            plan.tick(c,s);
            c.tick();
            int limit = progress().id == id ? 2000 : 10000;
            assert(abs(c.speed.left-prev.left) <= limit);
            assert(abs(c.speed.right-prev.right) <= limit);
            l += c.speed.left*1e-9;
            r += c.speed.right*1e-9;
            Steps next = {llround(l/stepMetres),llround(r/stepMetres)};
            double dl = (next.left-s.left)*stepMetres, dr = (next.right-s.right)*stepMetres;
            double da = (dr-dl)/wheelSpacing;
            x += (dl+dr)*.5*cos(yaw+da*.5);
            y += (dl+dr)*.5*sin(yaw+da*.5);
            yaw += da;
            s = next;
        }
    }
    void idle() {
        assert(progress().id == -1 && progress().fraction == 1 && !progress().remainingNs);
        assert(!c.speed.left && !c.speed.right);
    }
};

int main() {
    Segment a = {.3f, .4f, 1000000000, 1, -1, 1};
    Segment b = {.3f, .45f, 1000000000, 2, 1, 1};
    Sim arcs;
    arcs.send(a);
    arcs.send(b);
    arcs.run(3000);
    arcs.idle();
    assert(fabs(arcs.yaw-.85) < .001745);
    assert(hypot(arcs.x-.75*sin(.4)-(.3/.45)*(sin(.85)-sin(.4)),
                 arcs.y-.75*(1-cos(.4))-(.3/.45)*(cos(.4)-cos(.85))) < .001);

    Sim cut;
    cut.send(a);
    cut.send(b);
    cut.run(300);
    cut.send({0,0,0,-1,1,.75f});
    cut.run(2000);
    cut.idle();
    assert(fabs(cut.yaw-.3) < .001745);
    assert(fabs(cut.l-.75*(.3-.162*.4)) < .0002);

    Sim queue;
    for (int i=0;i<51;++i) queue.send({0,0,10000000,i,-1,1});
    queue.run(495);
    assert(queue.progress().id == 49);
    queue.run(10);
    queue.idle();

    Sim replace;
    replace.send(a);
    replace.send(b);
    replace.send({0,0,500000000,3,-1,1});
    replace.send({0,-1,500000000,2,1,.5f});
    replace.run(1800);
    replace.idle();
    assert(fabs(replace.yaw+.3)<.001745);

    for (auto cmd : {Segment{0,0,0,-1,-1,1},Segment{0,0,0,-1,99,1},
                     Segment{0,0,0,-1,1,.1f},Segment{0,0,0,-1,1,.43f},a}) {
        Sim stop;
        stop.send(a);
        stop.send(b);
        stop.run(500);
        stop.send(cmd);
        assert(stop.progress().id == -1);
        stop.run(1000);
        stop.idle();
    }
    Sim pause;
    pause.send({1,1,1000000001,6,-1,1});
    pause.send({0,0,1000000000,7,-1,1});
    pause.send({-.2f,0,500000000,8,7,.25f});
    pause.run(300);
    assert(pause.progress().id == 8);
    pause.run(1000);
    pause.idle();
    assert(fabs(pause.x+.1)<.001);
    // Exercise below, exactly at, and above the 10 mm/s junction limit.
    for (float delta : {.009f, .010f, .011f}) {
        Sim join;
        join.send({.2f,0,500000000,1,-1,1});
        join.send({.2f+delta,0,500000000,2,1,1});
        join.run(1);
        for (int i=0; i<800 && join.progress().id==1; ++i) join.run(1);
        assert(join.progress().id==2);
        assert(join.c.speed.left == (delta <= .010f ? lroundf((.2f+delta)*1e6f) : 202000));
    }

    Sim burst;
    double x=0, y=0, angle=0;
    for (int i=0; i<50; ++i) {
        const float w = (i%7-3)*.04f;
        burst.send({.25f,w,150000000,i,i-1,1});
        double half = .075*w;
        double chord = half ? .0375*sin(half)/half : .0375;
        x += chord*cos(angle+half);
        y += chord*sin(angle+half);
        angle += 2*half;
    }
    burst.run(20000);
    burst.idle();
    assert(hypot(burst.x-x,burst.y-y) < .001);
    assert(fabs(burst.yaw-angle)<.001745);
    puts("GeoSegment tests passed");
}
