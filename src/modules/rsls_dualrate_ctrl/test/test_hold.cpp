// [Chainwing Xin2] 主机测试｜驱动积分门控与飞行逻辑，核对着陆保持和复飞恢复条件。
#include "TakeoffIntegralGate.hpp"
#include "FlightLogic.hpp"
#include <cstdio>
#include <initializer_list>
#include <cstdlib>

#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); std::abort(); } } while (0)
using Gate = rsls::TakeoffIntegralGate;
using Phase = rsls::TakeoffPhase;
using rsls::radians;

namespace {
struct Trial {
    Gate gate;
    Gate::Input in{};
    unsigned dt;

    explicit Trial(unsigned step, float threshold = 10.f, float bank = 15.f) : dt(step)
    {
        Gate::Parameters p{};
        p.enabled = p.staged = true;
        p.landingAirspeed = threshold;
        p.landingRollRad = radians(bank);
        p.rotateAirspeed = 14.f;
        p.takeoffAirspeed = 14.8f;
        p.holdSeconds = .30f;
        p.altitude = 3.f;
        gate.configure(p);
        in.barometerValid = in.pitotValid = in.throttleValid = in.stabilized = true;
        in.altitude = 100.f;
        tick();
        in.armed = true;
        in.throttle = .5f;
        in.airspeed = 13.999f;
        tick();
        // [Chainwing Xin2] 低速滑跑允许软件请求，Active 即使低速也拒绝。
        CHECK(gate.phase() == Phase::GroundRoll && gate.softwareLockAllowed(in));
        in.altitude = 103.f;
        in.airspeed = 14.f;
        tick();
        CHECK(gate.phase() == Phase::RotateClimb);
        in.airspeed = 14.799f;
        stay(330000, Phase::RotateClimb);
        in.airspeed = 14.8f;
        transition(300000, Phase::RotateClimb, Phase::Active);
        in.airspeed = 9.99f;
        CHECK(!gate.softwareLockAllowed(in));
        in.throttle = .05f;
        in.centerRollRad = radians(15.f);
    }

    void tick(unsigned us = 0)
    {
        in.now += us ? us : dt;
        in.barometerSample = in.now;
        gate.update(in);
    }

    void stay(unsigned us, Phase phase)
    {
        for (unsigned t = 0; t < us; t += dt) {
            tick();
            CHECK(gate.phase() == phase);
        }
    }

    void transition(unsigned us, Phase from, Phase to)
    {
        stay(us, from);
        tick();
        CHECK(gate.phase() == to);
    }

    void land()
    {
        transition(450000, Phase::Active, Phase::Hold);
        // [Chainwing Xin2] 关闭积分冻结不改变着陆阶段与复飞首拍。
        CHECK(gate.holdIntegral(true,false) && !gate.holdIntegral(false,false) && gate.phase()==Phase::Hold);
        CHECK(gate.landingReason() == (Gate::LowThrottle | Gate::LowAirspeed));
    }

    void recover()
    {
        const auto start = in.now + dt;
        transition(250000, Phase::Hold, Phase::Active);
        const auto actual = in.now - start;
        CHECK(actual >= 250000 && actual < 250000 + dt);
        CHECK(!gate.landingReason() && gate.lastResumeTimestamp() == in.now);
        CHECK(gate.takeSlowState() == Gate::State::LandingHold);
        CHECK(gate.holdIntegral(true,true) && !gate.holdIntegral(false,true) && gate.phase()==Phase::Active);
        CHECK(!gate.holdIntegral(true,false));
        CHECK(gate.takeSlowState() == Gate::State::AirborneActive);
    }
};

void truthTable(unsigned dt)
{
    for (int mask = 0; mask < 8; ++mask) {
        Trial s(dt);
        s.in.airspeed = mask & 4 ? 9.999f : 10.f;
        s.in.throttle = mask & 2 ? .05f : .05001f;
        s.in.centerRollRad = radians(mask & 1 ? -15.f : -15.001f);
        if (mask == 7) { s.land(); }
        else { s.stay(600000, Phase::Active); }
        std::printf("%u us lowV=%d idle=%d level=%d -> %s\n", dt, mask >> 2, (mask >> 1) & 1,
                    mask & 1, s.gate.phase() == Phase::Hold ? "Hold" : "Active");
    }
    Trial tuned(dt, 8.f, 12.f);
    tuned.in.airspeed = 8.f;
    tuned.in.centerRollRad = radians(12.f);
    tuned.stay(480000, Phase::Active);
    tuned.in.airspeed = 7.9f;
    tuned.in.centerRollRad = radians(12.001f);
    tuned.stay(480000, Phase::Active);
    tuned.in.centerRollRad = radians(12.f);
    tuned.land();
    tuned.in.airspeed = 9.5f;
    tuned.recover();
}

void invalidAndInterrupted(unsigned dt)
{
    Trial s(dt);
    const auto good = s.in;
    // Never lend time to another qualification across a single bad sample.
    for (int i = 0; i < 11; ++i) {
        s.stay(450000, Phase::Active);
        switch (i) {
        case 0: s.in.pitotValid = false; break;
        case 1: s.in.pitotStuck = true; break;
        case 2: s.in.airspeed = NAN; break;
        case 3: s.in.airspeed = 0.f; break;
        case 4: s.in.airspeed = -1.f; break;
        case 5: s.in.throttleValid = false; break;
        case 6: s.in.throttle = NAN; break;
        case 7: s.in.centerRollRad = NAN; break;
        case 8: s.in.centerRollRad = radians(15.01f); break;
        case 9: s.in.throttle = .0501f; break;
        case 10: s.in.airspeed = 10.f; break;
        }
        s.tick();
        CHECK(s.gate.phase() == Phase::Active && s.gate.debounceSeconds() == 0.f);
        const auto stamp = s.in.now;
        s.in = good;
        s.in.now = stamp;
    }
    s.stay(450000, Phase::Active);
    s.tick(50001);
    CHECK(s.gate.phase() == Phase::Active && s.gate.debounceSeconds() == 0.f);
    s.stay(420000, Phase::Active);
    s.in.now -= 2 * dt;
    s.land();
}

void exitAndLock(unsigned dt)
{
    Trial s(dt);
    s.land();
    s.in.centerRollRad = radians(-58.f);
    s.in.airspeed = 11.499f;
    s.in.throttle = .1499f;
    s.stay(600000, Phase::Hold);
    s.in.airspeed = 11.5f;
    s.in.pitotStuck = true;
    s.stay(300000, Phase::Hold);
    s.in.pitotStuck = false;
    s.stay(250000, Phase::Hold);
    s.in.pitotValid = false;
    s.tick();
    s.in.pitotValid = true;
    s.in.throttleValid = false;
    s.recover();
    CHECK(s.gate.resumeCount() == 1);
    s.in.throttleValid = true;
    s.in.centerRollRad = 0.f;
    s.in.airspeed = 8.f;
    s.in.throttle = 0.f;
    s.land();
    s.in.airspeed = NAN;
    s.in.pitotValid = s.in.barometerValid = false;
    s.in.throttle = .15f;
    s.in.centerRollRad = radians(52.f);
    s.stay(250000, Phase::Hold);
    s.in.groundLock = true;
    CHECK(s.gate.groundOutput(s.in, true));
    s.stay(600000, Phase::Hold);
    s.in.groundLock = false;
    s.recover();
    CHECK(s.gate.resumeCount() == 2);
    CHECK(!s.gate.groundOutput(s.in, true));
    s.in.groundLock = true;
    CHECK(s.gate.groundOutput(s.in, true));
    s.tick();
    CHECK(s.gate.phase() == Phase::Active && s.gate.groundOutput(s.in, true));
    s.in.groundLock = false;
    CHECK(!s.gate.groundOutput(s.in, true));
    CHECK(s.gate.groundOutput(s.in, false));
    std::printf("%u us exit at %u us via speed and go-around, lock has priority\n",
                dt, (250000 + dt - 1) / dt * dt);
}

void microseconds()
{
    Trial s(6000);
    s.stay(450000, Phase::Active);
    s.tick(5999);
    CHECK(s.gate.phase() == Phase::Active);
    s.tick(1);
    CHECK(s.gate.phase() == Phase::Hold);
    s.in.throttle = .15f;
    s.stay(250000, Phase::Hold);
    s.tick(3999);
    CHECK(s.gate.phase() == Phase::Hold);
    s.tick(1);
    CHECK(s.gate.phase() == Phase::Active);
    std::puts("449999/450000 and 249999/250000 us edges passed");
}

void pitotMonitor()
{
    rsls::FlightTuning cfg{};
    cfg.nominal = 15.f;
    for (const float value : {0.f, 8.5f, 35.f}) {
        Trial s(3000);
        rsls::AirDataFilter filter;
        filter.reset(15.f);
        for (int i = 0; i < 550; ++i) {
            const auto &air = filter.update(value, true, true, 0.f, cfg);
            s.in.pitotValid = !air.fallback;
            s.in.pitotStuck = filter.holdPitotStuck();
            s.in.airspeed = value;
            s.tick();
            CHECK(s.gate.phase() == Phase::Active);
            if (i == 100) { CHECK(!air.fallback && s.in.pitotStuck); }
        }
        CHECK(filter.data().fallback);
        for (int i = 0; i <= 150; ++i) {
            s.in.airspeed = 9.7f - .003f * i;
            s.in.pitotValid = !filter.update(s.in.airspeed, true, true, 0.f, cfg).fallback;
            s.in.pitotStuck = filter.holdPitotStuck();
            s.tick();
            CHECK((s.gate.phase() == Phase::Hold) == (i == 150));
        }
    }
    std::puts("raw 3 ms frozen 0/8.5/35 m/s and recovered moving pitot passed");
}
} // namespace

int main()
{
    for (const unsigned us : {6000u, 15000u}) {
        truthTable(us);
        invalidAndInterrupted(us);
        exitAndLock(us);
    }
    microseconds();
    pitotMonitor();
    return 0;
}
