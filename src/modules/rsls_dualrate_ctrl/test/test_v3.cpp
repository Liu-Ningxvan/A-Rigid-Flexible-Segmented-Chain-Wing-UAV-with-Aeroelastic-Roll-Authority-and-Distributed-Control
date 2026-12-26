// [Chainwing Xin2] 主机直接调用生产预检、参考整形与分配器；不伪造 Commander 成功。
#include "core/FollowerGuard.hpp"
#include "core/rsls_core.hpp"
#include <cmath>
#include <cstring>
#include <stdexcept>

using namespace rsls;
static void check(bool ok, const char *why)
{
    if (!ok) { throw std::runtime_error(why); }
}

static void follower()
{
    using G = FollowerGuard;
    for (int i = -1; i <= 5; ++i) {
        check(G::applies(40099,i) == (i >= 1 && i <= 4) && !G::applies(40098,i), "airframe and role");
    }
    G::Input ok{true,true,false,true,true,true,true,true,false,true,false,false,false};
    for (unsigned reason = 1; reason <= G::MasterVeto; reason <<= 1) {
        if (reason == G::Inhibit || reason == G::DisarmEdge) { continue; }
        auto bad = ok;
        G g{};
        check(!g.check(ok), "fresh disarm");
        if (reason == G::Scope) { bad.enabled = false; }
        if (reason == G::Locked) { bad.locked = true; }
        if (reason == G::Sensors) { bad.sensors = false; }
        if (reason == G::Master) { bad.master = false; }
        if (reason == G::Reference) { bad.reference = false; }
        if (reason == G::Architecture) { bad.architecture = false; }
        if (reason == G::Watchdog) { bad.normal = false; }
        if (reason == G::Local) { bad.local = false; }
        if (reason == G::MasterVeto) { bad.masterVeto = true; }
        check(g.check(bad) & reason, "veto reason missing");
        auto high = ok;
        high.masterArmed = high.referenceArmed = true;
        check(g.check(high) & G::DisarmEdge, "hot join after veto");
        check(!g.check(ok) && !g.check(high), "deliberate rearm");
        high.armed = true;
        check(!g.check(high), "steady armed");
        high.armed = false;
        check(g.check(high) & G::Inhibit, "local disarm must latch");
    }
}

static void taxi()
{
    FlightTuning t{};
    MotorDemand m{};
    m.armed = m.ground = m.taxiAllowed = true;
    m.yaw = 1.f;
    MotorMixer mixer;
    const auto zero = Array<float,6>{};
    check(mixer.step(m,t).output == zero, "no high channel");
    m.collective = .00001f;
    for (int i=0; i<180; ++i) { mixer.step(m,t); }
    check(mixer.step(m,t).output[2] < .000011f, "zero continuity");
    mixer.reset();
    m.collective = .046f;
    auto first = mixer.step(m,t).output;
    for (int i=0; i<160; ++i) { mixer.step(m,t); }
    auto out = mixer.step(m,t).output;
    check(first[2] < .003f && out[2] > m.collective && out[5] < m.collective, "boost and cut");
    m.yawRate = .5f;
    for (int i=0; i<180; ++i) { mixer.step(m,t); }
    check(mixer.step(m,t).output[5] > m.collective, "overspeed damping");
    m.yaw = m.collective = 0.f;
    check(mixer.step(m,t).output == zero, "throttle cut");
    m.pivotAllowed = true;
    check(mixer.step(m,t).output == zero, "no unsolicited braking");
    m.yaw = 1.f;
    m.yawRate = 0.f;
    for (int i=0; i<160; ++i) { mixer.step(m,t); }
    m.yaw = 0.f;
    m.yawRate = .2f;
    for (int i=0; i<170; ++i) { mixer.step(m,t); }
    out = mixer.step(m,t).output;
    check(out[5] > 0 && out[5] <= t.groundMax && out[2] == 0.f, "release counter-moment");
    m.pivotAllowed = false;
    check(mixer.step(m,t).output == zero, "CH7 revoked while braking");
    m.pivotAllowed = true;
    m.yaw = -1.f;
    m.wingRateMask = 7;
    for (int i=0; i<160; ++i) { mixer.step(m,t); }
    check(mixer.step(m,t).output == zero, "missing flex signal");
    m.armed = false;
    check(mixer.step(m,t).output == zero, "lockdown");
}

static void envelope()
{
    check(bankCeiling(40,60)==40 && bankCeiling(40,45)==30 && bankCeiling(40,0)==40 &&
          bankCeiling(40,12)==0, "failure margin");
    FlightTuning t{};
    // [Chainwing Xin2] 上一拍已有积分、当前拍继续向外积分都必须留在上界内。
    OuterPI pi{};
    pi.eta[0] = .08f;
    pi.reserveBank(.7f,.7f);
    check(pi.eta[0] == 0.f, "old integral outside limit");
    pi.update(profiles::RearWing,{1.f,0.f},{},false);
    check(pi.eta[0] <= 0.f, "new integral outside limit");
    Sensor sensor{};
    Pilot pilot{};
    pilot.mode = Mode::Stabilized;
    pilot.armed = true;
    pilot.ground = false;
    pilot.takeoffPhase = TakeoffPhase::Active;
    pilot.speed = 15.f;
    for (auto mode : {profiles::Architecture::Central, profiles::Architecture::Distributed}) {
        t.mode = mode;
        RefGenerator g;
        for (float sign : {-1.f,1.f}) {
            sensor.attitude = rotation(sign*radians(57.f),0,0);
            pilot.roll = sign;
            float bank{};
            for (int i=0; i<1000; ++i) {
                const auto r = g.update(pilot,sensor,t);
                bank = euler(r.attitude)[0];
                check(std::fabs(bank) <= radians(40.f)+1.e-6f, "shaped angle");
            }
            check(std::fabs(bank-sign*radians(40.f)) < 1.e-5f, "attainable bank");
        }
    }
}

static void thrust()
{
    FlightTuning t{};
    MotorMixer mix;
    MotorDemand m{};
    m.armed = m.coordinated = true;
    m.collective = .09f;
    m.slowSpeed = 15.f;
    m.difference[0] = -.20f;
    m.difference[3] = .20f;
    const auto a = mix.step(m,t);
    check(a.lift <= t.lift && a.differentialScale > 0 && a.differentialScale < 1, "limited headroom");
    check(a.output[0] >= t.dutyPerSpeed*m.slowSpeed-1.e-6f && a.output[0] < a.output[3], "positive slope");
    t.lift = 0.f;
    auto b = mix.step(m,t);
    check(b.differentialScale==0.f && b.output[0]==b.output[3], "no inverted gain");
    m.collective = .36f;
    m.difference[0] = -.01f;
    m.difference[3] = .01f;
    const auto nominal = mix.step(m,t);
    t.dutyPerSpeed = 0.f;
    check(nominal.output == mix.step(m,t).output, "cruise unchanged");
    // [Chainwing Xin2] 高速退抬升、解锁否决与旧分配器开关互不覆盖。
    t.dutyPerSpeed = .015f;
    t.lift = .22f;
    m.slowSpeed = t.liftHighSpeed;
    m.collective = .12f;
    check(mix.step(m,t).lift == 0.f, "high speed fade-out");
    m.armed = false;
    check(mix.step(m,t).output == Array<float,6>{}, "inhibited");
}

int main(int argc, char **argv)
{
    if (argc != 2) { return 1; }
    if (!std::strcmp(argv[1],"follower")) { follower(); }
    else if (!std::strcmp(argv[1],"taxi")) { taxi(); }
    else if (!std::strcmp(argv[1],"envelope")) { envelope(); }
    else if (!std::strcmp(argv[1],"thrust")) { thrust(); }
    else { return 1; }
    return 0;
}
