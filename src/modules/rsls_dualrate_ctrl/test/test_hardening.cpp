// [Chainwing Xin2] 用投产策略驱动失联、错误输入、跨拍恢复与互相否决的边界。
#include "core/ControlGuard.hpp"
#include "can/DualCanTransport.hpp"
#include "../../airspeed_selector/AirspeedIndex.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>

#define CHECK(test) do { if (!(test)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #test); std::abort(); } } while (0)

using namespace rsls;
namespace {

void age()
{
    for (unsigned period : {6000u,15000u}) {
        CommandAge a{};
        CHECK(!a.servoFresh(0,period));
        const float slowServo = 9.f;
        a.acceptSlow(65535,1000);
        for (unsigned t=1000; t<=61000; t+=3000) {
            a.motor(t,true);
            CHECK(a.motorFresh(t,30000));
            a.acceptSlow(65535,t); // [Chainwing Xin2] 重放不续期。
            const float output = a.usable(true,t,period) ? slowServo : 0.f;
            CHECK(output == (t < 1000+period ? slowServo : 0.f));
            CHECK(a.servoTime == 1000);
            CHECK(!a.usable(false,t,period));
        }
        CHECK(!a.servoFresh(999,period));
        a.acceptSlow(0,64000);
        CHECK(a.servoFresh(64000,period));
        a.servoValid = false;
        a.motor(65000,true);
        CHECK(!a.servoFresh(65000,period));
        CHECK(!a.motorFresh(96000,30000));
    }
}

void recovery()
{
    CHECK(glideTarget(-1.f)==.045f && glideTarget(-.01f)==.045f && glideTarget(0.f)==0.f);
    CHECK(glideTarget(NAN)==.045f && glideTarget(2.f)==1.f);
    GlideBlend glide{};
    const float compensated = .4f * voltageScale(19.5f,true);
    const float halfway = glide.step(.8f,compensated,.045f,.5f,false,0.f);
    CHECK(std::fabs(halfway-(compensated+.045f)*.5f) < 1.e-6f);
    CHECK(std::fabs(glide.step(.8f,halfway,.045f,1.f,false,0.f)-.045f) < 1.e-6f);
    CHECK(glide.step(.8f,.045f,.045f,0.f,true,0.f)==.045f);
    CHECK(std::fabs(glide.step(.8f,.3f,.045f,0.f,true,.5f)-.4225f)<1.e-6f);
    for (unsigned dt : {6000u,15000u}) {
        WatchdogParams w{};
        w.periodUs=dt;
        WatchdogV3b wd(w);
        uint64_t now = 1;
        while (now < 200000) { wd.update(false,false,false,now); now += dt; }
        CHECK(wd.state()==WatchdogState::Failsafe && wd.alpha()==0.f);
        while (wd.state()==WatchdogState::Failsafe && now < 4000000) {
            wd.update(true,false,false,now); now += dt;
        }
        CHECK(wd.state()==WatchdogState::Recovery && wd.alpha()==0.f);
        const uint64_t start=now-dt;
        float prior=restoreServo(-3.f,7.f,wd.alpha());
        CHECK(prior==-3.f);
        bool middle=false;
        while (wd.state()==WatchdogState::Recovery && now-start < 300000) {
            wd.update(true,false,false,now);
            const float actual=restoreServo(-3.f,7.f,wd.alpha());
            CHECK(actual>prior && actual-prior < .68f);
            if (now-start >= 105000 && now-start <= 120000) {
                CHECK(actual > 1.5f && actual < 2.5f);
                middle=true;
            }
            prior=actual;
            now+=dt;
        }
        CHECK(prior==7.f && middle && wd.state()==WatchdogState::Normal);
    }
}

void bounds()
{
    int warnings=0;
    const auto warn=[&](const char *key,float raw,float effective) {
        CHECK(*key && std::isfinite(effective));
        ++warnings;
        std::printf("%s requested=%g effective=%g\n",key,double(raw),double(effective));
    };
    CHECK(bounded("RSLS_TO_ACT_MS",40,14.8f,14,35,warn)==35);
    CHECK(bounded("RSLS_LIFT_V_HI",12,24.5f,35,35,warn)==35);
    CHECK(bounded("RSLS_WD_REC_S",0,3,.1f,20,warn)==.1f);
    CHECK(bounded("RSLS_WD_W_ROLL",30,0,0,20,warn)==20);
    CHECK(bounded("RSLS_WD_HOLD_S",NAN,4,0,20,warn)==4);
    CHECK(bounded("RSLS_TO_ACT_MS",10,14.8f,19,35,warn)==19);
    CHECK(bounded("RSLS_WD_REC_S",20,3,.1f,20,warn)==20 && warnings==6);
}

void failover()
{
    can::LaneSelector cold{}, silent{}, warm{};
    CHECK(!cold.backup(0,0,0));
    for (unsigned t=10000;t<100000;t+=10000) { CHECK(!cold.backup(t,0,t)); }
    CHECK(cold.backup(100000,0,100000));
    CHECK(!silent.backup(1,0,0) && !silent.backup(110000,0,110000));
    CHECK(!silent.backup(120000,0,110000) && !silent.backup(150000,0,110000));
    CHECK(!silent.backup(160000,0,170000));
    CHECK(!warm.backup(1000,1000,0) && !warm.backup(30999,1000,0));
    CHECK(warm.backup(31000,1000,0));
}

void airspeed()
{
    using airspeed_selection::physical;
    for (int n : {0,1,2,3}) {
        for (int i : {-2,-1,0,1,2,3,4}) { CHECK(physical(i,n,3)==(i>=1 && i<=n)); }
    }
    CHECK(!physical(4,5,3));
}

void power()
{
    for (auto t : {0u,499999u,1000001u}) { CHECK(!usableBattery(1000000,t,true,19.3f)); }
    CHECK(usableBattery(1000000,500000,true,19.3f));
    CHECK(!usableBattery(1000000,500001,false,19.3f));
    for (float v : {0.f,-1.f,NAN,INFINITY}) { CHECK(!usableBattery(1000000,500001,true,v)); }
    CHECK(voltageScale(19.3f,true)>1.f);
    CHECK(voltageScale(usableBattery(1000001,500000,true,19.3f) ? 19.3f : NAN,true)==1.f);
}

void authority()
{
    // [Chainwing Xin2] 超时、未来时间、单板硬否决和对端报警均阻断地面动力。
    CHECK(ControlAuthority::groundPeerReady(30000,6000,6000,24000,true,true,true,false));
    CHECK(!ControlAuthority::groundPeerReady(30001,6000,6000,24000,true,true,true,false));
    CHECK(!ControlAuthority::groundPeerReady(30000,30001,6000,24000,true,true,true,false));
    for (unsigned mask=0; mask<16; ++mask) {
        CHECK(ControlAuthority::groundPeerReady(30000,6000,6000,24000,mask&1,mask&2,mask&4,mask&8)==(mask==7));
    }
    for (unsigned m=0; m<2048; ++m) {
        auto bit=[m](unsigned i) { return bool(m & (1u<<i)); };
        const auto a=ControlAuthority::evaluate({bit(0),bit(1),bit(2),bit(3),bit(4),bit(5),
            bit(6),bit(7),bit(8),bit(9),bit(10) ? 1.f : 0.f});
        if (bit(0) || bit(9) || !bit(6) || !bit(3) || !bit(5)) {
            CHECK(!a.servos_allowed && !a.motors_allowed && !a.group_allowed);
        }
        if (!bit(8) || !bit(10)) { CHECK(!a.motors_allowed); }
        if (a.motors_allowed || a.group_allowed) { CHECK(a.armed && a.servos_allowed && bit(1) && bit(4)); }
        if (a.armed) { CHECK(a.group_allowed==bit(7)); }
    }
    const auto a=ControlAuthority::evaluate({false,true,false,true,true,true,true,true,true,false,0.f});
    CHECK(a.servos_allowed && a.group_allowed && !a.motors_allowed && a.denied==ControlAuthority::ZeroPower);
}

void heartbeat()
{
    PublicationMonitor m{};
    // [Chainwing Xin2] 首次受控尝试置低位，即使双话题尚未全部成功，也可检测停摆。
    CHECK(!m.expired(0,1,30000));
    CHECK(!m.expired(1,100,30000) && !m.expired(1,30099,30000));
    CHECK(m.expired(1,30100,30000) && m.expired(1,31000,30000));
    CHECK(!m.expired(3,32000,30000));
    CHECK(!m.expired(3,5,30000));
    CHECK(!m.expired(0xffffffff,40000,30000) && !m.expired(1,71000,30000));
}

void instances()
{
    xin1::YawFreeDecoder a,b,control;
    xin1::Boards straight{}, tilted{};
    tilted[0].roll=.12;
    tilted[1].pitch=-.04;
    xin1::PhysicalState ax{},bx{},cx{};
    double wa{},wb{},wc{};
    for (int i=0; i<100; ++i) {
        CHECK(a.update(tilted,{},ax,wa));
        CHECK(b.update(straight,{},bx,wb));
        CHECK(control.update(tilted,{},cx,wc));
        CHECK(ax==cx && wa==wc && bx!=ax);
        if (i==30) { b.reset(); }
    }
}
} // namespace

int main(int argc, char **argv)
{
    CHECK(argc==2);
    const struct { const char *name; void (*run)(); } tests[] = {
        {"age", age}, {"recovery", recovery}, {"bounds", bounds}, {"failover", failover},
        {"airspeed", airspeed}, {"power", power}, {"authority", authority},
        {"heartbeat", heartbeat}, {"instances", instances}
    };
    for (auto &item : tests) {
        if (std::strcmp(item.name,argv[1])==0) { item.run(); return 0; }
    }
    return 2;
}
