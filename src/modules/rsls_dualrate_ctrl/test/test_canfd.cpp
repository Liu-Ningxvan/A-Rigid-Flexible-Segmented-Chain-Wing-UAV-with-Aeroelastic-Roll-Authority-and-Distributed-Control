// [Chainwing Xin2] 主机测试｜分别覆盖 CAN FD 编解码、时钟与 UDP 传输，核对板间收发约定。
#include "can/BoardPackets.hpp"
#include "can/DualCanTransport.hpp"
#include "core/SimSlowSlot.hpp"
#include "core/rsls_core.hpp"
#include <cstdio>
#include <cstdlib>
#include <poll.h>
#include <unistd.h>
#include <vector>
#define REQUIRE(expr) do { if (!(expr)) { std::fprintf(stderr,"line %d: %s\n",__LINE__,#expr); std::abort(); } } while(0)
using namespace rsls;
using namespace rsls::can;
namespace sp=rsls::can::span;
namespace fp=rsls::profiles;

static FdBatch packet(unsigned b, uint16_t n, bool innovation, bool power, std::vector<Frame> &expected)
{
    Message m{};
    m.board=b; m.seq=uint8_t(n);
    m.flags={true,true,Nav::Stabilized};
    for (unsigned i=0;i<8;++i) { m.innovation[i]=.1f*(1+i); }
    m.servoGap={1.f,-1.f}; m.reference.feedforward[15]=.08f;
    m.reference.measuredHeading=.77f; m.reference.airspeed=16.f;
    Batch q{};
    if (b) {
        // [Chainwing Xin2] 新的动力就绪和总许可位必须穿过完整编解码与逐位损坏检测。
        sp::observations(q,b,n,{.01f,-.03f,.98f},{.1f,.2f,.3f},3,sp::SensorValid | sp::MotorReady);
    } else {
        sp::Reference r{}; r.sequence=n; r.flags=13 | sp::MotorPermit; r.calibration=7;
        r.roll=.35f; r.pitch=-.12f; r.q=.82f; r.rates={-.1f,.2f,-.3f};
        sp::references(q,r);
        for (unsigned i=1;i<5;++i) { q.frames[q.count++]=sp::command(i,n,float(-int(i)),2.f,.31f,.008f); }
    }
    if (innovation) { sp::innovations(q,b,n,{1.f,-2.f,.3f,.1f,.55f,.42f,b?0.f:.4f}); }
    if (power) { q.frames[q.count++]=sp::power(b,n,20.7f,3.62f,3); }
    const auto z=encode(m);
    expected.assign(q.frames.begin(),q.frames.begin()+q.count);
    expected.insert(expected.end(),z.frames.begin(),z.frames.begin()+z.count);
    return fd::pack(m,n,q);
}

static void codec()
{
    std::vector<Frame> expected,actual;
    const auto emit=[&](unsigned,const Frame &r){actual.push_back(r);};
    for (unsigned b=0;b<5;++b) {
        for (unsigned options=0;options<4;++options) {
            for (unsigned n:{65535u,0u,1u,128u,257u}) {
                const auto bundle=packet(b,n,options&1,options&2,expected);
                REQUIRE(bundle.count==(b?1:2));
                fd::Receiver rx;
                actual.clear();
                for (unsigned k=bundle.count;k--;) {
                    const auto &f=bundle.frames[k];
                    REQUIRE(fd::valid(f)&&f.length==(b?48:64)&&fd::board(f)==b);
                    FdFrame x{};
                    auto wire=fd::serialize(f);
                    REQUIRE(fd::deserialize(wire,x));
                    REQUIRE(x.id==f.id && x.data==f.data);
                    REQUIRE(rx.ingest(x,0,1500,emit));
                    if (k) { REQUIRE(actual.empty()); }
                    for (unsigned bit=0;bit<576;++bit) {
                        auto bad=wire;
                        bad[bit/8]^=uint8_t(1u<<(bit%8));
                        REQUIRE(!fd::deserialize(bad,x));
                    }
                }
                REQUIRE(actual.size()==expected.size());
                for (unsigned j=0;j<expected.size();++j) {
                    REQUIRE(actual[j].id==expected[j].id && actual[j].data==expected[j].data);
                }
            }
        }
    }
    auto a=packet(0,65535,true,true,expected);
    auto z=packet(0,0,true,true,expected);
    actual.clear();
    fd::Receiver rx;
    REQUIRE(rx.ingest(a.frames[0],0,1000,emit));
    REQUIRE(rx.ingest(a.frames[1],1,1000,emit));
    REQUIRE(rx.ingest(z.frames[1],0,2000,emit));
    REQUIRE(!rx.ingest(a.frames[0],0,2001,emit));
    REQUIRE(actual.empty());
    REQUIRE(rx.ingest(z.frames[0],0,2002,emit));
    REQUIRE(actual.size()==expected.size());
    REQUIRE(rx.ingest(z.frames[0],1,9000,emit));
    REQUIRE(rx.ingest(z.frames[1],1,15000,emit));
    REQUIRE(actual.size()==expected.size());
    z.frames[0].id^=1u<<26; fd::seal(z.frames[0]); REQUIRE(!fd::valid(z.frames[0]));
    REQUIRE(fd::PeakUs==2128);
    std::printf("100 round trips, %u single-bit corruptions, pair isolation, 16-bit wrap, %u us\n",120*576,fd::PeakUs);
}

static void timing()
{
    for (auto mode:{fp::Architecture::Central,fp::Architecture::Distributed}) {
        const unsigned n=fp::ratio(mode),step=fp::slowUs(mode);
        REQUIRE(step==(mode==fp::Architecture::Distributed?6000u:15000u));
        SimSlowSlot slots;
        for (unsigned t=10;t<1010;++t) {
            unsigned phase{};
            REQUIRE(slots.accept(t,phase,n)&&phase==t%n);
            REQUIRE(!slots.accept(t,phase,n));
        }
        sp::SlotClock clock;
        clock.align(30000,1,step);
        REQUIRE(clock.phase(step==6000?33000:36000)==0);
        WatchdogParams wp{};wp.periodUs=step;
        WatchdogV3b w(wp);
        for (unsigned us=step;us<=60000;us+=step) {
            w.update(false,false,false,us);
            REQUIRE((w.state()==WatchdogState::Failsafe)==(us==60000));
        }
        for (unsigned us=step;us<=3000000;us+=step) {
            w.update(true,false,false,60000+us);
            REQUIRE((w.state()==WatchdogState::Recovery)==(us==3000000));
        }
        unsigned elapsed=3000000;
        while (elapsed<3300000 && w.state()!=WatchdogState::Normal) { elapsed+=step;w.update(true,false,false,60000+elapsed); }
        REQUIRE(elapsed>=3225000 && elapsed<3225000+step && w.state()==WatchdogState::Normal);
        using Gate=TakeoffIntegralGate;
        Gate gate;Gate::Parameters par{};par.enabled=true;par.staged=true;
        par.holdSeconds=.30f;par.landingDebounce=.45f;par.landingAirspeed=10.f;gate.configure(par);
        Gate::Input x{}; x.barometerValid=true; x.pitotValid=true; x.throttleValid=true;
        x.stabilized=true;x.throttle=.5f;x.altitude=100;x.now=x.barometerSample=3000;
        gate.update(x);x.armed=true;x.altitude=108;x.airspeed=16;
        for (unsigned us=0;us<=300000;us+=3000) {
            x.now=x.barometerSample=6000+us;gate.update(x);
            REQUIRE((gate.phase()==TakeoffPhase::Active)==(us==300000));
        }
        x.airspeed=9;x.throttle=.05f;x.centerRollRad=0.f;
        for (unsigned us=0;us<=450000;us+=3000) {
            x.now=x.barometerSample=309000+us;gate.update(x);
            REQUIRE((gate.phase()==TakeoffPhase::Hold)==(us==450000));
        }
        std::printf("mode %u: period %u us, fail 60000, recovery 3000000, normal %u, gate 300/450 ms\n",unsigned(mode),step,elapsed);
    }
}

static void udp()
{
    std::vector<Frame> expected;
    const auto base=uint16_t(30000+getpid()%20000);
    UdpMulticastCanTransport tx(base,base+1),rx(base,base+1);
    REQUIRE(tx.open() && rx.open());
    DualCanTransport dual(tx);
    for (unsigned lane=0;lane<2;++lane) {
        for (unsigned b=0;b<5;++b) {
            auto q=packet(b,42,true,true,expected);
            for (unsigned j=0;j<q.count;++j) {
                auto &f=q.frames[j];
                REQUIRE(dual.routes(f,0,lane)==3 && dual.routes(f,1,lane)==(1u<<lane));
                REQUIRE(dual.send(lane,f));
                pollfd p{rx.descriptor(lane),POLLIN,0};
                REQUIRE(poll(&p,1,500)==1);
                FdFrame x{};REQUIRE(rx.receive(lane,x)==1);
                REQUIRE(x.id==f.id && x.data==f.data && x.length==f.length);
                f.data[0]^=1;REQUIRE(!dual.send(lane,f));
            }
        }
    }
    std::puts("two UDP lanes: 12 FD datagrams OK");
}
int main(int argc,char **argv)
{
    REQUIRE(argc==2);
    if (argv[1][0]=='c') { codec(); }
    else if (argv[1][0]=='t') { timing(); }
    else { udp(); }
}
