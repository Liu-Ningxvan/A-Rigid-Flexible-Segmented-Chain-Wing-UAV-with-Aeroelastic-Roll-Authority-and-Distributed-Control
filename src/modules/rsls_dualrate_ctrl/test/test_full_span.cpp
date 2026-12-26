// [Chainwing Xin2] 主机测试｜检查全翼展 CAN 帧及载荷的一致性，验证收发两端的协议约定。
#include "can/DualCanTransport.hpp"

#include <cassert>
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {
using namespace rsls::can;
namespace s = rsls::can::span;

bool close(float a, float b, float limit=.0002f) { return std::fabs(a-b) <= limit; }
void require(bool v) { if (!v) { std::abort(); } }

void reference()
{
    s::Receiver rx;
    constexpr uint16_t n = 65535;
    s::Reference r{};
    r.sequence = n;
    r.roll = .2f; r.pitch = -.1f; r.q = .62f;
    r.rates = {.7f,-.4f,.1f};
    // [Chainwing Xin2] 架构位随配对帧完整传递，非 C0 源地址不能刷新参考。
    r.flags = s::Armed | s::SolutionValid | s::Distributed;
    Batch frames{};
    s::references(frames,r);
    require(frames.count == 2);
    require(!s::belongs(encode(Message{}).frames[0]));
    require(rx.ingest(frames.frames[1],0,1,3000));
    require(rx.snapshot().reference.time == 0);
    require(rx.ingest(frames.frames[0],1,1,3300));
    require(close(rx.snapshot().reference.q,r.q));
    require((rx.snapshot().reference.flags & s::ArchitectureMask) == s::Distributed);
    auto foreign = frames.frames[1];
    foreign.id |= (2u<<19);
    require(!rx.ingest(foreign,1,1,3350) && rx.snapshot().reference.time == 3300);
    for (unsigned i=0; i<3; ++i) { require(close(rx.snapshot().reference.rates[i],r.rates[i],.0003f)); }
    require(!rx.ingest(frames.frames[0],0,1,3400));
    require(rx.snapshot().duplicates == 1 && rx.snapshot().laneTime[0][0] == 3400);
    const auto packet = s::command(2,n,5.f,-15.f,.75f,1.f/241.f);
    require(!rx.ingest(packet,1,1,3600));
    require(rx.ingest(packet,1,2,3600));
    require(close(rx.snapshot().command.motor,.75f));
    require(close(rx.snapshot().command.invQ,1.f/241.f));
    r.sequence = 0;
    frames = {};
    s::references(frames,r);
    for (const auto &f : {frames.frames[0],frames.frames[1]}) { require(rx.ingest(f,0,1,18000)); }
    require(rx.snapshot().reference.sequence == 0 && rx.snapshot().previousReference.sequence == n);
    r.sequence = 900;
    frames = {};
    s::references(frames,r);
    for (const auto &f : {frames.frames[0],frames.frames[1]}) { require(rx.ingest(f,0,1,320000)); }
    require(rx.snapshot().reference.sequence == 900);
}

void cohort()
{
    s::Receiver rx;
    for (unsigned b=1; b<5; ++b) {
        Batch frames{};
        s::observations(frames,b,8,{0.f,0.f,1.f},{0.f,0.f,float(b)*.1f},0,s::SensorValid);
        require(rx.ingest(frames.frames[0],1,0,7000+b*100));
        require(rx.ingest(frames.frames[1],1,0,7100+b*100));
        if (b<4) { require(rx.snapshot().cohort.time == 0); }
    }
    require(rx.snapshot().cohort.time == 7500);
    auto latest = rx.snapshot().cohort;
    require(latest.sequence==8 && close(latest.nodes[4].gyro[2],.4f,.0003f));
    Batch frames{};
    s::innovations(frames,1,8,{1.f,2.f,3.f,4.f,5.f,6.f,7.f});
    require(rx.ingest(frames.frames[0],1,0,8500));
    require(rx.ingest(frames.frames[1],1,0,8600));
    require(close(rx.snapshot().innovations[1].values[5],6.f));
    frames = {};
    s::innovations(frames,1,9,{1.f,2.f,3.f,4.f,5.f,7.f,7.f});
    for (unsigned i=0; i<frames.count; ++i) { require(rx.ingest(frames.frames[i],0,0,24000+i)); }
    require(rx.snapshot().innovations[1].sequence == 9);
    require(rx.snapshot().previousInnovations[1].sequence == 8);
    require(close(rx.snapshot().previousInnovations[1].values[5],6.f));
    const auto p=s::power(1,8,22.2f,17.f,0);
    require(rx.ingest(p,1,0,8600) && close(rx.snapshot().volts[1],22.2f));
}
} // namespace

int main()
{
    reference();
    cohort();
    // [Chainwing Xin2] 使用投产路由，随批次携带电源时不应强制第二路。
    FdFrame packet{};
    packet.id = fd::HasPower;
    require(DualCanTransport::routes(packet,0,0)==3 && DualCanTransport::routes(packet,0,1)==3 &&
            DualCanTransport::routes(packet,1,0)==1 && DualCanTransport::routes(packet,1,1)==2);
    s::SlotClock clock;
    clock.align(30000,2);
    require(clock.locked() && clock.phase(36000)==0 && clock.phase(39000)==1);
    clock.align(45200,2);
    require(clock.phase(51200)==0);
    std::cout << "Full-span CAN codec, paired rollover, redundancy and phase lock passed\n";
}
