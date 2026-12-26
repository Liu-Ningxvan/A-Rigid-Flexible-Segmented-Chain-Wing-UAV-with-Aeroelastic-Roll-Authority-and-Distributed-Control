// [Chainwing Xin2] 板间协议｜在控制向量与分板记录之间转换，交由全翼展 CAN FD 帧传输。
#pragma once
#include "FullSpanCan.hpp"

namespace rsls::can::fd {
using span::Kind;
// C0: record 0 contains the entire control vector + byte 62 of the
// overlay. Record 1 carries bytes 0..61. A wing has a single record.
inline FdBatch pack(const Message &msg, uint16_t slot, const Batch &fields) noexcept
{
    FdBatch out{};
    const auto legacy=encode(msg);
    if (!legacy.count || fields.count > fields.frames.size()) { return {}; }
    const unsigned b=msg.board;
    auto &a=out.frames[0]; auto &z=out.frames[1];
    const uint32_t flags=(legacy.frames[0].id>>5)&31u;
    a.id=VersionTag|((b?b+1:0)<<23)|(flags<<16)|slot;
    a.length=b?48:64;
    out.count=b?1:2;
    z.length=64;
    if (!b && uint8_t(slot)!=msg.seq) { return {}; }
    for (unsigned j=0;j<(b?14u:63u);++j) {
        const auto byte=legacy.frames[j/7].data[1+j%7];
        if (b) { a.data[j]=byte; }
        else if (j<62) { z.data[j]=byte; }
        else { a.data[59]=byte; }
    }
    if (b) { a.data[45]=msg.seq; }
    unsigned seen=0;
    for (unsigned k=0;k<fields.count;++k) {
        const auto &f=fields.frames[k]; const auto addr=span::address(f);
        if (!span::belongs(f) || addr.sequence!=slot || addr.board!=b) { return {}; }
        const auto put=[&](unsigned pos,unsigned n,unsigned src=0) {
            for (unsigned j=0;j<n;++j) { a.data[pos+j]=f.data[src+j]; }
        };
        unsigned bit=0;
        switch (addr.kind) {
        case Kind::Reference: if (b) { return {}; } put(0,6,2); bit=1; break;
        case Kind::Rates: if (b) { return {}; } put(6,8); bit=2; break;
        case Kind::Command:
            if (b || !addr.to || addr.to>4) { return {}; }
            put(14+6*(addr.to-1),6); put(38,2,6); bit=2u<<addr.to; break;
        case Kind::Gravity: if (!b) { return {}; } put(14,8); bit=1; break;
        case Kind::Gyro: if (!b) { return {}; } put(22,6); bit=2; break;
        case Kind::Innovation0: put(b?28:40,8); bit=64; break;
        case Kind::Innovation1: put(b?36:48,b?4:6); bit=128; break;
        case Kind::Power: put(b?40:54,5); bit=256; break;
        default: return {};
        }
        if (bit & seen) { return {}; }
        seen|=bit;
    }
    if ((seen&63u)!=(b?3u:63u) || ((seen&192u) && (seen&192u)!=192u)) { return {}; }
    if (seen&64u) { a.id|=HasInnovation; }
    if (seen&256u) { a.id|=HasPower; }
    seal(a);
    if (!b) { z.id=a.id|(1u<<23); seal(z); }
    return out;
}

class Receiver {
    struct Pair { FdFrame halves[2]{}; uint8_t mask{}; uint64_t now{}; };
    Pair pending_[2]{};
public:
    template<class Sink>
    bool ingest(const FdFrame &f,unsigned lane,uint64_t now,const Sink &sink) noexcept
    {
        if (lane>1 || !valid(f)) { return false; }
        const auto b=board(f); const auto seq=uint16_t(f.id);
        const FdFrame *head=&f, *tail=&f;
        if (!b) {
            auto &p=pending_[lane]; const unsigned i=record(f);
            if (p.mask && (now<p.now || now-p.now>5000u)) { p.mask=0; }
            if (p.mask) {
                const auto current=p.halves[p.mask==1?0:1].id;
                if (span::newer(seq,uint16_t(current))) { p.mask=0; }
                else if (((current^f.id)&~(1u<<23)) || (p.mask&(1u<<i))) { return false; }
            }
            if (!p.mask) { p.now=now; }
            p.halves[i]=f; p.mask|=uint8_t(1u<<i);
            if (p.mask!=3) { return true; }
            p.mask=0; head=&p.halves[0]; tail=&p.halves[1];
        }
        const auto &d=head->data;
        const Flags flags{bool(f.id&(1u<<20)),bool(f.id&(1u<<19)),Nav((f.id>>16)&7)};
        const auto take=[&](Kind kind,unsigned start,unsigned n,unsigned dest=span::All) {
            Frame r=span::make(kind,b,dest,seq);
            for (unsigned i=0;i<n;++i) { r.data[i+(kind==Kind::Reference?2:0)]=d[start+i]; }
            if (kind==Kind::Gyro || kind==Kind::Innovation1) { span::word(r,3,seq); }
            if (kind==Kind::Reference) { span::word(r,0,seq); }
            if (kind==Kind::Command) { r.data[6]=d[38]; r.data[7]=d[39]; }
            sink(lane,r);
        };
        if (!b) {
            take(Kind::Reference,0,6); take(Kind::Rates,6,8);
            for (unsigned i=1;i<5;++i) { take(Kind::Command,14+(i-1)*6,6,i); }
        } else { take(Kind::Gravity,14,8); take(Kind::Gyro,22,6); }
        if (f.id&HasInnovation) { take(Kind::Innovation0,b?28:40,8); take(Kind::Innovation1,b?36:48,b?4:6); }
        if (f.id&HasPower) { take(Kind::Power,b?40:54,5); }
        for (unsigned k=0;k<Layout[b].fragments;++k) {
            Frame r{}; r.id=idFor(b,k,flags); r.data[0]=b?d[45]:uint8_t(seq);
            for (unsigned j=0;j<7;++j) {
                const unsigned ix=7*k+j;
                r.data[1+j]=ix==62 ? d[59] : tail->data[ix];
            }
            sink(lane,r);
        }
        return true;
    }
};
} // namespace rsls::can::fd
