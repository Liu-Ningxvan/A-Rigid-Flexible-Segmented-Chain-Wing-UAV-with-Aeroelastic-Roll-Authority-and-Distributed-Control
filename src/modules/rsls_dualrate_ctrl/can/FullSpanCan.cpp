// [Chainwing Xin2] 板间协议｜按板号与序号校验、去重和重组全翼展消息，供双路板间传输和主机回归共用。
#include "FullSpanCan.hpp"

namespace rsls::can::span {
namespace {

constexpr uint8_t A = 1, B = 2;
constexpr uint64_t Restart = 250000;

bool expired(uint64_t now, uint64_t then) noexcept
{
    return then && now >= then && now - then > Restart;
}
} // namespace

bool Receiver::ingest(const Frame &f, unsigned lane, unsigned own, uint64_t now) noexcept
{
    if (!belongs(f) || lane > 1) { return false; }
    const Address a = address(f);
    if (a.board >= BoardCount || (a.to != own && a.to != All) || a.board == own) { return false; }

    const auto duplicate = [this, lane, now, a](uint16_t current) {
        if (current == a.sequence) {
            ++snapshot_.duplicates;
            snapshot_.laneTime[lane][a.board] = now;
        }
        return false;
    };

    switch (a.kind) {
    case Kind::Reference:
    case Kind::Rates: {
        if (a.board != 0 || a.to != All) { return false; }
        if (expired(now, snapshot_.reference.time)) { reference_ = {}; snapshot_.reference = {}; snapshot_.previousReference = {}; snapshot_.command = {}; }
        const bool first = a.kind == Kind::Reference;
        if (first && word(f,0) != a.sequence) { return false; }
        if (!reference_.accept(a.sequence, first ? A : B)) { return duplicate(reference_.value.sequence); }
        auto &r = reference_.value;
        if (first) {
            r.roll = value(f,1,AttitudeScale);
            r.pitch = value(f,2,AttitudeScale);
            r.q = float(word(f,3))/PressureScale;
        } else {
            for (unsigned i=0; i<3; ++i) { r.rates[i] = value(f,i,RateScale); }
            r.flags = f.data[6];
            r.calibration = f.data[7];
        }
        if (reference_.seen == (A|B) && r.q >= .2f && r.q <= 2.f) {
            r.time = now;
            snapshot_.previousReference = snapshot_.reference;
            snapshot_.reference = r;
        }
        break;
    }
    case Kind::Command: {
        if (a.board != 0 || a.to != own) { return false; }
        auto &c = snapshot_.command;
        if (c.time && !expired(now,c.time) && !newer(a.sequence,c.sequence)) { return duplicate(c.sequence); }
        c.sequence = a.sequence;
        c.time = now;
        c.servo = {value(f,0,ServoScale),value(f,1,ServoScale)};
        c.motor = float(word(f,2))/65535.f;
        c.invQ = float(word(f,3))/InversePressureScale;
        break;
    }
    case Kind::Gravity:
    case Kind::Gyro: {
        if (!a.board || a.to != All) { return false; }
        auto &p = nodes_[a.board];
        if (expired(now,snapshot_.nodes[a.board].time)) { p = {}; snapshot_.nodes[a.board] = {}; }
        const bool gravity = a.kind == Kind::Gravity;
        if (!gravity && word(f,3) != a.sequence) { return false; }
        if (!p.accept(a.sequence,gravity ? A : B)) { return duplicate(p.value.sequence); }
        if (gravity) {
            for (unsigned i=0; i<3; ++i) { p.value.gravity[i] = value(f,i,32767.f); }
            p.value.saturation = f.data[6];
            p.value.health = f.data[7];
        } else {
            for (unsigned i=0; i<3; ++i) { p.value.gyro[i] = value(f,i,RateScale); }
        }
        if (p.seen == (A|B)) {
            p.value.time = now;
            snapshot_.nodes[a.board] = p.value;
            bool same = true;
            for (unsigned b=1; b<BoardCount; ++b) {
                const auto &node = snapshot_.nodes[b];
                same &= node.time && now >= node.time && now-node.time <= MaxAge &&
                        node.sequence == a.sequence && (node.health & SensorValid);
            }
            if (same) { snapshot_.cohort = {a.sequence, now, snapshot_.nodes}; }
        }
        break;
    }
    case Kind::Power:
        if (havePower_ & (1u<<a.board)) {
            if (!newer(a.sequence,lastPower_[a.board])) { return false; }
        }
        lastPower_[a.board] = a.sequence;
        havePower_ |= uint8_t(1u<<a.board);
        snapshot_.volts[a.board] = float(word(f,0))*.001f;
        snapshot_.current[a.board] = value(f,1,100.f);
        return true;
    case Kind::Innovation0:
    case Kind::Innovation1: {
        const bool first = a.kind == Kind::Innovation0;
        if (!first && word(f,3) != a.sequence) { return false; }
        auto &p = innovations_[a.board];
        if (expired(now,snapshot_.innovations[a.board].time)) {
            p = {};
            snapshot_.innovations[a.board] = {};
            snapshot_.previousInnovations[a.board] = {};
        }
        if (!p.accept(a.sequence,first ? A : B)) { return duplicate(p.value.sequence); }
        for (unsigned i=0; i<(first ? 4u : 3u); ++i) { p.value.values[(first ? 0u : 4u)+i] = value(f,i,1024.f); }
        if (p.seen == (A|B)) {
            p.value.time = now;
            snapshot_.previousInnovations[a.board] = snapshot_.innovations[a.board];
            snapshot_.innovations[a.board] = p.value;
        }
        break;
    }
    default: return false;
    }

    snapshot_.laneTime[lane][a.board] = now;
    return true;
}

} // namespace rsls::can::span
