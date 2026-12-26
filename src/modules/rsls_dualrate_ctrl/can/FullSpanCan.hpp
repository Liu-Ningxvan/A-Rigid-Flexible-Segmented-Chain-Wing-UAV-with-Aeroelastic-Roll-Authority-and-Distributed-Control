// [Chainwing Xin2] 板间协议｜声明全翼展标识、消息类型和载荷接口，约束各板对帧的解释。
#pragma once

#include "CanProtocol.hpp"
#include "../core/ControlUtils.hpp"

namespace rsls::can::span {

enum class Kind : uint8_t { Reference, Rates, Command, Gravity, Gyro, Power, Innovation0, Innovation1 };
constexpr uint32_t TagMask = 0x1c000000u;
constexpr uint32_t Tag = 0x10000000u;
constexpr uint32_t Auxiliary = 0x18000000u;
static_assert((Domain & TagMask) != Tag && (Domain & TagMask) != Auxiliary, "Disjoint CAN identifiers");
constexpr uint8_t All = 7;
constexpr uint64_t MaxAge = 45000;
constexpr float RateScale = 2048.f;
constexpr float ServoScale = 256.f;
constexpr float PressureScale = 8192.f;
constexpr float InversePressureScale = 262144.f;
using Vector = Array<float, 3>;

struct Address {
    Kind kind{};
    uint8_t board{}, to{};
    uint16_t sequence{};
};
inline bool belongs(const Frame &f) noexcept { return (f.id & TagMask) == Tag || (f.id & TagMask) == Auxiliary; }

inline Frame make(Kind type, unsigned board, unsigned to, uint16_t seq) noexcept
{
    Frame f{};
    f.id = (type == Kind::Power ? Auxiliary : Tag) | (unsigned(type)<<22) | (board<<19) | (to<<16) | seq;
    return f;
}

inline Address address(const Frame &f) noexcept
{
    return {Kind((f.id>>22)&15u), uint8_t((f.id>>19)&7u), uint8_t((f.id>>16)&7u), uint16_t(f.id)};
}

inline void word(Frame &f, unsigned i, uint16_t x) noexcept
{
    f.data[2*i] = uint8_t(x);
    f.data[2*i+1] = uint8_t(x>>8);
}

inline uint16_t word(const Frame &f, unsigned i) noexcept
{
    return uint16_t(f.data[2*i] | unsigned(f.data[2*i+1])<<8);
}

inline void value(Frame &f, unsigned i, float x, float scale) noexcept
{
    word(f,i,uint16_t(quant(x,scale,-32767,32767)));
}

inline float value(const Frame &f, unsigned i, float scale) noexcept
{
    return float(signed16(word(f,i))) / scale;
}

inline bool newer(uint16_t a, uint16_t b) noexcept { return int16_t(a-b) > 0; }

struct Reference {
    uint16_t sequence{};
    uint64_t time{};
    float roll{}, pitch{}, q{1.f};
    Vector rates{};
    uint8_t flags{}, calibration{};
};

struct Command {
    uint16_t sequence{};
    uint64_t time{};
    Array<float, 2> servo{};
    float motor{}, invQ{};
};

struct Node {
    uint16_t sequence{};
    uint64_t time{};
    Vector gravity{}, gyro{};
    uint8_t saturation{}, health{};
};

struct Cohort {
    uint16_t sequence{};
    uint64_t time{};
    Array<Node, BoardCount> nodes{};
};

struct Observation {
    uint16_t sequence{};
    uint64_t time{};
    Array<float, 7> values{};
};

struct Snapshot {
    Reference reference{}, previousReference{};
    Command command{};
    Cohort cohort{};
    Array<Node, BoardCount> nodes{};
    Array<Observation, BoardCount> innovations{}, previousInnovations{};
    Array<Array<uint64_t, BoardCount>, 2> laneTime{};
    Array<float, BoardCount> volts{}, current{};
    uint32_t duplicates{};
};

// [Chainwing Xin2] 在现有 CRC 覆盖字节内分开地面动力就绪与总许可，不占用解锁位。
enum Flag : uint8_t {
    Armed = 1, Ground = 2, Controlled = 4, SolutionValid = 8, GroundLock = 16, MotorPermit = 32,
    // [Chainwing Xin2] 仅完整重组且源板为 C0 的参考携带架构。00 保留为无效，拒绝旧版混装。
    Central = 64, Distributed = 128, ArchitectureMask = Central | Distributed
};
enum Health : uint8_t { SensorValid = 1, LowVoltage = 2, MotorReady = 4 };

inline void references(Batch &batch, const Reference &r) noexcept
{
    auto a = make(Kind::Reference,0,All,r.sequence);
    word(a,0,r.sequence);
    value(a,1,r.roll,AttitudeScale);
    value(a,2,r.pitch,AttitudeScale);
    word(a,3,uint16_t(quant(r.q,PressureScale,0,65535)));
    auto b = make(Kind::Rates,0,All,r.sequence);
    for (unsigned i=0; i<3; ++i) { value(b,i,r.rates[i],RateScale); }
    b.data[6] = r.flags;
    b.data[7] = r.calibration;
    batch.frames[batch.count++] = a;
    batch.frames[batch.count++] = b;
}

inline Frame command(unsigned board, uint16_t seq, float first, float second, float motor, float invQ, bool groundCutOnly = false) noexcept
{
    auto f = make(Kind::Command,0,board,seq);
    value(f,0,first,ServoScale);
    value(f,1,second,ServoScale);
    // Round powered ground commands down so a CAN quantization step cannot add thrust.
    const uint16_t code = groundCutOnly && std::isfinite(motor) ?
        uint16_t(rsls::clampValue(motor,0.f,1.f)*65535.f) : uint16_t(quant(motor,65535.f,0,65535));
    word(f,2,code);
    word(f,3,uint16_t(quant(invQ,InversePressureScale,0,65535)));
    return f;
}

inline void observations(Batch &batch, unsigned board, uint16_t seq, const Vector &g, const Vector &w,
                         uint8_t saturation, uint8_t health) noexcept
{
    auto a = make(Kind::Gravity,board,All,seq);
    auto b = make(Kind::Gyro,board,All,seq);
    for (unsigned i=0; i<3; ++i) {
        value(a,i,g[i],32767.f);
        value(b,i,w[i],RateScale);
    }
    a.data[6] = saturation;
    a.data[7] = health;
    word(b,3,seq);
    batch.frames[batch.count++] = a;
    batch.frames[batch.count++] = b;
}

inline void innovations(Batch &batch, unsigned board, uint16_t seq, const Array<float,7> &v) noexcept
{
    auto a = make(Kind::Innovation0,board,All,seq);
    auto b = make(Kind::Innovation1,board,All,seq);
    for (unsigned i=0; i<4; ++i) { value(a,i,v[i],1024.f); }
    for (unsigned i=0; i<3; ++i) { value(b,i,v[i+4],1024.f); }
    word(b,3,seq);
    batch.frames[batch.count++] = a;
    batch.frames[batch.count++] = b;
}

inline Frame power(unsigned board, uint16_t seq, float volts, float amps, uint8_t alarms) noexcept
{
    auto f = make(Kind::Power,board,All,seq);
    word(f,0,uint16_t(quant(volts,1000.f,0,65535)));
    value(f,1,amps,100.f);
    f.data[4] = alarms;
    return f;
}

class Receiver
{
public:
    bool ingest(const Frame &f, unsigned lane, unsigned own, uint64_t now) noexcept;
    const Snapshot &snapshot() const noexcept { return snapshot_; }

private:
    template<typename T> struct Pending {
        T value{};
        uint8_t seen{};
        bool accept(uint16_t seq, uint8_t bit) noexcept
        {
            if (!seen || newer(seq,value.sequence)) {
                value = {};
                value.sequence = seq;
                seen = 0;
            }
            if (value.sequence != seq || (seen & bit)) { return false; }
            seen |= bit;
            return true;
        }
    };
    Snapshot snapshot_{};
    Pending<Reference> reference_{};
    Array<Pending<Node>, BoardCount> nodes_{};
    Array<Pending<Observation>, BoardCount> innovations_{};
    Array<uint16_t, BoardCount> lastPower_{};
    uint8_t havePower_{};
};

class SlotClock
{
public:
    void align(uint64_t received, unsigned board, unsigned period = 15000u) noexcept
    {
        constexpr uint64_t offset[]{0,6000,6000,7000,8000};
        if (board >= BoardCount || (period != 15000u && period != 6000u)) { return; }
        if (unsigned(period_) != period) { previous_ = 0; period_ = period; }
        if (!received || received == previous_) { return; }
        const uint64_t aim = (received + (period_ == 6000 ? 3000u : offset[board])) % period_;
        if (!previous_) {
            origin_ = int32_t(aim);
        } else {
            int32_t delta = int32_t(aim)-origin_;
            if (delta > period_/2) { delta -= period_; }
            if (delta < -period_/2) { delta += period_; }
            origin_ = (origin_+clampValue<int32_t>(delta,-250,250)+period_)%period_;
        }
        previous_ = received;
    }

    unsigned phase(uint64_t sample) const noexcept
    {
        return unsigned((sample+period_-uint64_t(origin_))%period_)/3000u;
    }

    bool locked() const noexcept { return previous_ != 0; }

private:
    uint64_t previous_{};
    int32_t origin_{}, period_{15000};
};

} // namespace rsls::can::span
