// [Chainwing Xin2] 核心控制律｜定义飞行调节参数、观测历史和混控输入输出，供控制核心调用。
#pragma once

#include "ControlUtils.hpp"
#include "Xin1Control.hpp"
#include "data_profiles/ProfileNewRearWing.hpp"
#include "Platform.hpp"
#include <cstdint>

namespace rsls {

struct FlightTuning {
    profiles::Architecture mode{profiles::DefaultArchitecture};
    float nominal{15.f}, qMin{.35f}, qMax{1.85f};
    float fastHz{2.25f}, slowHz{.65f}, slowSlew{8.f};
    float differenceLimit{.22f};
    float idle{.08f}, lift{.22f}, liftLowSpeed{15.f}, liftHighSpeed{24.5f};
    float groundDeadzone{.18f}, groundMax{.24f}, groundOuterDamping{};
    rsls::Array<float, 3> groundWeights{1.f, .65f, .45f};
    // At 0.28 deg the static reduction is 7.5%. Faster forward bending
    // also predicts load over the measured rotor unloading time constant.
    float flexRateGain{.5f}, flexAngleGain{18.f};
    float flexRateDeadzone{.00872665f}, flexAngleDeadzone{.00069813f};
    // [Chainwing Xin2] 空中正斜率边界、坡度包线和地面偏航目标，独立于冻结矩阵。
    float dutyPerSpeed{.015f}, maxBankDeg{40.f}, groundRateDeg{18.f};
    float bankGuardDeg{12.f}, yawLimitDeg{10.f}, yawRollMixDeg{};
    bool airSlot{true}, voltageCompensation{true}, sharedVoltage{};
};

// [Chainwing Xin2] FD_FAIL_R=0 代表禁用检测，仍保留本机参考上限。
inline float bankCeiling(float requested, int32_t failure) noexcept
{
    return failure > 0 ? minValue(requested, maxValue(0.f, float(failure)-15.f)) : requested;
}

struct AirData {
    float fast{15.f}, slow{15.f}, qScale{1.f}, qSlow{135.5625f}, invQSlow{1.f/135.5625f}, fyNorm{};
    bool fallback{};
};

class AirDataFilter
{
public:
    void reset(float nominal) noexcept;
    const AirData &update(float pitot, bool valid, bool airborne, float fy, const FlightTuning &cfg) noexcept;
    const AirData &data() const noexcept { return data_; }
    // Reject a flat pitot trace for Hold before the general 1.5 s fallback.
    // Reuse the raw 3 ms monitor with the 150 ms sensor freshness budget.
    bool holdPitotStuck() const noexcept { return sameSeconds_ >= .15f; }

private:
    AirData data_{};
    float previous_{NAN}, sameSeconds_{}, fy_{};
};

// Local receive times are in the C0 clock domain. Pair each held wing
// observation with C0 at its arrival, instead of the current fast tick.
class GroundYawHistory
{
public:
    void push(uint64_t time, float rate) noexcept;
    bool at(uint64_t time, float &rate) const noexcept;

private:
    static constexpr unsigned Capacity = 32;
    rsls::Array<uint64_t,Capacity> times_{};
    rsls::Array<float,Capacity> rates_{};
    unsigned next_{}, count_{};
};

struct MotorDemand {
    float collective{}, yaw{}, slowSpeed{}, voltage{22.2f};
    // [Chainwing Xin2] 零总油门差动必须由独立操作显式批准。
    bool armed{}, ground{}, pivotAllowed{};
    // [Chainwing Xin2] 限制增推仅在已确认接地或空中组控有效的对应分支生效。
    bool taxiAllowed{}, coordinated{};
    float yawRate{};
    uint8_t wingRateMask{0x0f};
    rsls::Array<float, 4> relativeYawRates{}; // F1, F2, R1, R2 relative to time-aligned C0
    rsls::Array<float, 6> difference{}; // GZ motor order
};

struct MotorResult {
    rsls::Array<float, 6> output{};
    float lift{}, differentialScale{1.f};
    bool idleActive{};
#ifdef RSLS_XIN1_SITL
    bool groundDiagValid{};
    rsls::Array<float,4> forwardRate{}, forwardAngle{}, groundScale{};
#endif
};

class MotorMixer
{
public:
    MotorResult step(const MotorDemand &in, const FlightTuning &cfg) noexcept;
    void reset() noexcept;

private:
    // [Chainwing Xin2] 只在实际打过方向后短时允许松杆反向阻尼。
    float groundYaw_{}, groundCollective_{}, brakeTime_{};
    rsls::Array<float, 4> flexIntegral_{};
    rsls::Array<float, 4> flexScale_{1.f,1.f,1.f,1.f};
};

float voltageScale(float voltage, bool enabled) noexcept;

struct OuterPI
{
    rsls::Array<float, 2> eta{};
    // [Chainwing Xin2] 仅整机调度器提供余量，纯矩阵对拍沿用机型积分界。
    float rollMin{-4.f}, rollMax{4.f};
    void reserveBank(float reference, float bound) noexcept
    {
        rollMin = minValue(0.f, -bound-reference);
        rollMax = maxValue(0.f, bound-reference);
        eta[0] = clampValue(eta[0], rollMin, rollMax);
    }
    void update(const profiles::NewProfile &profile, const rsls::Array<float, 2> &error,
                const rsls::Array<float, 2> &physicalGap, bool hold, float step = profiles::SlowStep) noexcept;
};

struct Feedforward {
    float alpha{}, w{};
    rsls::Array<float, 4> x{}, y{};
    profiles::PortValues actuators{};
};

Feedforward trimFeedforward(const profiles::NewProfile &profile, float q, float bank) noexcept;

class NewSls
{
public:
    // [Chainwing Xin2] 参数重载查询初始化结果，不再扫描整张机型常数表。
    bool valid(profiles::Architecture mode) const noexcept
    {
        return mode == profiles::Architecture::Central ? centralOk_ :
               mode == profiles::Architecture::Distributed && distributedOk_;
    }
    void reset() noexcept;
    bool update(const xin1::Input &input, bool slow, const AirData &air, const FlightTuning &cfg,
                OuterPI &outer, xin1::Result &result) noexcept;
    bool updateDistributed(const xin1::Input &input, bool slow, const AirData &air, unsigned board,
                           uint16_t slot, const profiles::NewObservation &previous, uint8_t previousMask,
                           OuterPI &outer, xin1::Result &result, rsls::Array<float,7> &local) noexcept;
    profiles::PortValues centralized(const profiles::NewProfile &profile, const profiles::NewObservation &observation,
                                     const Feedforward &feedforward) noexcept;
    profiles::PortValues distributed(const profiles::NewProfile &profile, unsigned board,
                                     const profiles::NewObservation &local, const Feedforward &feedforward) const noexcept;
    void pushCohort(uint16_t sequence, const profiles::NewObservation &network, uint8_t validMask) noexcept;

private:
    // [Chainwing Xin2] 机型常量在创建实例时分别验证一次，动态输入仍逐拍校验。
    const bool centralOk_{profiles::RearWing.valid(profiles::Architecture::Central)};
    const bool distributedOk_{profiles::RearWing.valid(profiles::Architecture::Distributed)};
    struct Workspace {
        profiles::NewObservation observation{}, innovation{};
        xin1::PhysicalState state{};
        Feedforward ff{};
    } work_{};
    void observe(const xin1::Input &input, const AirData &air, const OuterPI &outer,
                                     const xin1::Result &result, const Feedforward &ff) noexcept;
    void holdTarget(const profiles::PortValues &target, const Feedforward &ff, float scale, unsigned board) noexcept;
    void actuators(const xin1::Input &input, float scale, unsigned board, const Feedforward &ff,
                   xin1::Result &result) noexcept;
    rsls::Array<profiles::NewObservation, profiles::MaxNewTaps> history_{};
    unsigned cursor_{}, available_{};
    uint16_t sequence_{};
    bool haveSequence_{};
    xin1::YawFreeDecoder decoder_{};
    profiles::PortValues held_{}, actual_{};
    rsls::Array<float, 2> gap_{};
};

} // namespace rsls
