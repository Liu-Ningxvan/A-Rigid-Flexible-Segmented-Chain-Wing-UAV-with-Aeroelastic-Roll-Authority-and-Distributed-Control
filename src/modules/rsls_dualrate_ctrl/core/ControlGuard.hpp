// [Chainwing Xin2] 无平台依赖的控制权限、数据年龄、监控及混合策略，供实板与主机同源使用。
#pragma once
#include "rsls_core.hpp"

namespace rsls {

struct ControlAuthority {
    enum Reason : uint32_t {
        HardLock = 1, Disarmed = 2, InvalidSensor = 4, NoIO = 8, NoMode = 16,
        PeerVeto = 32, ZeroPower = 64, NoGroup = 128, MotorVeto = 256, PublicationLost = 512
    };
    bool hard_locked{}, servos_allowed{}, motors_allowed{}, group_allowed{}, armed{};
    uint32_t denied{};

    struct Input {
        bool hardLock, armed, prearmed, sensors, io, mode, peer, group, powerPermit, publicationLost;
        float motorLimit;
    };

    // [Chainwing Xin2] 对端心跳、传感有效、机内许可和动力就绪分别检查，拒绝过期或未来样本。
    static bool groundPeerReady(uint64_t now, uint64_t nodeTime, uint64_t ackTime, uint64_t lifetime,
                                bool sensor, bool ready, bool armedPeer, bool alert) noexcept
    {
        return nodeTime && ackTime && now >= nodeTime && now >= ackTime &&
               now-nodeTime <= lifetime && now-ackTime <= lifetime && sensor && ready && armedPeer && !alert;
    }

    // [Chainwing Xin2] 舵机预解锁只保留原有本地通道，未通过飞控或对端否决不能进入组控。
    static ControlAuthority evaluate(const Input &i) noexcept
    {
        ControlAuthority a{};
        const auto deny = [&a](bool condition, Reason reason) { if (condition) { a.denied |= reason; } };
        deny(i.hardLock, HardLock);
        deny(i.publicationLost, PublicationLost);
        deny(!i.armed, Disarmed);
        deny(!i.sensors, InvalidSensor);
        deny(!i.io, NoIO);
        deny(!i.mode, NoMode);
        deny(!i.peer, PeerVeto);
        deny(!(i.motorLimit > 0.f) || !std::isfinite(i.motorLimit), ZeroPower);
        deny(!i.group, NoGroup);
        deny(!i.powerPermit, MotorVeto);
        a.hard_locked = i.hardLock || i.publicationLost;
        a.servos_allowed = !a.hard_locked && i.sensors && i.mode && i.peer && (i.prearmed || i.armed);
        a.armed = a.servos_allowed && i.armed && i.io;
        a.motors_allowed = a.armed && !(a.denied & (ZeroPower | MotorVeto));
        a.group_allowed = a.armed && i.group;
        return a;
    }
};

// [Chainwing Xin2] 只有新慢拍成功才能续期。快拍重算、重放旧序号或独立电机写入均不能续期。
struct CommandAge {
    uint64_t servoTime{}, motorTime{};
    uint16_t source{};
    bool servoValid{}, motorValid{};
    void acceptSlow(uint16_t slot, uint64_t now) noexcept
    {
        if (servoValid && slot == source) { return; }
        servoValid = true;
        source = slot;
        servoTime = now;
    }
    bool usable(bool solved, uint64_t now, uint32_t period) const noexcept
    {
        return solved && servoFresh(now, period);
    }
    void motor(uint64_t now, bool valid) noexcept { motorTime = now; motorValid = valid; }
    bool servoFresh(uint64_t now, uint32_t period) const noexcept
    {
        return servoValid && now >= servoTime && now - servoTime < period;
    }
    bool motorFresh(uint64_t now, uint32_t limit) const noexcept
    {
        return motorValid && now >= motorTime && now - motorTime <= limit;
    }
};

// [Chainwing Xin2] 无效或超龄电压不参与补偿，未来时间和未采样同样无效。
inline bool usableBattery(uint64_t now, uint64_t time, bool connected, float voltage) noexcept
{
    return connected && time && now >= time && now-time <= 500000u && std::isfinite(voltage) && voltage > 0.f;
}

constexpr float GlideDefault = .045f;
inline float glideTarget(float value) noexcept
{
    return std::isfinite(value) && value >= 0.f ? minValue(value,1.f) : GlideDefault;
}

// [Chainwing Xin2] 保存已补偿的最终占空比。滑翔目标同域，恢复端点在切入恢复时锁存。
struct GlideBlend {
    float anchor{}, resume{};
    bool gliding{}, recovering{};
    float step(float demand, float previous, float target, float mix, bool recovery, float alpha) noexcept
    {
        if (mix > 0.f) {
            if (!gliding || recovering) { anchor = previous; }
            gliding = true;
            recovering = false;
            return anchor + mix * (target - anchor);
        }
        if (recovery && gliding) {
            if (!recovering) { resume = previous; }
            recovering = true;
            return resume + alpha * (demand - resume);
        }
        gliding = recovering = false;
        return demand;
    }
};

inline float restoreServo(float local, float full, float alpha) noexcept
{
    if (alpha >= 1.f) { return full; }
    if (alpha <= 0.f) { return local; }
    return local + alpha * (full - local);
}

template<class Warn>
inline float bounded(const char *name, float value, float fallback, float low, float high, Warn warn) noexcept
{
    const float used = clampValue(std::isfinite(value) ? value : fallback, low, high);
    if (!std::isfinite(value) || value < low || value > high) { warn(name, value, used); }
    return used;
}

// [Chainwing Xin2] 看的是两话题共同发布成功的代数，使用观察者时钟，不依赖被监督队列的定时器。
struct PublicationMonitor {
    uint32_t last{};
    uint64_t time{};
    bool expired(uint32_t generation, uint64_t now, uint64_t limit) noexcept
    {
        if (!time || last != generation || now < time) {
            last = generation;
            time = now;
        }
        return now - time >= limit;
    }
};

} // namespace rsls
