// [Chainwing Xin2] 跟随预检与解锁沿。仅核准发给 Commander 的普通请求，不代替 Commander。
#pragma once
#include "Platform.hpp"
namespace rsls {

struct FollowerGuard {
    enum Reason : uint32_t {
        Scope = 1, Sensors = 2, Locked = 4, Master = 8, Reference = 16,
        Architecture = 32, Watchdog = 64, Inhibit = 128, DisarmEdge = 256, Local = 512,
        MasterVeto = 1024
    };
    struct Input {
        bool enabled, sensors, locked, master, reference, architecture, normal, local, masterVeto;
        bool newMaster, masterArmed, referenceArmed, armed;
    };
    bool seenDisarmed{}, inhibit{}, wasArmed{};

    static constexpr bool applies(int32_t airframe, int32_t board)
    {
        return airframe == 40099 && board >= 1 && board <= 4;
    }

    uint32_t check(const Input &i)
    {
        uint32_t deny{};
        const auto reject = [&deny](bool condition, Reason reason) { if (condition) { deny |= reason; } };
        reject(!i.enabled, Scope);
        reject(!i.sensors, Sensors);
        reject(i.locked, Locked);
        reject(!i.master, Master);
        reject(!i.reference, Reference);
        reject(!i.architecture, Architecture);
        reject(!i.normal, Watchdog);
        reject(!i.local, Local);
        reject(i.masterVeto, MasterVeto);

        // [Chainwing Xin2] 失联不伪造 C0 上锁；本地上锁、拒绝或硬锁后不得跟随旧高电平重启。
        // 心跳和参考在不同帧上到达。等待成对的上锁证据，允许两帧解锁沿短时错开。
        if (i.locked || (wasArmed && !i.armed) || (!i.armed && deny)) {
            inhibit = true;
            seenDisarmed = false;
        }
        if (!deny && i.newMaster && !i.masterArmed && !i.referenceArmed && !i.armed) {
            inhibit = false;
            seenDisarmed = true;
        }
        wasArmed = i.armed;
        reject(inhibit, Inhibit);
        reject(!seenDisarmed, DisarmEdge);
        return deny;
    }
};
} // namespace rsls
