// [Chainwing Xin2] 链路监测｜根据各对端的接收记录判断通信状态，供控制器识别失联。
#pragma once

#include "Reassembly.hpp"

namespace rsls::can {

constexpr uint64_t PeerDeadlineUs = 24000;

inline bool fresh(uint64_t now, uint64_t then, uint64_t limit = PeerDeadlineUs) noexcept
{
    return then != 0 && now >= then && now - then <= limit;
}

inline bool controlled(Nav mode) noexcept { return mode == Nav::Stabilized; }

class PeerLinkMonitor {
public:
    void update(const Snapshot &s, unsigned own, uint64_t now) noexcept
    {
        mask_ = uint8_t(1u << own);
        alert_ = false;
        for (unsigned b = 0; b < BoardCount; ++b) {
            if (b == own || !fresh(now, s.latest[b].time)) { continue; }
            mask_ |= uint8_t(1u << b);
            alert_ |= s.latest[b].value.flags.failsafe;
        }
    }

    bool ready() const noexcept { return mask_ == 31; }
    uint8_t mask() const noexcept { return mask_; }
    bool alert() const noexcept { return alert_; }

private:
    uint8_t mask_{};
    bool alert_{};
};

} // namespace rsls::can
