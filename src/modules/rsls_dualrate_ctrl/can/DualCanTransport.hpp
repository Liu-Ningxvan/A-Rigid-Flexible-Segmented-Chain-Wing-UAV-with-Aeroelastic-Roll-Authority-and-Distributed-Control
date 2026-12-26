// [Chainwing Xin2] 传输接口｜封装两路 CAN 通道的收发，向控制模块提供统一的链路入口。
#pragma once

#include "FullSpanCan.hpp"
#include "ICanTransport.hpp"

namespace rsls::can {

// [Chainwing Xin2] 只用完成重组且序号推进的对端记录。冷启需连续副路证据，不能把本机回环当对端。
class LaneSelector {
public:
    bool backup(uint64_t now, uint64_t primary, uint64_t alternate) noexcept
    {
        if (!started_ || now < start_) { started_ = true; start_ = now; last_ = 0; count_ = 0; }
        if (primary) { return now >= primary && now - primary >= 30000u; }
        if (!alternate || now < alternate || now - alternate >= 30000u) { count_ = 0; return false; }
        if (alternate != last_) {
            if (alternate < last_ || alternate - last_ >= 30000u) { count_ = 0; }
            last_ = alternate;
            if (count_ < 3) { ++count_; }
        }
        return now - start_ >= 100000u && count_ >= 3;
    }
private:
    uint64_t start_{}, last_{};
    uint8_t count_{};
    bool started_{};
};

// [Chainwing Xin2] 批次统一路由，电源记录与同批次控制帧共路。
class DualCanTransport
{
public:
    explicit DualCanTransport(ICanTransport &transport) noexcept : transport_(transport) {}

    static unsigned routes(const FdFrame &, int mode, unsigned activeLane) noexcept
    {
        // A complete C0 pair travels on the same lane. No separate power frames.
        return mode==0 ? 3u : 1u << (activeLane & 1u);
    }

    bool send(unsigned lane, const FdFrame &frame) noexcept { return transport_.send(lane, frame); }

private:
    ICanTransport &transport_;
};

} // namespace rsls::can
