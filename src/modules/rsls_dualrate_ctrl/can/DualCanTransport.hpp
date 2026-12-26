// [Chainwing Xin2] 传输接口｜封装两路 CAN 通道的收发，向控制模块提供统一的链路入口。
#pragma once

#include "FullSpanCan.hpp"
#include "ICanTransport.hpp"

namespace rsls::can {

class DualCanTransport
{
public:
    explicit DualCanTransport(ICanTransport &transport) noexcept : transport_(transport) {}

    unsigned routes(const FdFrame &, int mode, unsigned activeLane) const noexcept
    {
        // A complete C0 pair travels on the same lane. No separate power frames.
        return mode==0 ? 3u : 1u << (activeLane & 1u);
    }

    bool send(unsigned lane, const FdFrame &frame) noexcept { return transport_.send(lane, frame); }

private:
    ICanTransport &transport_;
};

} // namespace rsls::can
