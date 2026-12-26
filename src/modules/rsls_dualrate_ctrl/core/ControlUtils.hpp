// [Chainwing Xin2] 核心控制律｜提供控制计算共用的数值工具，统一各飞行逻辑模块的数据处理。
#pragma once

#include "Platform.hpp"
#include "data_profiles/RslsCommonConfig.hpp"

namespace rsls {
#ifdef RSLS_DOUBLE
using Real = double;
#else
using Real = float;
#endif

constexpr Real pi = Real(3.1415926535897932384626433832795);
constexpr Real fastPeriod = Real(profiles::FastStep);

constexpr Real radians(Real degrees) noexcept { return degrees * pi / Real(180); }

inline Real stickFraction(Real stick) noexcept
{
    return std::isfinite(stick) ? clampValue((stick + Real(1))*Real(.5), Real(0), Real(1)) : Real(0);
}

inline Real effectiveThrottle(Real stick, Real maximum) noexcept
{
    if (!std::isfinite(stick) || !std::isfinite(maximum)) { return Real(0); }
    return clampValue(stick, Real(0), Real(1)) * clampValue(maximum, Real(0), Real(1));
}
} // namespace rsls
