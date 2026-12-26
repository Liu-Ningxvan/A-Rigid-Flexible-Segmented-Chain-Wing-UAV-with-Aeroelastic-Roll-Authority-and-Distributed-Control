#pragma once

#include <array>
#include <cstddef>

namespace xin0 {

// V (m/s), alpha, beta and local flap (radians), fastest axis last.
struct AeroAxis {
    const double *knots{};
    std::size_t size{};
};

struct AeroCell {
    std::array<double, 6> coefficient{};
    std::array<double, 6> slipstream{};
    double stallScale{1.};
};

struct AeroGrid {
    std::array<AeroAxis, 4> axes{};
    const AeroCell *cells{};
    std::size_t count{};

    static constexpr std::size_t Zones = 10;
    bool valid() const noexcept;
    AeroCell query(std::size_t zone, const std::array<double, 4> &point) const;
};

} // namespace xin0
