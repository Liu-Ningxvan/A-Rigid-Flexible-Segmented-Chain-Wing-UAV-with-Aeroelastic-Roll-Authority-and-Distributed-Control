#pragma once

#include <array>

namespace xin0 {

inline constexpr std::array<const char *, 5> BoardNames{"c0", "f1", "f2", "r1", "r2"};
// Xin2 Gazebo/PX4 per-board Double_V payload order, zero based.
inline constexpr std::array<std::array<int, 4>, 5> BoardPorts{{
    {0, 1, 2, 3}, {4, 5, 6, -1}, {7, 8, 9, -1},
    {10, 11, 12, -1}, {13, 14, 15, -1}
}};
inline constexpr int BoardPacketSize = 5;

} // namespace xin0
