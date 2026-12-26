// [Chainwing Xin2] 控制配置｜集中定义架构标识、默认模式与速率关系，供控制和调度代码共用。
#pragma once

#include "../Platform.hpp"
#include <cstdint>

namespace rsls::profiles {

enum class Architecture : uint8_t { Central = 1, Distributed = 2 };
// Resolve the signed PX4 parameter before converting to the byte-sized enum.
// In particular, 257 must never alias the centralized controller.
inline constexpr Architecture DefaultArchitecture = Architecture::Distributed;
struct ModeSelection {
    Architecture mode;
    bool fallback;
};
constexpr ModeSelection selectArchitecture(int32_t raw) noexcept
{
    return raw == 1 ? ModeSelection{Architecture::Central, false} :
           raw == 2 ? ModeSelection{Architecture::Distributed, false} :
                      ModeSelection{DefaultArchitecture, true};
}

inline constexpr unsigned BoardCount = 5;
inline constexpr unsigned ActuatorCount = 16;
inline constexpr float FastStep = .003f;
inline constexpr float SlowStep = .015f;
inline constexpr unsigned ratio(Architecture mode) { return mode == Architecture::Central ? 5u : 2u; }
inline constexpr unsigned slowUs(Architecture mode) { return 3000u * ratio(mode); }
inline constexpr float slowStep(Architecture mode) { return mode == Architecture::Central ? SlowStep : .006f; }
inline constexpr float MaxBankDeg = 65.f;
inline constexpr float ServoLimit = 20.f;
inline constexpr float ServoStep = .6f;
inline constexpr float AirDensity = 1.205f;
inline constexpr float Gravity = 9.80665f;

inline constexpr rsls::Array<unsigned, 5> WireToMeasurement{2, 1, 0, 3, 4};
inline constexpr rsls::Array<unsigned, 10> Servo{0, 4, 5, 7, 8, 1, 10, 11, 13, 14};
inline constexpr rsls::Array<unsigned, 6> Motor{2, 6, 9, 3, 12, 15};
inline constexpr rsls::Array<rsls::Array<unsigned, 2>, BoardCount> BoardServo{{
    {0, 1}, {4, 5}, {7, 8}, {10, 11}, {13, 14}
}};
inline constexpr rsls::Array<rsls::Array<int, 2>, ActuatorCount> ServoSign{{
    {-1,1}, {1,1}, {0,0}, {0,0}, {-1,1}, {-1,1}, {0,0}, {-1,1},
    {-1,1}, {0,0}, {1,1}, {1,1}, {0,0}, {1,1}, {1,1}, {0,0}
}};
inline constexpr rsls::Array<unsigned, 5> StateCount{7, 5, 5, 5, 5};
inline constexpr rsls::Array<unsigned, 5> StateOffset{0, 6, 11, 16, 21};

constexpr unsigned observationColumn(unsigned board, unsigned local) noexcept
{
    return board == 0 && local == 6 ? 26 : StateOffset[board] + local;
}

} // namespace rsls::profiles
