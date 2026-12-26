// [Chainwing Xin2] 核心控制律｜定义双速率计算的参数、内部状态和输入输出，隔离 PX4 调度细节。
#pragma once

#include "ControlUtils.hpp"
#include "FlightLogic.hpp"
#include "TakeoffIntegralGate.hpp"
#include <cstdint>

namespace rsls
{
template<std::size_t Size> using Vec = Array<Real, Size>;

using Rotation = Array<Vec<3>, 3>;
using Actuators = Vec<16>;
inline Rotation rotation(Real roll, Real pitch, Real yaw) noexcept
{
	const Real sr = std::sin(roll), cr = std::cos(roll);
	const Real sp = std::sin(pitch), cp = std::cos(pitch);
	const Real sy = std::sin(yaw), cy = std::cos(yaw);
	return {{{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
		 {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
		 {-sp, cp * sr, cp * cr}}};
}

inline Vec<3> bodyRates(Real roll, Real pitch, const Vec<3> &eulerRates) noexcept
{
	const Real sr = std::sin(roll), cr = std::cos(roll);
	return {eulerRates[0] - std::sin(pitch) * eulerRates[2],
		cr * eulerRates[1] + sr * std::cos(pitch) * eulerRates[2],
		-sr * eulerRates[1] + cr * std::cos(pitch) * eulerRates[2]};
}

inline Vec<3> euler(const Rotation &value) noexcept
{
	return {std::atan2(value[2][1], value[2][2]),
		-std::asin(clampValue(value[2][0], Real(-1), Real(1))),
		std::atan2(value[1][0], value[0][0])};
}

struct Sensor {
	Rotation attitude{rotation(0, 0, 0)};
	Vec<3> gyro{};
	Vec<3> velocity{};
};

enum class Mode : std::uint8_t { Manual, Acro, Stabilized };


struct Reference {
    Rotation attitude{rotation(0, 0, 0)};
    Vec<3> gyro{};
    Vec<3> velocity{Real(15), 0, 0};
    Mode mode{Mode::Manual};
    TakeoffPhase takeoffPhase{TakeoffPhase::Disabled};
};

struct Pilot {
    Mode mode{Mode::Manual};
    TakeoffPhase takeoffPhase{TakeoffPhase::Disabled};
    Real roll{}, pitch{}, yaw{};
    Real speed{15};
    Real runwayPitch{}, runwayWeight{};
    bool armed{}, ground{};
};

class RefGenerator {
public:
    Reference update(const Pilot &pilot, const Sensor &sensor, const FlightTuning &cfg) noexcept;
    void reset() noexcept { *this = {}; }

private:
    Real roll_{}, pitch_{}, rollRate_{}, pitchRate_{};
    bool initialized_{};
    Mode previous_{Mode::Manual};
};

enum class WatchdogState : std::uint8_t { Normal, Failsafe, Recovery };

struct WatchdogParams {
	bool enabled{true};
	bool partial{true};
	std::uint32_t trip{4};
	Real fadeMs{75};
	bool recoveryEnabled{true};
	Real recoverySeconds{3};
	Real recoveryFadeMs{225};
	Real sasC0{Real(1.5)};
	Real sasWing{Real(1.5)};
	Real c0Roll{10};
	Real c0Pitch{10};
	Real c0Limit{8};
	Real wingRoll{};
	Real wingPitch{4};
	Real wingLimit{3};
	Real throttleHoldSeconds{4};
	// Negative selects each wing motor's archived nominal trim as the bench default.
	Real glideThrottle{-1};
	std::uint32_t periodUs{15000};
};

class WatchdogV3b
{
public:
	explicit WatchdogV3b(WatchdogParams params = {}) noexcept : params_(params) {}
	void reset() noexcept;
	void update(bool complete, bool peerAlert, bool transportExpired = false, std::uint64_t nowUs = 0) noexcept;
	Real wingGlideMix(unsigned phase) const noexcept;

	WatchdogState state() const noexcept { return state_; }
	Real alpha() const noexcept { return alpha_; }
	Real tripAlpha() const noexcept { return tripAlpha_; }
	std::uint32_t misses() const noexcept { return misses_; }
	std::uint32_t goodTicks() const noexcept { return goodTicks_; }
	bool localFlag() const noexcept { return localFlag_; }
	const WatchdogParams &params() const noexcept { return params_; }

private:
	WatchdogParams params_;
	WatchdogState state_{WatchdogState::Normal};
	Real alpha_{1};
	Real tripAlpha_{1};
	std::uint32_t misses_{};
	std::uint32_t goodTicks_{};
	std::uint64_t lastUs_{}, missUs_{}, goodUs_{}, failUs_{};
	bool localFlag_{};
};


Real trimActuator(unsigned port) noexcept;
Real trimPitch() noexcept;
Real localFeedback(unsigned board, unsigned port, const Vec<3> &gyro, const Vec<3> &desired) noexcept;

} // namespace rsls
