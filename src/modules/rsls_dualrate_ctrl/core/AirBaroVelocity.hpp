// [Chainwing Xin2] 观测处理｜由空速、气压和姿态形成机体系速度及有效位，供控制核心选用。
#pragma once

#include "rsls_core.hpp"

namespace rsls
{
class AirBaroVelocity
{
public:
	enum : std::uint8_t { Forward = 1u << 0, DownBody = 1u << 2 };
	struct Observation {
		Vec<3> velocity{};
		std::uint8_t mask{};
	};

	static bool validAirspeed(Real speed) noexcept
	{
		return std::isfinite(speed) && speed >= Real(8) && speed <= Real(60);
	}

	static Real bodyDown(Real airspeed, Real down, Real pitch, Real downFactor) noexcept
	{
		return (down + airspeed * std::sin(pitch)) / maxValue(Real(.30), downFactor);
	}

	void observeBarometer(std::uint64_t stamp, std::uint32_t device, Real altitude) noexcept
	{
		if (!stamp || !device || !std::isfinite(altitude)) {
			_baroReady = false;
			_baroStamp = 0;
			return;
		}

		if (device == _baroDevice && stamp <= _baroStamp) { return; }

		const Real dh = altitude - _baroAltitude;
		const auto elapsed = device == _baroDevice && stamp > _baroStamp && _baroStamp ?
				     stamp - _baroStamp : 0;
		const Real dt = Real(elapsed) * Real(1.e-6);
		_baroStamp = stamp;
		_baroDevice = device;
		_baroAltitude = altitude;
		_baroReady = elapsed >= 5000 && elapsed <= BaroTimeout &&
			     std::fabs(dh) <= maxValue(Real(1.5), Real(35) * dt);

		if (_baroReady) {
			const Real measuredDown = clampValue(-dh / dt, Real(-15), Real(15));
			_down += (Real(1) - std::exp(-dt / Real(.20))) * (measuredDown - _down);

		} else {
			_down = 0;
		}
	}

	Observation update(std::uint64_t stamp, std::uint64_t now, Real roll, Real pitch, Real pitot,
			   const Vec<3> &reference) noexcept
	{
		const Real referenceU = validAirspeed(reference[0]) ? reference[0] : Real(15);
		const Real referenceW = std::isfinite(reference[2]) ? clampValue(reference[2], Real(-15), Real(15)) : Real(0);
		const bool forwardValid = validAirspeed(pitot);
		const Real targetU = forwardValid ? pitot : referenceU;
		Real targetW = referenceW;
		std::uint8_t mask = forwardValid ? Forward : 0;

		if (forwardValid && _baroReady && now >= _baroStamp && now - _baroStamp <= BaroTimeout &&
		    std::isfinite(roll) && std::isfinite(pitch)) {
			const Real downFactor = std::cos(roll) * std::cos(pitch);
			// Gradually relinquish the vertical measurement near the singular attitude.
			const Real weight = clampValue((downFactor - Real(.30)) / Real(.15), Real(0), Real(1));
			const Real w = clampValue(bodyDown(pitot, _down, pitch, downFactor), Real(-15), Real(15));
			targetW += weight * (w - referenceW);

			if (downFactor >= Real(.45)) { mask |= DownBody; }
		}

		if (!_sampleStamp && stamp) {
			_output = {referenceU, 0, referenceW};
			_sampleStamp = stamp;
		}

		if (stamp > _sampleStamp) {
			const auto elapsed = stamp - _sampleStamp;
			_sampleStamp = stamp;

			if (elapsed <= 50000) {
				const Real dt = Real(elapsed) * Real(1.e-6);
				_output[0] += clampValue(targetU - _output[0], Real(-40) * dt, Real(40) * dt);
				_output[2] += clampValue(targetW - _output[2], Real(-8) * dt, Real(8) * dt);
			}
		}

		// Air-relative sideslip is deliberately unobserved in this configuration.
		return {_output, mask};
	}

private:
	static constexpr std::uint64_t BaroTimeout = 250000;
	std::uint64_t _baroStamp{};
	std::uint64_t _sampleStamp{};
	std::uint32_t _baroDevice{};
	Real _baroAltitude{};
	Real _down{};
	Vec<3> _output{Real(15), 0, 0};
	bool _baroReady{};
};
} // namespace rsls
