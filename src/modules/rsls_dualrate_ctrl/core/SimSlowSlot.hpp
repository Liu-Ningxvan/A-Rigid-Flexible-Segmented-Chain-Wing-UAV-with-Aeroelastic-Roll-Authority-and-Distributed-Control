// [Chainwing Xin2] 仿真桥接｜按架构的速率比识别慢环首个有效采样槽，供 SITL 处理漏采样。
#pragma once

#include "data_profiles/RslsCommonConfig.hpp"

namespace rsls
{
// Keep the slow computation tied to its mode-specific epoch when a Gazebo/PX4
// gyro delivery misses the nominal phase-zero slot. Consume only real samples.
class SimSlowSlot
{
public:
	bool accept(std::uint64_t slot, unsigned &phase, unsigned ratio) noexcept
	{
		if ((ratio != profiles::ratio(profiles::Architecture::Central) &&
		     ratio != profiles::ratio(profiles::Architecture::Distributed)) || slot <= _lastSlot) { return false; }

		const bool firstInEpoch = !_lastSlot || (slot / ratio != _lastSlot / ratio || ratio != _ratio);
		phase = firstInEpoch ? 0u : slot % ratio;
		_ratio = ratio;
		_lastSlot = slot;
		return true;
	}

private:
	std::uint64_t _lastSlot{};
	unsigned _ratio{};
};
}
