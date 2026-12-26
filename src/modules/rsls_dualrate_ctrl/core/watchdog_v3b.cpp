// [Chainwing Xin2] 核心控制律｜依据缺帧、对端告警和恢复时长更新看门狗状态及控制权重。
#include "rsls_core.hpp"

namespace rsls
{
namespace
{
void increment(std::uint32_t &count) noexcept
{
	if (count < UINT32_MAX) { ++count; }
}
} // namespace

void WatchdogV3b::reset() noexcept
{
	state_ = WatchdogState::Normal;
	alpha_ = 1;
	tripAlpha_ = 1;
	misses_ = 0;
	goodTicks_ = 0;
	lastUs_ = missUs_ = goodUs_ = failUs_ = 0;
	localFlag_ = false;
}

void WatchdogV3b::update(bool complete, bool peerAlert, bool transportExpired, std::uint64_t nowUs) noexcept
{
	// The legacy trip parameter counts 15 ms units. Recovery needs uninterrupted good samples.
	const uint64_t dt = lastUs_ && nowUs > lastUs_ ? nowUs-lastUs_ : params_.periodUs;
	lastUs_ = nowUs;
	if (dt > 2u * params_.periodUs) { goodUs_ = 0; goodTicks_ = 0; }
	if (complete) { misses_ = 0; missUs_ = 0; }
	else { increment(misses_); missUs_ += dt; }

	localFlag_ = params_.enabled && missUs_ >= 15000u * maxValue(std::uint32_t(1), params_.trip);
	const bool remoteFlag = params_.partial && peerAlert;
	const bool trip = params_.enabled && (localFlag_ || remoteFlag || transportExpired);
	const Real epsilon = maxValue(Real(1e-12), 4 * (sizeof(Real) == sizeof(float) ? Real(FLT_EPSILON) : Real(DBL_EPSILON)));

	if (trip && state_ != WatchdogState::Failsafe) {
		state_ = WatchdogState::Failsafe;
		tripAlpha_ = alpha_;
		goodTicks_ = 0;
		failUs_ = goodUs_ = 0;

	} else if (state_ == WatchdogState::Failsafe) {
		failUs_ += dt;
		alpha_ = maxValue(Real(0), alpha_ - Real(dt) / maxValue(Real(1), params_.fadeMs * Real(1000)));

		if (alpha_ < epsilon) { alpha_ = 0; }

		if (complete && !remoteFlag && !transportExpired) { increment(goodTicks_); goodUs_ += minValue(dt, uint64_t(params_.periodUs * 2u)); }
		else { goodTicks_ = 0; goodUs_ = 0; }

		if (params_.recoveryEnabled && goodUs_ >= uint64_t(roundValue(params_.recoverySeconds * Real(1000000))) && alpha_ == 0) {
			state_ = WatchdogState::Recovery;
		}

	} else if (state_ == WatchdogState::Recovery) {
		alpha_ = minValue(Real(1), alpha_ + Real(dt) / maxValue(Real(1), params_.recoveryFadeMs * Real(1000)));

		if (alpha_ >= Real(1) - epsilon) {
			alpha_ = 1;
			state_ = WatchdogState::Normal;
			goodTicks_ = 0;
		}
	}
}

Real WatchdogV3b::wingGlideMix(unsigned phase) const noexcept
{
	if (state_ != WatchdogState::Failsafe) { return 0; }

	const Real elapsed = Real(failUs_) * Real(1.e-6) + Real(phase) * fastPeriod;
	const Real u = clampValue((elapsed - maxValue(Real(0), params_.throttleHoldSeconds)) / Real(3), Real(0), Real(1));
	return u * u * (3 - 2 * u);
}
} // namespace rsls
