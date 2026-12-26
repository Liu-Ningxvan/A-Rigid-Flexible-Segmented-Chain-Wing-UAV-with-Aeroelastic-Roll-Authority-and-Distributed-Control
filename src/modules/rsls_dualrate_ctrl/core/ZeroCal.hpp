// [Chainwing Xin2] 校零核心｜定义静态校零数据与判据，供多板校零流程和主机测试共用。
#pragma once

#include "Platform.hpp"

namespace rsls
{
namespace zerocal
{
constexpr float Pi = 3.14159265358979323846f;
constexpr float TiltLimit = 15.f * (Pi / 180.f);
constexpr float TiltRoundoff = 1e-6f;
constexpr std::uint8_t AllBoards = 0x1f;
constexpr std::uint64_t ReleaseTime = 200000;
constexpr std::uint64_t TriggerTime = 300000;
constexpr std::uint64_t SampleTime = 1000000;
constexpr std::uint64_t SampleTimeoutUs = 3000000;
constexpr std::uint64_t SaveTimeoutUs = 5000000;
constexpr std::uint64_t MaxSampleGap = 45000;

struct Angles {
	float roll{};
	float pitch{};
	float yaw{};
};

inline bool finite(Angles angles) noexcept
{
	return std::isfinite(angles.roll) && std::isfinite(angles.pitch) && std::isfinite(angles.yaw);
}

inline bool validOffsets(Angles angles) noexcept
{
	return finite(angles) && std::fabs(angles.roll) <= TiltLimit + TiltRoundoff
	       && std::fabs(angles.pitch) <= TiltLimit + TiltRoundoff && std::fabs(angles.yaw) <= Pi;
}

inline Angles offsetCorrected(Angles angles, Angles offsets) noexcept
{
	return {angles.roll - offsets.roll, angles.pitch - offsets.pitch,
		remainderValue(angles.yaw - offsets.yaw, 2.f * Pi)};
}

enum class Switch : std::uint8_t { Unknown, Low, High };

class PwmSwitch
{
public:
	Switch update(bool valid, int pwm, int target, int tolerance) noexcept
	{
		if (!valid || pwm <= 0 || target <= 0 || tolerance < 0) {
			_state = Switch::Unknown;
			return _state;
		}

		const auto distance = static_cast<std::int64_t>(pwm) - target;
		const auto threshold = static_cast<std::int64_t>(tolerance) + (_state == Switch::High ? Hysteresis : 0);
		_state = distance >= -threshold && distance <= threshold ? Switch::High : Switch::Low;
		return _state;
	}

	void reset() noexcept { _state = Switch::Unknown; }

private:
	static constexpr int Hysteresis = 25;
	Switch _state{Switch::Unknown};
};

enum class State : std::uint8_t { BootWaitZero, IdleNormal, Calibrating, Saving, DoneWaitZero };
enum class Failure : std::uint8_t {
	None, Unsafe, Moved, BoardOffline, OutOfRange, SampleTimeout, SaveFailed, SaveTimeout, Cancelled
};

class Coordinator
{
public:
	struct Input {
		std::uint64_t now{};
		bool enabled{};
		bool armed{};
		Switch position{Switch::Unknown};
		std::uint8_t onlineMask{};
		std::uint8_t disarmedMask{};
		std::uint8_t staticMask{};
		std::uint8_t stagedMask{}; // Only acknowledgements for sequence() count.
		std::uint8_t savedMask{};
		Failure remoteFailure{Failure::None};
	};

	void reset() noexcept
	{
		_state = State::BootWaitZero;
		_failure = Failure::None;
		_releaseRequired = false;
		_debouncing = false;
	}

	void update(const Input &in) noexcept
	{
		if (!in.enabled && _state != State::Saving) {
			reset();
			return;
		}

		switch (_state) {
		case State::BootWaitZero:
		case State::DoneWaitZero:
			if (lowReady(in)) {
				_state = State::IdleNormal;
				_releaseRequired = false;
				_debouncing = false;
			}

			return;

		case State::IdleNormal:
			if (_releaseRequired) {
				if (lowReady(in)) {
					_releaseRequired = false;
					_debouncing = false;
				}

			} else if (in.position != Switch::High) {
				_debouncing = false;
				_releaseRequired = in.position == Switch::Unknown;

			} else if (readinessFailure(in) != Failure::None) {
				// An unsafe switch edge cannot be replayed after conditions recover.
				_releaseRequired = true;
				_debouncing = false;

			} else if (held(in.now, TriggerTime)) {
				++_sequence;
				_phaseStart = in.now;
				_state = State::Calibrating;
				_failure = Failure::None;
				_debouncing = false;
			}

			return;

		case State::Calibrating: {
			const Failure safety = readinessFailure(in);

			if (safety != Failure::None) {
				finish(safety);

			} else if (in.remoteFailure != Failure::None) {
				finish(in.remoteFailure);

			} else if (in.position != Switch::High) {
				finish(Failure::Cancelled);

			} else if (in.now < _phaseStart || in.now - _phaseStart > SampleTimeoutUs) {
				finish(Failure::SampleTimeout);

			} else if (in.now - _phaseStart >= SampleTime && all(in.stagedMask)) {
				_phaseStart = in.now;
				_state = State::Saving;

			} else if (in.now - _phaseStart == SampleTimeoutUs) {
				finish(Failure::SampleTimeout);
			}

			return;
		}

		case State::Saving:
			if (in.armed || (in.onlineMask & ~in.disarmedMask & AllBoards)) {
				finish(Failure::Unsafe);

			} else if (in.remoteFailure != Failure::None) {
				finish(in.remoteFailure);

			} else if (in.now < _phaseStart || in.now - _phaseStart > SaveTimeoutUs) {
				finish(Failure::SaveTimeout);

			} else if (all(in.savedMask)) {
				finish(Failure::None);

			} else if (in.now - _phaseStart == SaveTimeoutUs) {
				finish(Failure::SaveTimeout);
			}

			return;
		}
	}

	State state() const noexcept { return _state; }
	std::uint8_t sequence() const noexcept { return _sequence; }
	Failure failure() const noexcept { return _failure; }
	bool succeeded() const noexcept { return _state == State::DoneWaitZero && _failure == Failure::None; }

private:
	static bool all(std::uint8_t mask) noexcept { return (mask & AllBoards) == AllBoards; }

	static Failure readinessFailure(const Input &in) noexcept
	{
		if (in.armed) { return Failure::Unsafe; }
		if (!all(in.onlineMask)) { return Failure::BoardOffline; }
		if (!all(in.disarmedMask)) { return Failure::Unsafe; }
		if (!all(in.staticMask)) { return Failure::Moved; }
		return Failure::None;
	}

	bool lowReady(const Input &in) noexcept
	{
		if (in.armed || in.position != Switch::Low) {
			_debouncing = false;
			return false;
		}

		return held(in.now, ReleaseTime);
	}

	bool held(std::uint64_t now, std::uint64_t period) noexcept
	{
		if (!_debouncing || now < _debounceStart) {
			_debounceStart = now;
			_debouncing = true;
		}

		return now - _debounceStart >= period;
	}

	void finish(Failure failure) noexcept
	{
		_state = State::DoneWaitZero;
		_failure = failure;
		_debouncing = false;
	}

	std::uint64_t _phaseStart{};
	std::uint64_t _debounceStart{};
	std::uint8_t _sequence{};
	State _state{State::BootWaitZero};
	Failure _failure{Failure::None};
	bool _releaseRequired{};
	bool _debouncing{};
};

enum class SampleState : std::uint8_t { Idle, Collecting, Ready, Failed };

class Sampler
{
public:
	void reset() noexcept { *this = {}; }

	void begin(std::uint8_t sequence) noexcept
	{
		if (_state == SampleState::Idle || _sequence != sequence) {
			reset();
			_sequence = sequence;
			_state = SampleState::Collecting;
		}
	}

	SampleState sample(std::uint64_t now, Angles local, Angles center) noexcept
	{
		if (_state != SampleState::Collecting) { return _state; }
		if (!finite(local) || !finite(center)) { return reject(Failure::OutOfRange); }

		if (_count != 0) {
			if (now < _last || now - _last > MaxSampleGap) { return reject(Failure::SampleTimeout); }
			if (now == _last) { return _state; }

		} else {
			_first = now;
		}

		_last = now;
		const double yaw = static_cast<double>(local.yaw) - static_cast<double>(center.yaw);
		_roll += static_cast<double>(local.roll) - static_cast<double>(center.roll);
		_pitch += static_cast<double>(local.pitch) - static_cast<double>(center.pitch);
		_sine += std::sin(yaw);
		_cosine += std::cos(yaw);
		++_count;

		if (now - _first >= SampleTime && _count >= MinimumSamples) {
			const double minimumResultant = 1e-6 * _count;

			// [Chainwing Xin2] 圆均值仅供诊断，近零合向量标记为未知，不能否决滚俯校零。
			_yawMean = _sine * _sine + _cosine * _cosine <= minimumResultant * minimumResultant ?
				   NAN : static_cast<float>(std::atan2(_sine, _cosine));
			const Angles candidate{static_cast<float>(_roll / _count), static_cast<float>(_pitch / _count), 0.f};

			if (!validOffsets(candidate)) { return reject(Failure::OutOfRange); }

			_offsets = {clampValue(candidate.roll, -TiltLimit, TiltLimit),
				    clampValue(candidate.pitch, -TiltLimit, TiltLimit), 0.f};
			_state = SampleState::Ready;
		}

		return _state;
	}

	float yawMean() const noexcept { return _yawMean; }
	Angles offsets() const noexcept { return _offsets; }
	SampleState state() const noexcept { return _state; }
	std::uint8_t sequence() const noexcept { return _sequence; }
	Failure failure() const noexcept { return _failure; }

private:
	SampleState reject(Failure failure) noexcept
	{
		_failure = failure;
		_state = SampleState::Failed;
		return _state;
	}

	static constexpr unsigned MinimumSamples = 60;
	std::uint64_t _first{};
	std::uint64_t _last{};
	double _roll{};
	double _pitch{};
	double _sine{};
	double _cosine{};
	float _yawMean{NAN};
	unsigned _count{};
	Angles _offsets{};
	std::uint8_t _sequence{};
	SampleState _state{SampleState::Idle};
	Failure _failure{Failure::None};
};
} // namespace zerocal
} // namespace rsls
