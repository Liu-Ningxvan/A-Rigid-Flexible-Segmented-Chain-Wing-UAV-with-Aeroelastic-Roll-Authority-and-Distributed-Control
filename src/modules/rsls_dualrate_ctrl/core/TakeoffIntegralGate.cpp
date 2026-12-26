// [Chainwing Xin2] 核心控制律｜依据起飞、着陆与复飞状态更新积分许可，供控制环决定保持或恢复。
#include "TakeoffIntegralGate.hpp"
#include "rsls_core.hpp"

namespace rsls
{
void TakeoffIntegralGate::configure(const Parameters &parameters) noexcept
{
	*this = {};
	_parameters = parameters;
	_state = parameters.enabled ? State::Disarmed : State::Disabled;
	_holdMicros = static_cast<std::uint64_t>(roundValue(parameters.holdSeconds * 1.e6f));
	_landingMicros = static_cast<std::uint64_t>(roundValue(parameters.landingDebounce * 1.e6f));
}

void TakeoffIntegralGate::trackGround(const Input &input) noexcept
{
	if (!input.barometerValid) { return; }

	const bool sameSource = _groundDevice == input.barometerDevice && _groundCalibration == input.barometerCalibration;

	if (sameSource && input.barometerSample <= _lastGroundSample) { return; }

	if (sameSource && std::isfinite(_groundAltitude) && input.barometerSample - _lastGroundSample <= 250000) {
		const float dt = static_cast<float>(input.barometerSample - _lastGroundSample) * 1.e-6f;
		_groundAltitude += dt / (.25f + dt) * (input.altitude - _groundAltitude);

	} else {
		_groundAltitude = input.altitude;
	}

	_lastGroundSample = input.barometerSample;
	_groundDevice = input.barometerDevice;
	_groundCalibration = input.barometerCalibration;
}

void TakeoffIntegralGate::resetQualification() noexcept
{
	_qualifying = false;
	_debounceSeconds = 0.f;
}

bool TakeoffIntegralGate::qualified(const Input &input, bool ready, bool continuous, std::uint64_t duration) noexcept
{
	if (!ready) {
		resetQualification();
		return false;
	}

	if (!_qualifying || !continuous) {
		_qualificationSince = input.now;
		_qualifying = true;
	}

	// Both qualification and low-speed debounce use physical microseconds, independent of the slow ratio.
	const auto elapsed = input.now - _qualificationSince;
	_debounceSeconds = static_cast<float>(elapsed) * 1.e-6f;
	return elapsed >= duration;
}

bool TakeoffIntegralGate::groundOutput(const Input &input, bool armed) const noexcept
{
	// The RC/software lock has priority in every phase, independently of attitude.
	return input.groundLock || phase() == TakeoffPhase::GroundRoll || !armed ||
	       (phase() == TakeoffPhase::Hold && input.landed && relativeAltitude() < .3f &&
		input.pitotValid && input.airspeed < _parameters.groundAirspeed);
}

void TakeoffIntegralGate::resume(const Input &input) noexcept
{
	_state = State::AirborneActive;
	_landingReason = 0;
	_lastResumeTimestamp = input.now;
	_resumePending = true;

	if (_resumeCount < UINT16_MAX) { ++_resumeCount; }
}

TakeoffIntegralGate::State TakeoffIntegralGate::takeSlowState() noexcept
{
	// Keep eta bit-identical on the first logged ACTIVE sample after a go-around.
	// This request persists until the next slow tick even if the fast tick qualified.
	if (_resumePending) {
		_resumePending = false;
		return State::LandingHold;
	}

	return _state;
}

TakeoffPhase TakeoffIntegralGate::phase() const noexcept
{
	if (!enabled() || !_parameters.staged) { return TakeoffPhase::Disabled; }

	switch (_state) {
	case State::Disarmed:
	case State::PreTakeoffZero: return TakeoffPhase::GroundRoll;
	case State::RotateClimb: return TakeoffPhase::RotateClimb;
	case State::AirborneActive: return TakeoffPhase::Active;
	case State::LandingHold: return TakeoffPhase::Hold;
	case State::Disabled: return TakeoffPhase::Disabled;
	}

	return TakeoffPhase::Disabled;
}

void TakeoffIntegralGate::stageTakeoff(const Input &input) noexcept
{
	if (!input.armed || (input.manual && input.landedValid && input.landed)) {
		_liftConfirmed = false;
		return;
	}

	if (!input.stabilized) { return; }

	const bool airborne = input.landedValid && !input.landed && _barometerValid && _relativeAltitude >= .35f;
	_liftConfirmed |= airborne;
	const bool atRotationSpeed = input.pitotValid && input.airspeed >= _parameters.rotateAirspeed;
	const bool onRunway = input.landedValid && input.landed && _barometerValid && _relativeAltitude < .2f;

	if (_state == State::PreTakeoffZero && (atRotationSpeed || _liftConfirmed)) {
		_state = State::RotateClimb;
		resetQualification();

	} else if (_state == State::RotateClimb && !_liftConfirmed && onRunway &&
		   input.pitotValid && input.airspeed < _parameters.rotateAirspeed) {
		_state = State::PreTakeoffZero;
		resetQualification();

	} else if (_state == State::LandingHold && onRunway &&
		   input.pitotValid && input.airspeed < _parameters.groundAirspeed) {
		_liftConfirmed = false;
		_state = State::PreTakeoffZero;
		_landingReason = 0;
		resetQualification();
	}
}

float TakeoffIntegralGate::runwayPitchWeight() const noexcept
{
	if (phase() == TakeoffPhase::Disabled) { return 0.f; }

	const float u = _flightPitchProgress;
	return 1.f - u * u * (3.f - 2.f * u);
}

void TakeoffIntegralGate::updateRunwayPitch(const Input &input, float dt) noexcept
{
	const bool stopped = !input.pitotValid || input.airspeed < 1.f;

	if (!input.armed) {
		_flightPitchProgress = 0.f;

		if (stopped && input.landedValid && input.landed && std::isfinite(input.centerPitchRad)
		    && std::abs(input.centerPitchRad) < radians(10.f)) {
			_runwayPitch += dt / (0.3f + dt) * (input.centerPitchRad - _runwayPitch);
		}

	} else if (_state == State::PreTakeoffZero && _barometerValid && _relativeAltitude < 0.2f
		   && input.pitotValid && input.airspeed < _parameters.groundAirspeed
		   && input.landedValid && input.landed) {
		_flightPitchProgress = 0.f;

	} else if (_state == State::AirborneActive || _state == State::LandingHold || _flightPitchProgress > 0.f) {
		// Keep the flight bias across in-air mode changes and landing hold.
		_flightPitchProgress = minValue(1.f, _flightPitchProgress + dt / 1.2f);
	}
}

void TakeoffIntegralGate::update(const Input &input) noexcept
{
	if (!enabled()) { return; }

	const bool continuous = _lastUpdate && input.now > _lastUpdate && input.now - _lastUpdate <= 50000;
	const float dt = continuous ? static_cast<float>(input.now - _lastUpdate) * 1.e-6f : 0.f;
	_lastUpdate = input.now;
	const bool armEdge = input.armed && !_armed;
	const bool disarmEdge = !input.armed && _armed;
	_armed = input.armed;

	if (!input.armed) {
		if (disarmEdge) {
			_groundAltitude = invalid();
			_lastGroundSample = 0;
		}

		trackGround(input);
		_state = State::Disarmed;

	} else if (armEdge || (input.manual && input.landedValid && input.landed && !_liftConfirmed)) {
		_state = State::PreTakeoffZero;
	}

	const bool sameSource = _groundDevice == input.barometerDevice && _groundCalibration == input.barometerCalibration;
	_barometerValid = input.barometerValid && sameSource && std::isfinite(_groundAltitude);

	if (armEdge && (!_barometerValid || input.now < _lastGroundSample || input.now - _lastGroundSample > 250000)) {
		_groundAltitude = invalid();
		_barometerValid = false;
	}

	_relativeAltitude = _barometerValid ? input.altitude - _groundAltitude : invalid();

	if (!input.armed || input.manual || armEdge) {
		_landingReason = 0;
		_resumeCount = 0;
		_lastResumeTimestamp = 0;
		_resumePending = false;
		resetQualification();
	}

	if (_parameters.staged) { stageTakeoff(input); }

	const bool takeoffEnergy = input.stabilized && !input.manual && _barometerValid &&
				   _relativeAltitude >= _parameters.altitude &&
				   input.pitotValid && input.airspeed >= _parameters.takeoffAirspeed;
	const bool idleThrottle = input.throttleValid && input.throttle <= .05f;

	if ((!_parameters.staged && _state == State::PreTakeoffZero) || _state == State::RotateClimb) {
		if (qualified(input, takeoffEnergy, continuous, _holdMicros)) {
			_state = State::AirborneActive;
			resetQualification();
		}

	} else {
		const bool speedOk = input.pitotValid && !input.pitotStuck && std::isfinite(input.airspeed)
				     && input.airspeed > 0.f && input.airspeed <= 35.f;
		const bool stickOk = input.throttleValid && std::isfinite(input.throttle)
				     && input.throttle >= 0.f && input.throttle <= 1.f;
		if (_state == State::AirborneActive) {
			const bool approach = speedOk && input.airspeed < _parameters.landingAirspeed &&
					      stickOk && idleThrottle && std::isfinite(input.centerRollRad) &&
					      std::fabs(input.centerRollRad) <= _parameters.landingRollRad;
			if (qualified(input, approach, continuous, _landingMicros)) {
				_state = State::LandingHold;
				_landingReason = LowAirspeed | LowThrottle;
				resetQualification();
			}

		} else if (_state == State::LandingHold) {
			const bool recover = (speedOk && input.airspeed >= _parameters.landingAirspeed + 1.5f) ||
					     (stickOk && input.throttle >= .15f);
			if (qualified(input, !input.groundLock && recover, continuous, 250000)) {
				resume(input);
				resetQualification();
			}
		}
	}
	if (_parameters.staged) { updateRunwayPitch(input, dt); }
}

} // namespace rsls
