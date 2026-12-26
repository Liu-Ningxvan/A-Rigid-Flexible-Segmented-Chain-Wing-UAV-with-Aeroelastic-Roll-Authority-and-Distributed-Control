// [Chainwing Xin2] 核心控制律｜声明积分门控的状态、判据与输出，连接飞行逻辑与诊断发布。
#pragma once

#include <cmath>
#include <cstdint>

namespace rsls
{
// Xin2 takeoff and landing phases, independent of the selected slow loop.
enum class TakeoffPhase : std::uint8_t { Disabled, GroundRoll, RotateClimb, Active, Hold };

class TakeoffIntegralGate
{
public:
	enum class State : std::uint8_t { Disabled, Disarmed, PreTakeoffZero, AirborneActive, LandingHold, RotateClimb };
	enum Reason : std::uint8_t { LowAirspeed = 1, LowThrottle = 2 };

	struct Parameters {
		bool enabled{};
		float altitude{3.f};
		float takeoffAirspeed{14.8f};
		float holdSeconds{0.3f};
		float landingAirspeed{10.f};
		bool staged{};
		float rotateAirspeed{14.f};
		float groundAirspeed{13.5f};
		float landingDebounce{.45f};
		float landingRollRad{0.26179939f}; // 15 degrees
	};

	struct Input {
		std::uint64_t now{};
		std::uint64_t barometerSample{};
		std::uint32_t barometerDevice{};
		std::uint8_t barometerCalibration{};
		float altitude{};
		float airspeed{};
		float throttle{};
		float centerPitchRad{NAN};
		bool barometerValid{};
		bool pitotValid{};
		bool throttleValid{};
		bool armed{};
		bool stabilized{};
		bool manual{};
		bool landed{};
		bool landedValid{};
		float centerRollRad{NAN};
		bool groundLock{};
		bool pitotStuck{};
	};

	void configure(const Parameters &parameters) noexcept;
	void update(const Input &input) noexcept;
    // [Chainwing Xin2] 软件地面锁不能把 Active 或无有效着陆证据的空中阶段拉回地面。
    bool softwareLockAllowed(const Input &i) const noexcept
    {
        if (!i.armed || phase() == TakeoffPhase::GroundRoll) { return true; }
        return phase() != TakeoffPhase::Active && i.landedValid && i.landed &&
               i.pitotValid && !i.pitotStuck && i.airspeed < _parameters.groundAirspeed &&
               _barometerValid && _relativeAltitude < .3f;
    }
    // [Chainwing Xin2] 只冻结积分器，阶段、复飞沿和地面输出判据始终更新。
    bool holdIntegral(bool strategy, bool pending) const noexcept
    {
        return strategy && (phase() == TakeoffPhase::Hold || pending);
    }
    State takeSlowState() noexcept;
	bool groundOutput(const Input &input, bool armed) const noexcept;

	bool enabled() const noexcept { return _parameters.enabled; }
	State state() const noexcept { return _state; }
	TakeoffPhase phase() const noexcept;
	std::uint8_t landingReason() const noexcept { return _landingReason; }
	std::uint16_t resumeCount() const noexcept { return _resumeCount; }
	std::uint64_t lastResumeTimestamp() const noexcept { return _lastResumeTimestamp; }
	float groundAltitude() const noexcept { return _groundAltitude; }
	float relativeAltitude() const noexcept { return _relativeAltitude; }
	float debounceSeconds() const noexcept { return _debounceSeconds; }
	float runwayPitchRad() const noexcept { return _runwayPitch; }
	float runwayPitchWeight() const noexcept;
	bool barometerValid() const noexcept { return _barometerValid; }

private:
	void trackGround(const Input &input) noexcept;
	void resetQualification() noexcept;
	bool qualified(const Input &input, bool ready, bool continuous, std::uint64_t duration) noexcept;
	void resume(const Input &input) noexcept;
	void stageTakeoff(const Input &input) noexcept;
	void updateRunwayPitch(const Input &input, float dt) noexcept;

	static constexpr float invalid() noexcept { return NAN; }
	Parameters _parameters{};
	State _state{State::Disabled};
	float _groundAltitude{invalid()};
	float _relativeAltitude{invalid()};
	float _debounceSeconds{};
	float _runwayPitch{0.0f}; // The formal runway's parked pitch.
	float _flightPitchProgress{};
	std::uint64_t _lastGroundSample{};
	std::uint64_t _qualificationSince{};
	std::uint64_t _lastUpdate{};
	std::uint64_t _lastResumeTimestamp{};
	std::uint64_t _holdMicros{500000};
	std::uint64_t _landingMicros{450000};
	std::uint32_t _groundDevice{};
	std::uint16_t _resumeCount{};
	std::uint8_t _groundCalibration{};
	std::uint8_t _landingReason{};
	bool _barometerValid{};
	bool _qualifying{};
	bool _resumePending{};
	bool _armed{};
	bool _liftConfirmed{};
};
} // namespace rsls
