// [Chainwing Xin2] 主机测试｜向校零核心输入正常及异常样本，检查静态校准的有效性判据。
#include "ZeroCal.hpp"

#include <cstdlib>
#include <iostream>
#include <limits>
#include <type_traits>

namespace
{
using namespace rsls::zerocal;

static_assert(std::is_trivially_copyable<Angles>::value, "Angles must be a fixed-size value");
static_assert(std::is_trivially_copyable<Coordinator>::value, "Coordinator must not allocate resources");
static_assert(std::is_trivially_copyable<Sampler>::value, "Sampler must not allocate resources");

constexpr float rad(float degrees)
{
	return degrees * (Pi / 180.f);
}

float deg(float radians)
{
	return radians * (180.f / Pi);
}

void require(bool condition, const char *description)
{
	if (!condition) {
		std::cerr << description << '\n';
		std::exit(EXIT_FAILURE);
	}
}

void nearDegrees(float actualRadians, float wantedDegrees, const char *description)
{
	require(std::fabs(deg(actualRadians) - wantedDegrees) < 1e-4f, description);
}

struct Fixture {
	Coordinator coordinator{};
	Coordinator::Input input{};

	Fixture()
	{
		input.now = 1000;
		input.enabled = true;
		input.onlineMask = input.disarmedMask = input.staticMask = AllBoards;
	}

	void update(std::uint64_t elapsed = 0)
	{
		input.now += elapsed;
		coordinator.update(input);
	}

	void release()
	{
		input.position = Switch::Low;
		update();
		update(ReleaseTime);
	}

	void rise()
	{
		input.position = Switch::High;
		update();
		update(TriggerTime);
	}

	void start()
	{
		release();
		rise();
		require(coordinator.state() == State::Calibrating, "a fresh safe switch edge must start sampling");
	}

	void save()
	{
		input.stagedMask = AllBoards;
		update(SampleTime);
		require(coordinator.state() == State::Saving, "five staged boards must start saving after sampling");
	}
};

void pwm()
{
	PwmSwitch sw;
	require(sw.update(true, 1000, 1900, 150) == Switch::Low, "ordinary low PWM");
	require(sw.update(true, 1749, 1900, 150) == Switch::Low, "one us outside the entry window is low");
	require(sw.update(true, 1750, 1900, 150) == Switch::High, "window boundary is high");
	require(sw.update(true, 1725, 1900, 150) == Switch::High, "hysteresis protects a high sample");
	require(sw.update(true, 1724, 1900, 150) == Switch::Low, "one us outside exit window is low");
	require(sw.update(true, 2050, 1900, 150) == Switch::High, "upper window boundary is high");
	require(sw.update(false, 1900, 1900, 150) == Switch::Unknown, "invalid RC cannot count as low or high");
	require(sw.update(true, 2060, 1900, 150) == Switch::Low, "returning link does not inherit hysteresis");
}

void safeDebounce()
{
	Fixture f;
	f.input.position = Switch::High;
	f.update();
	f.update(2 * TriggerTime);
	require(f.coordinator.state() == State::BootWaitZero && f.coordinator.sequence() == 0,
		"initial high must never generate a session");
	f.input.position = Switch::Low;
	f.update();
	f.update(ReleaseTime - 1);
	require(f.coordinator.state() == State::BootWaitZero, "boot-low is not qualified early");
	f.update(1);
	require(f.coordinator.state() == State::IdleNormal, "boot-low is accepted at 200 ms");

	f.input.armed = true;
	f.rise();
	require(f.coordinator.state() == State::IdleNormal && f.coordinator.sequence() == 0,
		"armed high does not start or allocate a session");
	f.input.armed = false;
	f.update(2 * TriggerTime);
	require(f.coordinator.state() == State::IdleNormal && f.coordinator.sequence() == 0,
		"disarming with the same high input must not replay the edge");
	f.release();
	f.input.position = Switch::High;
	f.update();
	f.update(TriggerTime - 1);
	require(f.coordinator.state() == State::IdleNormal, "high debounce cannot activate early");
	f.update(1);
	require(f.coordinator.state() == State::Calibrating && f.coordinator.sequence() == 1,
		"fresh safe high activates at 300 ms");
}

void abortsWithoutCommit()
{
	struct Fault {
		std::uint8_t online;
		std::uint8_t disarmed;
		std::uint8_t still;
		Failure remote;
		Switch position;
		Failure expected;
	};

	const Fault faults[] = {
		{0x1e, AllBoards, AllBoards, Failure::None, Switch::High, Failure::BoardOffline},
		{AllBoards, 0x1e, AllBoards, Failure::None, Switch::High, Failure::Unsafe},
		{AllBoards, AllBoards, 0x1e, Failure::None, Switch::High, Failure::Moved},
		{AllBoards, AllBoards, AllBoards, Failure::OutOfRange, Switch::High, Failure::OutOfRange},
		{AllBoards, AllBoards, AllBoards, Failure::None, Switch::Unknown, Failure::Cancelled},
	};

	for (const auto &fault : faults) {
		Fixture f;
		f.start();
		f.input.onlineMask = fault.online;
		f.input.disarmedMask = fault.disarmed;
		f.input.staticMask = fault.still;
		f.input.remoteFailure = fault.remote;
		f.input.position = fault.position;
		f.input.stagedMask = AllBoards;
		f.update(SampleTime);
		require(f.coordinator.state() == State::DoneWaitZero && !f.coordinator.succeeded()
			&& f.coordinator.failure() == fault.expected,
			"interlock and NACK take priority over committing the staged values");
	}

	Fixture f;
	f.start();
	f.input.stagedMask = 0x0f;
	f.update(SampleTimeoutUs);
	require(f.coordinator.failure() == Failure::SampleTimeout, "missing staged board times out safely");
}

void doubleSaveAndWrap()
{
	Fixture f;
	f.start();
	f.input.stagedMask = AllBoards;
	f.update(SampleTime - 1);
	require(f.coordinator.state() == State::Calibrating, "sample duration is at least one second");
	f.update(1);
	require(f.coordinator.state() == State::Saving, "all staged boards commit at the duration boundary");

	f.input.savedMask = 0x0f;
	f.update(SaveTimeoutUs - 1);
	require(f.coordinator.state() == State::Saving, "four acknowledgements cannot succeed");
	f.input.savedMask = AllBoards;
	f.update(1);
	require(f.coordinator.succeeded(), "five saved boards complete at the timeout boundary");
	f.update(10 * TriggerTime);
	require(f.coordinator.succeeded() && f.coordinator.sequence() == 1,
		"continuous high cannot trigger another session");
	f.release();
	f.rise();
	require(f.coordinator.state() == State::Calibrating && f.coordinator.sequence() == 2,
		"confirmed low followed by a fresh high allows overwrite");
	f.save();
	f.input.savedMask = 0x1e;
	f.update(SaveTimeoutUs);
	require(f.coordinator.failure() == Failure::SaveTimeout, "partial save times out");

	for (unsigned cycle = 0; cycle < 255; ++cycle) {
		f.release();
		f.rise();
		require(f.coordinator.sequence() == static_cast<std::uint8_t>(3 + cycle), "sequence wraps modulo 256");
		f.save();
		f.input.savedMask = AllBoards;
		f.update();
		require(f.coordinator.succeeded(), "every wrapped sequence can complete");
	}

	const auto last = f.coordinator.sequence();
	f.coordinator.reset();
	f.update(TriggerTime);
	require(f.coordinator.sequence() == last && f.coordinator.state() == State::BootWaitZero,
		"configuration reset gates an existing high without resetting the sequence");
}

SampleState feed(Sampler &sampler, float rollDegrees, float pitchDegrees)
{
	SampleState state{};

	for (unsigned i = 0; i <= 67; ++i) {
		const float slope = i % 2 == 0 ? 2.f : -1.f;
		const Angles center{rad(slope), rad(-slope), rad(25.f)};
		const float yaw = rsls::remainderValue(center.yaw + rad(i % 2 == 0 ? 179.75f : -179.75f), 2.f * Pi);
		state = sampler.sample(1000 + 15000 * i, {center.roll + rad(rollDegrees), center.pitch + rad(pitchDegrees), yaw},
				       center);

		if (i == 66) { require(state == SampleState::Collecting, "sampling cannot finish before one second"); }
	}

	return state;
}

void sampleOffsets()
{
	Sampler sampler{};
	sampler.begin(255);
	require(feed(sampler, 3.75f, -4.125f) == SampleState::Ready, "complete static window must stage offsets");
	const auto offsets = sampler.offsets();
	nearDegrees(offsets.roll, 3.75f, "roll difference cancels common slope");
	nearDegrees(offsets.pitch, -4.125f, "pitch difference cancels common slope");
	// [Chainwing Xin2] 跨分支均值保留用于排查，应用和持久化偏航始终为零。
	nearDegrees(offsets.yaw, 0.f, "yaw cannot be staged");
	nearDegrees(std::fabs(sampler.yawMean()), 180.f, "yaw circular mean is near 180 degrees");
	const auto corrected = offsetCorrected({rad(5.75f), rad(-6.125f), rad(-155.f)}, offsets);
	nearDegrees(corrected.roll, 2.f, "roll returns to the center attitude");
	nearDegrees(corrected.pitch, -2.f, "pitch returns to the center attitude");
	nearDegrees(corrected.yaw, -155.f, "no yaw correction");
	sampler.begin(255);
	require(sampler.state() == SampleState::Ready && sampler.offsets().yaw == offsets.yaw,
		"a repeated sampling command must keep ready data staged");

	sampler.begin(0);
	require(feed(sampler, 15.f, -15.f) == SampleState::Ready, "exact positive and negative 15 degree offsets are valid");
	nearDegrees(sampler.offsets().roll, 15.f, "roll limit stays within the mechanical bound");
	nearDegrees(sampler.offsets().pitch, -15.f, "pitch limit stays within the mechanical bound");

	// [Chainwing Xin2] 100 个相差 180 度的交替样本，圆均值无定义也应允许合格滚俯。
	sampler.begin(7);
	for (unsigned k=0; k<100; ++k) {
		sampler.sample(100 + (1000000ULL*k)/99, {rad(1.f),rad(-2.f), k%2 ? rad(180.f) : 0.f}, {});
	}
	require(sampler.state() == SampleState::Ready && !std::isfinite(sampler.yawMean()) &&
		sampler.offsets().yaw == 0.f, "ambiguous yaw must not veto tilt");
	sampler.begin(1);
	require(feed(sampler, 15.01f, 0.f) == SampleState::Failed && sampler.failure() == Failure::OutOfRange,
		"out-of-range tilt must never become staged");
	sampler.begin(2);
	require(sampler.sample(10, {0, 0, std::numeric_limits<float>::infinity()}, {})
		== SampleState::Failed && sampler.failure() == Failure::OutOfRange,
		"nonfinite angles must be rejected");
	sampler.begin(3);
	require(sampler.sample(10, {}, {}) == SampleState::Collecting, "first sample does not satisfy one second");
	require(sampler.sample(10, {}, {}) == SampleState::Collecting, "duplicate timestamp must not advance the window");
	require(sampler.sample(10 + MaxSampleGap + 1, {}, {}) == SampleState::Failed
		&& sampler.failure() == Failure::SampleTimeout,
		"a missed static sample interval must fail the session");
	sampler.reset();
	require(sampler.state() == SampleState::Idle, "reset discards staged offsets");
}
} // namespace

int main()
{
	pwm();
	safeDebounce();
	abortsWithoutCommit();
	doubleSaveAndWrap();
	sampleOffsets();
	std::cout << "ZeroCal PWM, static angle math, five-board interlocks, and save handshake PASS\n";
}
