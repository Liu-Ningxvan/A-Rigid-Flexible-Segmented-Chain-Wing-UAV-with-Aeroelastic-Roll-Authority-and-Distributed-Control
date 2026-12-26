// [Chainwing Xin2] 校零流程｜在控制模块内协调多板校零请求、采样和结果上报，向存储层提交校准值。
#include "RslsDualRateCtrl.hpp"

#include <drivers/drv_hrt.h>
#include <systemlib/mavlink_log.h>

namespace cal = rsls::zerocal;
namespace net = rsls::can;

namespace
{
constexpr uint64_t LocalArmMaxAge = 750000;
constexpr uint64_t VehicleMaxAge = 1500000;
constexpr uint64_t RcMaxAge = 300000;
constexpr uint64_t LandMaxAge = 2000000;
constexpr float StaticRate = 2.f * (cal::Pi / 180.f);

bool fresh(uint64_t now, uint64_t previous, uint64_t maxAge)
{
	return previous != 0 && now >= previous && now - previous <= maxAge;
}

const char *failureText(cal::Failure failure)
{
	switch (failure) {
	case cal::Failure::None: return "NONE";
	case cal::Failure::Unsafe: return "ARMED_OR_AIRBORNE";
	case cal::Failure::Moved: return "MOVED";
	case cal::Failure::BoardOffline: return "BOARD_OFFLINE";
	case cal::Failure::OutOfRange: return "OUT_OF_RANGE";
	case cal::Failure::SampleTimeout: return "SAMPLE_TIMEOUT";
	case cal::Failure::SaveFailed: return "SAVE_FAILED";
	case cal::Failure::SaveTimeout: return "SAVE_TIMEOUT";
	case cal::Failure::Cancelled: return "SWITCH_CANCELLED";
	}

	return "UNKNOWN";
}

int32_t setting(const char *name, int32_t fallback, int32_t low, int32_t high)
{
	const auto id = param_find(name);
	int32_t value = fallback;
	if (id != PARAM_INVALID) { param_get(id, &value); }
	return rsls::clampValue(value, low, high);
}
} // namespace

void RslsDualRateCtrl::zeroCalParameters()
{
	if (_board == 0) {
		const int32_t channel = setting("RSLS_CAL_CH", 0, 0, 18);
		const int32_t target = setting("RSLS_CAL_PWM", 1900, 800, 2200);
		const int32_t tolerance = setting("RSLS_CAL_TOL", 150, 0, 500);

		if (channel != _zeroCal.channel || target != _zeroCal.target || tolerance != _zeroCal.tolerance) {
			_zeroCal.pwmSwitch.reset();

			if (_zeroCal.coordinator.state() != cal::State::Saving && !_zeroCal.confirming) { _zeroCal.coordinator.reset(); }

			_zeroCal.channel = channel;
			_zeroCal.target = target;
			_zeroCal.tolerance = tolerance;
		}
	}

	const bool startup = _lastFastSample == 0;
	const bool commanderDisarmed = _vehicle.arming_state == vehicle_status_s::ARMING_STATE_DISARMED;
	if ((startup || commanderDisarmed) && _zeroCal.storage &&
	    _zeroCal.work == ZeroCal::Work::None && !_zeroCal.storage->busy() &&
	    !_zeroCal.pending && !_zeroCal.rollbackRequested && !_zeroCal.rollbackFailed) {
		cal::Angles offsets{};
		const bool valid = _zeroCal.storage->load(offsets);
		applyZeroCal(valid, offsets);
	}
}

void RslsDualRateCtrl::applyZeroCal(bool valid, cal::Angles offsets)
{
	if (!valid || _board == 0) { offsets = {}; }
	offsets.yaw = 0.f;

	_zeroCal.valid = valid;
	_zeroCal.offsets = offsets;
}

void RslsDualRateCtrl::receiveZeroCal()
{
	for (unsigned board = 0; board < net::BoardCount; ++board) {
		auto &packet = _snapshot.latest[board];

		if (board == 0) {
			_zeroCal.rxTime[board] = cal::readReference(packet.value, _zeroCal.c0) ? packet.time : 0;
		} else {
			_zeroCal.rxTime[board] = cal::readReport(packet.value, _zeroCal.received[board]) ? packet.time : 0;
		}

		cal::stripOverlay(packet.value);
		cal::stripOverlay(_snapshot.cohort.values[board]);
	}
}

void RslsDualRateCtrl::saveZeroCal(uint8_t sequence, cal::Angles offsets, uint64_t deadline)
{
	using Work = ZeroCal::Work;
	_zeroCal.localSequence = sequence;
	offsets.yaw = 0.f;
	_zeroCal.buffered = offsets;

	if (_zeroCal.work == Work::None && !_zeroCal.pending && _zeroCal.storage->submit(sequence, offsets, deadline)) {
		_zeroCal.work = Work::Save;
		_zeroCal.reply.status = cal::Report::Writing;

	} else {
		_zeroCal.reply.status = cal::Report::SaveError;
	}
}

void RslsDualRateCtrl::serviceZeroCalStorage(uint64_t now, bool disarmed)
{
	using Work = ZeroCal::Work;
	rsls::ZeroCalStorage::Result result{};

	if (_zeroCal.storage->takeResult(result)) {
		const auto work = _zeroCal.work;
		_zeroCal.work = Work::None;
		_zeroCal.rollbackFailed |= !result.rollback_ok;

		if (work == Work::Save && result.sequence == _zeroCal.localSequence) {
			_zeroCal.pending = result.success;
			_zeroCal.reply.status = result.success ? cal::Report::Saved : cal::Report::SaveError;

		} else if (work == Work::Rollback) {
			_zeroCal.rollbackFailed |= !result.success;
			_zeroCal.pending = !result.success;

			if (result.success) { _zeroCal.rollbackRequested = false; }
		}
	}

	if (_zeroCal.rollbackRequested && _zeroCal.pending && !_zeroCal.rollbackFailed &&
	    _zeroCal.work == Work::None && disarmed &&
	    _zeroCal.storage->submit(_zeroCal.localSequence, _zeroCal.offsets,
				     now + cal::SaveTimeoutUs, _zeroCal.valid)) {
		_zeroCal.work = Work::Rollback;
	}

	if (_zeroCal.rollbackRequested && !_zeroCal.pending && _zeroCal.work == Work::None) {
		_zeroCal.rollbackRequested = false;
	}
}

void RslsDualRateCtrl::coordinateZeroCal(uint64_t now, uint8_t localSafety)
{
	const auto previous = _zeroCal.coordinator.state();
	const auto sequence = _zeroCal.coordinator.sequence();
	_inputRcSub.update(&_zeroCal.rc);
	const auto &rc = _zeroCal.rc;
	const bool channelValid = _zeroCal.channel > 0 && _zeroCal.channel <= rc.channel_count &&
				  !rc.rc_lost && !rc.rc_failsafe && fresh(now, rc.timestamp_last_signal, RcMaxAge);
	_zeroCal.pwm = channelValid ? rc.values[_zeroCal.channel - 1] : 0;
	const bool validPwm = channelValid && _zeroCal.pwm >= 750 && _zeroCal.pwm <= 2250;
	_zeroCal.position = _zeroCal.pwmSwitch.update(validPwm, _zeroCal.pwm, _zeroCal.target, _zeroCal.tolerance);

	cal::Coordinator::Input input{};
	input.now = now;
	input.enabled = _zeroCal.channel > 0 || previous == cal::State::Saving;
	const bool preTrigger = previous == cal::State::BootWaitZero || previous == cal::State::IdleNormal;
	input.armed = !(localSafety & cal::Disarmed) ||
		      (preTrigger && (_zeroCal.work != ZeroCal::Work::None || _zeroCal.pending ||
				      _zeroCal.rollbackRequested || _zeroCal.rollbackFailed));
	// Keep broadcasting the final commit until applied acknowledgements
	// arrive, even if the pilot returns the switch to zero early.
	input.position = _zeroCal.confirming ? cal::Switch::High : _zeroCal.position;
	input.onlineMask = 1;
	input.disarmedMask = (localSafety & cal::Disarmed) ? 1 : 0;
	input.staticMask = (localSafety & cal::Static) ? 1 : 0;
	input.stagedMask = 1;
	input.savedMask = _zeroCal.pending && _zeroCal.localSequence == sequence ? 1 : 0;
	uint8_t appliedMask = _zeroCal.valid && _zeroCal.localSequence == sequence ? 1 : 0;

	if (previous == cal::State::Saving && _zeroCal.reply.status == cal::Report::SaveError) {
		input.remoteFailure = cal::Failure::SaveFailed;
	}

	for (unsigned b = 1; b < net::BoardCount; ++b) {
		const uint8_t bit = 1u << b;

		if (!fresh(now, _zeroCal.rxTime[b], net::PeerDeadlineUs)) { continue; }

		input.onlineMask |= bit;
		const auto &reply = _zeroCal.received[b];

		if (reply.safety & cal::Disarmed) { input.disarmedMask |= bit; }
		if (reply.safety & cal::Static) { input.staticMask |= bit; }
		if (reply.sequence != sequence) { continue; }

		if (reply.status == cal::Report::Staged) { input.stagedMask |= bit; }
		if (reply.status == cal::Report::Saved || reply.status == cal::Report::Applied) { input.savedMask |= bit; }
		if (reply.status == cal::Report::Applied) { appliedMask |= bit; }
		if (reply.status == cal::Report::SampleInvalid && previous == cal::State::Calibrating) {
			input.remoteFailure = cal::Failure::OutOfRange;
		}
		if ((reply.status == cal::Report::SaveError || reply.status == cal::Report::Unsafe)
		    && previous == cal::State::Saving) {
			input.remoteFailure = cal::Failure::SaveFailed;
		}
	}

	_zeroCal.onlineMask = input.onlineMask;
	_zeroCal.disarmedMask = input.disarmedMask;
	_zeroCal.staticMask = input.staticMask;
	if (previous != cal::State::Saving && previous != cal::State::DoneWaitZero) { _zeroCal.stagedMask = input.stagedMask; }
	if (previous != cal::State::DoneWaitZero) { _zeroCal.savedMask = input.savedMask; }
	if (_zeroCal.confirming) {
		_zeroCal.appliedMask |= appliedMask;

		if (_zeroCal.appliedMask == cal::AllBoards || input.armed ||
		    now - _zeroCal.saveStart >= cal::SaveTimeoutUs) {
			_zeroCal.confirming = false;
			_zeroCal.applyTimeout = _zeroCal.appliedMask != cal::AllBoards;
			announceZeroCal(now);
		}
	}

	_zeroCal.coordinator.update(input);
	const auto state = _zeroCal.coordinator.state();
	const auto activeSequence = _zeroCal.coordinator.sequence();
	auto command = cal::Command::Probe;

	if (state == cal::State::Calibrating) {
		command = cal::Command::Sample;

		if (previous != state) {
			_zeroCal.reply.status = cal::Report::Staged;
			_zeroCal.appliedMask = 0;
			_zeroCal.applyTimeout = false;
		}

	} else if (state == cal::State::Saving) {
		command = cal::Command::Save;

		if (previous != state) {
			_zeroCal.saveStart = now;
			saveZeroCal(activeSequence, {}, now + cal::SaveTimeoutUs);
		}

	} else if (state == cal::State::DoneWaitZero) {
		command = _zeroCal.coordinator.succeeded() ? cal::Command::Finish : cal::Command::Abort;

		if (previous != state) {
			if (_zeroCal.coordinator.succeeded()) {
				applyZeroCal(true, {});
				_zeroCal.pending = false;
				_zeroCal.confirming = true;

			} else if (_zeroCal.pending || _zeroCal.work == ZeroCal::Work::Save) {
				_zeroCal.rollbackRequested = true;
			}

			if (!_zeroCal.confirming) { announceZeroCal(now); }
		}
	}

	cal::Angles center = _zeroCal.raw;
	_zeroCal.outgoing = {command, activeSequence, localSafety, center};
}

void RslsDualRateCtrl::followerZeroCal(uint64_t now, uint8_t localSafety)
{
	using Work = ZeroCal::Work;
	const bool newCommand = fresh(now, _zeroCal.rxTime[0], net::PeerDeadlineUs);
	const auto &master = _zeroCal.c0;

	if (!newCommand || !(master.safety & cal::Disarmed)) {
		_zeroCal.sampler.reset();
		if (!_zeroCal.pending && _zeroCal.work == Work::None &&
		    _zeroCal.reply.status != cal::Report::Applied) { _zeroCal.reply.status = cal::Report::None; }

		if ((_zeroCal.pending || _zeroCal.work == Work::Save) && now - _zeroCal.saveStart >= cal::SaveTimeoutUs) {
			_zeroCal.rollbackRequested = true;
		}

		return;
	}

	const bool sameSession = master.sequence == _zeroCal.localSequence;
	_zeroCal.reply.sequence = master.sequence;
	_zeroCal.reply.safety = localSafety;

	if (_zeroCal.rollbackFailed || _zeroCal.rollbackRequested || _zeroCal.work == Work::Rollback) {
		_zeroCal.reply.status = cal::Report::SaveError;
		return;
	}

	switch (master.command) {
	case cal::Command::Probe:
		_zeroCal.sampler.reset();
		_zeroCal.reply.status = cal::Report::Probe;
		if (_zeroCal.pending || _zeroCal.work == Work::Save) { _zeroCal.rollbackRequested = true; }
		break;

	case cal::Command::Sample:
		if (localSafety != (cal::Disarmed | cal::Static) || master.safety != (cal::Disarmed | cal::Static)) {
			_zeroCal.sampler.reset();
			_zeroCal.reply.status = cal::Report::Unsafe;
			return;
		}

		if (_zeroCal.pending || _zeroCal.work != Work::None) {
			_zeroCal.reply.status = cal::Report::SaveError;
			return;
		}

		_zeroCal.localSequence = master.sequence;
		_zeroCal.sampler.begin(master.sequence);

		if (_zeroCal.rxTime[0] != _zeroCal.lastSampleReference) {
			_zeroCal.lastSampleReference = _zeroCal.rxTime[0];
			_zeroCal.sampler.sample(_zeroCal.rxTime[0], _zeroCal.raw, master.angles);
		}

		_zeroCal.reply.status = _zeroCal.sampler.state() == cal::SampleState::Ready ? cal::Report::Staged :
					_zeroCal.sampler.state() == cal::SampleState::Failed ? cal::Report::SampleInvalid :
					cal::Report::Collecting;
		break;

	case cal::Command::Save:
		if (!sameSession || !(localSafety & cal::Disarmed)) {
			_zeroCal.reply.status = cal::Report::Unsafe;
			return;
		}

		if (_zeroCal.reply.status == cal::Report::Staged && _zeroCal.sampler.state() == cal::SampleState::Ready) {
			if (localSafety != (cal::Disarmed | cal::Static)) {
				_zeroCal.reply.status = cal::Report::Unsafe;
				return;
			}

			_zeroCal.saveStart = now;
			saveZeroCal(master.sequence, _zeroCal.sampler.offsets(), now + cal::SaveTimeoutUs);
		}
		break;

	case cal::Command::Finish:
		if (sameSession && _zeroCal.pending && (localSafety & cal::Disarmed)) {
			applyZeroCal(true, _zeroCal.buffered);
			_zeroCal.pending = false;
			_zeroCal.reply.status = cal::Report::Applied;
		}
		break;

	case cal::Command::Abort:
		if (sameSession) {
			_zeroCal.sampler.reset();
			if (_zeroCal.pending || _zeroCal.work == Work::Save) { _zeroCal.rollbackRequested = true; }
		}
		break;

	case cal::Command::None:
		break;
	}
}

void RslsDualRateCtrl::updateZeroCal(const rsls::Sensor &sensor, uint64_t now)
{
	_zeroCal.ready = false;
	const bool active = _board == 0 ?
			    (_zeroCal.channel > 0 || _zeroCal.coordinator.state() == cal::State::Saving ||
			     _zeroCal.coordinator.state() == cal::State::DoneWaitZero) :
			    (_zeroCal.rxTime[0] != 0 || _zeroCal.sampler.state() != cal::SampleState::Idle);

	if (!active && _zeroCal.work == ZeroCal::Work::None && !_zeroCal.pending && !_zeroCal.rollbackRequested) {
		return;
	}

	_landSub.update(&_landed);
	actuator_armed_s actualArmed{};
	const bool actualArmedRead = _calArmedSub.copy(&actualArmed);
	const uint64_t observed = hrt_absolute_time();
	const bool disarmed = actualArmedRead && fresh(observed, actualArmed.timestamp, LocalArmMaxAge) &&
			      !actualArmed.armed &&
			      fresh(observed, _vehicle.timestamp, VehicleMaxAge) &&
			      _vehicle.arming_state == vehicle_status_s::ARMING_STATE_DISARMED &&
			      (_board != 0 || (fresh(observed, _landed.timestamp, LandMaxAge) && _landed.landed));
	float rate2{};

	for (const float rate : sensor.gyro) { rate2 += rate * rate; }

	const bool stationary = _validSensor && rate2 < StaticRate * StaticRate && cal::finite(_zeroCal.raw);
	const uint8_t safety = (disarmed ? cal::Disarmed : 0) | (stationary ? cal::Static : 0);
	serviceZeroCalStorage(observed, disarmed);

	if (_board == 0) {
		coordinateZeroCal(observed, safety);
		_zeroCal.ready = disarmed && active;

	} else {
		followerZeroCal(now, safety);
		_zeroCal.ready = disarmed && fresh(now, _zeroCal.rxTime[0], net::PeerDeadlineUs) &&
				 _zeroCal.reply.status != cal::Report::None;
	}
}

void RslsDualRateCtrl::announceZeroCal(uint64_t now)
{
	tune_control_s tune{};
	tune.timestamp = now;
	tune.tune_override = true;
	tune.volume = tune_control_s::VOLUME_LEVEL_DEFAULT;

	if (_zeroCal.coordinator.succeeded() && !_zeroCal.applyTimeout) {
		tune.tune_id = tune_control_s::TUNE_ID_NOTIFY_POSITIVE;
		mavlink_log_info(&_zeroCal.mavlinkLog, "RSLS CAL OK (5/5 saved): return switch to 0");

	} else {
		tune.tune_id = tune_control_s::TUNE_ID_NOTIFY_NEGATIVE;
		mavlink_log_critical(&_zeroCal.mavlinkLog, "RSLS CAL %s: return switch to 0",
				     _zeroCal.applyTimeout ? "APPLY_TIMEOUT" : failureText(_zeroCal.coordinator.failure()));
	}

	_zeroCalTune.publish(tune);
}

void RslsDualRateCtrl::publishZeroCal(uint64_t sample, uint64_t now)
{
	if (!_zeroCal.ready && !_zeroCal.valid && _zeroCal.channel == 0 &&
	    _zeroCal.work == ZeroCal::Work::None && !_zeroCal.rollbackFailed) { return; }

	rsls_zero_cal_status_s status{};
	status.timestamp = now;
	status.timestamp_sample = sample;
	status.board = _board;
	status.switch_pwm = _zeroCal.pwm;
	status.switch_position = static_cast<uint8_t>(_zeroCal.position);

	if (_board == 0) {
		status.state = static_cast<uint8_t>(_zeroCal.confirming ? cal::State::Saving : _zeroCal.coordinator.state());
		status.sequence = _zeroCal.coordinator.sequence();
		status.failure = static_cast<uint8_t>(_zeroCal.applyTimeout ? cal::Failure::SaveTimeout : _zeroCal.coordinator.failure());

	} else {
		status.sequence = _zeroCal.localSequence;
		const auto command = _zeroCal.c0.command;
		const auto phase = command == cal::Command::Sample ? cal::State::Calibrating :
				   command == cal::Command::Save ? cal::State::Saving :
				   (command == cal::Command::Finish || command == cal::Command::Abort) ?
				   cal::State::DoneWaitZero : cal::State::IdleNormal;
		status.state = static_cast<uint8_t>(phase);
		status.failure = static_cast<uint8_t>(_zeroCal.sampler.failure());
	}

	status.online_mask = _zeroCal.onlineMask;
	status.disarmed_mask = _zeroCal.disarmedMask;
	status.static_mask = _zeroCal.staticMask;
	status.staged_mask = _zeroCal.stagedMask;
	status.saved_mask = _zeroCal.savedMask;
	status.applied_mask = _zeroCal.appliedMask;
	status.local_report = static_cast<uint8_t>(_zeroCal.reply.status);
	status.cal_valid = _zeroCal.valid;
	status.worker_busy = _zeroCal.storage->busy();
	status.local_persisted = _zeroCal.pending || _zeroCal.valid;
	status.rollback_failed = _zeroCal.rollbackFailed;
	constexpr float Degrees = 180.f / cal::Pi;
	status.raw_attitude_deg[0] = Degrees * _zeroCal.raw.roll;
	status.raw_attitude_deg[1] = Degrees * _zeroCal.raw.pitch;
	status.raw_attitude_deg[2] = Degrees * _zeroCal.raw.yaw;
	status.effective_attitude_deg[0] = Degrees * _zeroCal.effective.roll;
	status.effective_attitude_deg[1] = Degrees * _zeroCal.effective.pitch;
	status.effective_attitude_deg[2] = Degrees * _zeroCal.effective.yaw;
	status.offset_deg[0] = Degrees * _zeroCal.offsets.roll;
	status.offset_deg[1] = Degrees * _zeroCal.offsets.pitch;
	status.offset_deg[2] = Degrees * _zeroCal.offsets.yaw;
	_zeroCalPub.publish(status);
}
