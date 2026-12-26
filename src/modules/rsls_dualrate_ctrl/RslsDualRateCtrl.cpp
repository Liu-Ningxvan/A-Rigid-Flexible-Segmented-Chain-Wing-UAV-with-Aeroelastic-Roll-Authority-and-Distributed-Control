// [Chainwing Xin2] 飞控集成｜在 PX4 工作队列中采集 uORB 与板间数据，调度双速率控制并发布执行器指令。
#include "can/BoardPackets.hpp"
#include "RslsDualRateCtrl.hpp"

#include <drivers/drv_hrt.h>
#include <matrix/matrix/math.hpp>
#include <systemlib/mavlink_log.h>
#include <px4_platform_common/param.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/tasks.h>
#include <poll.h>
#include <sched.h>
#include <time.h>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <new>

namespace {
namespace net = rsls::can;
namespace xn = rsls::xin1;
namespace wire2 = rsls::can::span;
namespace fp = rsls::profiles;
using rsls::clampValue;
constexpr uint64_t GyroTimeout = 30000;
constexpr uint64_t SensorTimeout = 150000;
constexpr uint64_t StickTimeout = 300000;
constexpr uint64_t ArmedTimeout = 750000;

template<typename T> T parameter(const char *name, T fallback)
{
    const param_t id = param_find(name);
    T value{};
    return id != PARAM_INVALID && param_get(id, &value) == PX4_OK ? value : fallback;
}

// [Chainwing Xin2] 同时报告请求值与实际值；回退默认值也必须尊重参数间的下界。
void warnSetting(const char *name, float requested, float used)
{
    PX4_WARN("%s requested=%.6g effective=%.6g", name, double(requested), double(used));
}

float setting(const char *name, float value, float low, float high)
{
    return rsls::bounded(name, parameter(name, value), value, low, high, warnSetting);
}

int32_t integerSetting(const char *name, int32_t value, int32_t low, int32_t high)
{
    const auto x = parameter(name, value);
    const auto effective = clampValue(x, low, high);
    if (x != effective) { PX4_WARN("%s requested=%ld effective=%ld", name, long(x), long(effective)); }
    return effective;
}

bool flag(const char *name, bool fallback)
{
    const int32_t raw = parameter<int32_t>(name, fallback ? 1 : 0);
    if (raw == 0 || raw == 1) { return raw == 1; }
    PX4_WARN("%s requested=%ld effective=%d", name, long(raw), int(fallback));
    return fallback;
}

float stick(float value)
{
    return std::isfinite(value) ? clampValue(value, -1.f, 1.f) : 0.f;
}

net::Nav navMode(uint8_t state)
{
    switch (state) {
    case vehicle_status_s::NAVIGATION_STATE_MANUAL: return net::Nav::Manual;
    case vehicle_status_s::NAVIGATION_STATE_ACRO: return net::Nav::AcroLocal;
    case vehicle_status_s::NAVIGATION_STATE_STAB: return net::Nav::Stabilized;
    default: return net::Nav::Disabled;
    }
}

rsls::Mode coreMode(net::Nav mode)
{
    switch (mode) {
    case net::Nav::AcroLocal: return rsls::Mode::Acro;
    case net::Nav::Stabilized: return rsls::Mode::Stabilized;
    default: return rsls::Mode::Manual;
    }
}

uint64_t executionClockUs()
{
#if defined(__PX4_NUTTX)
    return hrt_absolute_time();
#else
    timespec stamp{};
    ::clock_gettime(CLOCK_MONOTONIC, &stamp);
    return uint64_t(stamp.tv_sec) * 1000000u + uint64_t(stamp.tv_nsec) / 1000u;
#endif
}

xn::Vec3 asDouble(const rsls::Vec<3> &v) { return {v[0], v[1], v[2]}; }
float servoNorm(float degrees) { return clampValue(degrees/20.f, -1.f, 1.f); }
} // namespace

RslsDualRateCtrl::RslsDualRateCtrl(unsigned board)
    // [Chainwing Xin2] 与 VehicleAngularVelocity 同优先级，使用独立栈。
    : ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::rsls_ctrl), _board(board)
{
    _zeroCal.storage = &rsls::ZeroCalStorage::instance();
    parameters();
}

void RslsDualRateCtrl::parameters()
{
    zeroCalParameters();
    const auto rawMode = parameter<int32_t>("RSLS_ARCH_MODE", int32_t(fp::DefaultArchitecture));
    const auto selected = fp::selectArchitecture(rawMode);
    if (selected.fallback) {
        PX4_WARN("RSLS_ARCH_MODE=%ld invalid (expected 1 or 2), using MODE 2", long(rawMode));
    }
    const auto mode = _newSls.valid(selected.mode) ? selected.mode : fp::DefaultArchitecture;
    if (mode != selected.mode) { PX4_WARN("RSLS profile unavailable, using MODE 2"); }
    // [Chainwing Xin2] 非 40099、越界或板号热改均不注册；无效参数即使数值回退也不能签发许可。
    const auto role = parameter<int32_t>("RSLS_BOARD_ID", -1);
    _followerEnabled = role == int32_t(_board) &&
        rsls::FollowerGuard::applies(parameter<int32_t>("SYS_AUTOSTART", 0), role);
    _profileValid = !selected.fallback && selected.mode == mode && role == int32_t(_board) &&
        parameter<int32_t>("SYS_AUTOSTART", 0) == 40099;
    if (_tuning.mode != mode) {
        // Only called at startup or disarmed. Never mix the two FIR histories
        // or carry the previous slot phase into a different slow period.
        _newSls.reset();
        _outerPI = {};
        _localInnovation = {};
        _spanClock = {};
        _phase = 0;
#if !defined(__PX4_NUTTX)
        _simSlots = {};
#endif
        _controllerActive = false;
        _age = {};
        _inFlight = false;
        _tuning.mode = mode;
    }
    _activeMode.store(unsigned(mode));
    _tuning.nominal = setting("RSLS_V_NOM_NEW", 15.f, 10.f, 30.f);
    _tuning.qMin = setting("RSLS_Q_MIN_NEW", .35f, .2f, 1.f);
    _tuning.qMax = setting("RSLS_Q_MAX_NEW", 1.85f, 1.f, 2.f);
    _tuning.fastHz = setting("RSLS_Q_FAST_HZ", 2.25f, 2.f, 2.5f);
    _tuning.slowHz = setting("RSLS_Q_SLOW_HZ", .65f, .5f, .8f);
    _tuning.differenceLimit = setting("RSLS_CTRL_D_MAX", .22f, 0.f, 1.f);
    _tuning.idle = setting("RSLS_AIR_IDLE", .08f, 0.f, .35f);
    _tuning.lift = setting("RSLS_AIR_LIFT", .22f, 0.f, .5f);
    _tuning.liftLowSpeed = setting("RSLS_LIFT_V_LO", 15.f, 8.f, 34.f);
    _tuning.liftHighSpeed = setting("RSLS_LIFT_V_HI", 24.5f, _tuning.liftLowSpeed+1.f, 35.f);
    _tuning.groundMax = setting("RSLS_GND_MAX", .24f, 0.f, .5f);
    _tuning.groundDeadzone = setting("RSLS_GND_YAW_DZ", .18f, 0.f, .9f);
    _tuning.groundOuterDamping = setting("RSLS_GND_O_DAMP", 0.f, 0.f, 1.f);
    _tuning.groundWeights = {setting("RSLS_GND_W_C0", 1.f, 0.f, 1.f),
        setting("RSLS_GND_W_IN", .65f, 0.f, 1.f), setting("RSLS_GND_W_OUT", .45f, 0.f, 1.f)};
    _tuning.yawLimitDeg = setting("RSLS_AIR_YAW_R", 10.f, 0.f, 25.f);
    _tuning.yawRollMixDeg = setting("RSLS_YAW_R_MIX", 0.f, -30.f, 30.f);
    _tuning.bankGuardDeg = setting("RSLS_TKF_BANK", 12.f, 0.f, 65.f);
    // [Chainwing Xin2] 仅缩小参考，故障检测器保留原值与独立否决权。
    const float bank = setting("RSLS_BANK_MAX", 40.f, 10.f, 45.f);
    _tuning.maxBankDeg = rsls::bankCeiling(bank, parameter<int32_t>("FD_FAIL_R", 60));
    if (_tuning.maxBankDeg < bank) { warnSetting("RSLS_BANK_MAX", bank, _tuning.maxBankDeg); }
    _tuning.dutyPerSpeed = setting("RSLS_J_GUARD", .015f, 0.f, .02f);
    _tuning.groundRateDeg = setting("RSLS_GND_RATE", 18.f, 5.f, 20.f);
    _tuning.airSlot = flag("RSLS_USE_AIRSLT", true);
    _tuning.voltageCompensation = flag("RSLS_BAT_COMP_EN", true);
    _tuning.sharedVoltage = flag("RSLS_BAT_C_MODE", false);
    _groundChannel = integerSetting("RSLS_GND_LK_CH", 0, 0, 18);
    _airFilter.reset(_tuning.nominal);
    _throttleMaximum = setting("RSLS_THR_CMD_MAX", 1.f, 0.f, 1.f);
    // [Chainwing Xin2] 已存非有限限幅不得静默回到满量程。参数未注册同样禁止动力。
    _motorMaximum = rsls::bounded("RSLS_THR_MAX", parameter("RSLS_THR_MAX", float(NAN)),
                                  0.f, 0.f, 1.f, warnSetting);
    _softwareGroundLock = flag("RSLS_GND_LOCK", false);
    _pivotEnabled = flag("RSLS_GND_PIVOT", false);
    _laneSelector = {};
    _canMode.store(flag("RSLS_CAN_MODE", false) ? 1u : 0u);
    _txLane.store(0);

    rsls::WatchdogParams w{};
    w.periodUs = fp::slowUs(_tuning.mode);
    w.enabled = flag("RSLS_WD_EN", true);
    w.partial = flag("RSLS_WD_PARTIAL", true);
    w.trip = static_cast<uint32_t>(integerSetting("RSLS_WD_TRIP", 4, 1, 60));
    w.fadeMs = integerSetting("RSLS_WD_FADE_MS", 75, 15, 1000);
    w.recoveryEnabled = flag("RSLS_WD_REC_EN", true);
    w.recoverySeconds = setting("RSLS_WD_REC_S", 3.f, .1f, 20.f);
    w.recoveryFadeMs = integerSetting("RSLS_WD_RFADE_MS", 225, 15, 3000);
    w.sasC0 = setting("RSLS_WD_SAS_C0", 1.5f, 0.f, 3.f);
    w.sasWing = setting("RSLS_WD_SAS_W", 1.5f, 0.f, 3.f);
    w.c0Roll = setting("RSLS_WD_C0_ROLL", 10.f, 0.f, 20.f);
    w.c0Pitch = setting("RSLS_WD_C0_PITCH", 10.f, 0.f, 20.f);
    w.c0Limit = setting("RSLS_WD_C0_LIM", 8.f, 0.f, 20.f);
    w.wingRoll = setting("RSLS_WD_W_ROLL", 0.f, 0.f, 20.f);
    w.wingPitch = setting("RSLS_WD_W_PITCH", 4.f, 0.f, 20.f);
    w.wingLimit = setting("RSLS_WD_W_LIM", 3.f, 0.f, 20.f);
    w.throttleHoldSeconds = setting("RSLS_WD_HOLD_S", 4.f, 0.f, 20.f);
    // [Chainwing Xin2] 负值是哨兵；先保留哨兵，再解析为已定义的占空比。
    const float glide = parameter("RSLS_WD_GLIDE", -1.f);
    w.glideThrottle = rsls::glideTarget(glide);
    if (!std::isfinite(glide) || glide < -1.f || glide > 1.f) {
        warnSetting("RSLS_WD_GLIDE", glide, w.glideThrottle);
    }
    _watchdog = rsls::WatchdogV3b(w);

    rsls::TakeoffIntegralGate::Parameters gate{};
    // [Chainwing Xin2] C0 永远跟踪起降阶段，积分许可不能改变地面混控。
    _integralGateEnabled = flag("RSLS_INT_GATE_EN", true);
    _resumeHold = false;
    gate.enabled = _board == 0;
    gate.staged = gate.enabled;
    gate.rotateAirspeed = setting("RSLS_TO_ROT_MS", 14.f, 5.f, 35.f);
    gate.takeoffAirspeed = setting("RSLS_TO_ACT_MS", 14.8f, rsls::maxValue(10.f, gate.rotateAirspeed), 35.f);
    gate.altitude = 3.f;
    gate.holdSeconds = .30f;
    gate.landingAirspeed = setting("RSLS_TO_HOLD_MS", 10.f, 5.f, 25.f);
    gate.landingRollRad = rsls::radians(setting("RSLS_HOLD_PHI", 15.f, 0.f, 90.f));
    gate.groundAirspeed = setting("RSLS_TO_GND_MS", 13.5f, 1.f, 20.f);
    gate.landingDebounce = setting("RSLS_TO_HOLD_S", .45f, .05f, 3.f);
    _takeoffIntegral.configure(gate);
}

bool RslsDualRateCtrl::init()
{
#ifdef RSLS_XIN1_SITL
    _xin1Bus.open();
    if (const char *flag = std::getenv("RSLS_SIM_OFFLINE_BUS")) { _offlineSamples = std::strcmp(flag, "1") == 0; }
#endif
#if !defined(__PX4_NUTTX)
	const char *phased = std::getenv("RSLS_SITL_PHASE_SYNC");
	_simClockPhased = phased && std::strcmp(phased, "1") == 0;
#endif
#if defined(__linux__)

	if (!_txWake.open()) {
		PX4_ERR("failed to open RSLS CAN transmit wake");
		return false;
	}

#endif
	_gyroRegistered = _gyro.registerCallback();

	if (!_gyroRegistered) { return false; }

	_ioRunning.store(true);
	const int id = px4_task_spawn_cmd("rsls_can_io", SCHED_FIFO, SCHED_PRIORITY_MAX - 10,
					 5900, &RslsDualRateCtrl::ioEntry, nullptr);

	if (id < 0) {
		_ioRunning.store(false);
		_gyro.unregisterCallback();
		_gyroRegistered = false;
		return false;
	}

	ScheduleNow();
	return true;
}

int RslsDualRateCtrl::ioEntry(int, char *[])
{
	auto *instance = _object.load();

	if (instance) { instance->ioLoop(); }

	return 0;
}

void RslsDualRateCtrl::ioLoop()
{
#if defined(__PX4_NUTTX)
	net::SocketCanTransport transport;
#else
	net::UdpMulticastCanTransport transport;
#endif

	if (!transport.open()) {
		PX4_ERR("no RSLS CAN lane could be opened");
		_ioRunning.store(false);
		return;
	}

    net::DualCanTransport dual(transport);
    net::fd::Receiver packets{}, loop{};
	_ioReady.store(true);

	bool dirty = false, spanDirty = false;
	const auto publishSnapshot = [&]() {
		if (dirty && _receive.write(_reassembly.snapshot())) { dirty = false; }
        if (spanDirty && _spanMailbox.write(_spanRx.snapshot())) { spanDirty = false; }
	};
	const auto ingestFrame = [&](unsigned lane, const net::Frame &frame) {
        if (wire2::belongs(frame)) {
            _spanRx.ingest(frame, lane, _board, hrt_absolute_time());
            spanDirty = true;
            return;
        }
		const auto &snapshot = _reassembly.snapshot();
		const auto masterTime = snapshot.latest[0].time;
		const auto masterSeq = snapshot.latest[0].value.seq;
		const auto cohortTime = snapshot.cohort.completed;
		const auto cohortSeq = snapshot.cohort.seq;
		const auto drops = snapshot.dropped;
		dirty |= _reassembly.ingest(lane, frame, executionClockUs(), hrt_absolute_time());
		dirty |= snapshot.dropped != drops;

		// A complete master reference or cohort is available immediately.
		if (snapshot.latest[0].time != masterTime || snapshot.latest[0].value.seq != masterSeq ||
		    snapshot.cohort.completed != cohortTime || snapshot.cohort.seq != cohortSeq) {
			publishSnapshot();
		}
	};
    const auto flushTransmit = [&]() {
        net::FdBatch batch{};
        while (_transmit.pop(batch)) {
            const auto mask = dual.routes(batch.frames[0], _canMode.load(), _txLane.load());
            for (unsigned lane=0; lane<2; ++lane) {
                if (!(mask & (1u<<lane)) || transport.descriptor(lane)<0) { continue; }
                bool sent=true;
                for (unsigned i=0;i<batch.count;++i) {
                    if (!dual.send(lane,batch.frames[i])) { sent=false; _txDrops.fetch_add(1); }
                }
                if (sent) {
                    // Local readiness follows successful transmission, independent of SocketCAN echo.
                    for (unsigned i=0;i<batch.count;++i) {
                        loop.ingest(batch.frames[i],lane,hrt_absolute_time(),ingestFrame);
                    }
                }
            }
        }
        publishSnapshot();
    };

    // [Chainwing Xin2] I/O 线程独立监督双话题发布；控制队列停摆时请求无效输出并锁存。
    // 独立发布句柄不共享写对象。I/O 本身停摆或驱动失效仍需硬件看门狗和 ESC 超时。
    rsls::PublicationMonitor monitor{};
    uORB::Publication<actuator_motors_s> stopMotor{ORB_ID(actuator_motors)};
    uORB::Publication<actuator_servos_s> stopServo{ORB_ID(actuator_servos)};
    uint64_t lastStop{};
    while (!_ioStop.load()) {
        const auto now = hrt_absolute_time();
        const auto beat = _published.load();
        if (monitor.expired(beat, now, GyroTimeout) && (beat & 1u) && now-lastStop >= 3000u &&
            _published.load() == beat) {
            if (!_publishFault.load()) { _timeouts.fetch_add(1); }
            _publishFault.store(true);
            actuator_motors_s motors{};
            actuator_servos_s servos{};
            motors.timestamp = servos.timestamp = now;
            rsls::fillValues(motors.control, float(NAN));
            rsls::fillValues(servos.control, float(NAN));
            stopMotor.publish(motors);
            stopServo.publish(servos);
            lastStop = now;
        }
        flushTransmit();
#if defined(__linux__)
		pollfd fds[3]{};
		fds[2].fd = _txWake.descriptor();
		fds[2].events = POLLIN;
#else
		pollfd fds[2]{};
#endif

		for (unsigned lane = 0; lane < 2; ++lane) {
			fds[lane].fd = transport.descriptor(lane);
			fds[lane].events = POLLIN;
		}

		if (poll(fds, sizeof(fds) / sizeof(fds[0]), 1) <= 0) { continue; }

#if defined(__linux__)

		if (fds[2].revents & POLLIN) {
			_txWake.consume();
			flushTransmit();
		}

#endif

		for (unsigned lane = 0; lane < 2; ++lane) {
			if (!(fds[lane].revents & POLLIN)) { continue; }

			for (unsigned i = 0; i < 64; ++i) {
				net::FdFrame frame{};
				const int rc = transport.receive(lane, frame);

				if (!rc) { break; }

				if (rc > 0) {
					if (!packets.ingest(frame, lane, hrt_absolute_time(), ingestFrame)) { _rxDrops.fetch_add(1); }

				} else {
					_rxDrops.fetch_add(1);
				}
			}
		}

		publishSnapshot();
	}

	_ioReady.store(false);
	_ioRunning.store(false);
}

bool RslsDualRateCtrl::readSensor(rsls::Sensor &sensor, const vehicle_angular_velocity_s &angular, uint64_t now)
{
    _attitudeSub.update(&_attitude);
    const ::matrix::Quatf q(_attitude.q);
    const float norm = q.norm();
    if (!net::fresh(hrt_absolute_time(), _attitude.timestamp, SensorTimeout) ||
        !std::isfinite(norm) || norm < .5f || norm > 1.5f) { return false; }
    const ::matrix::Eulerf a(::matrix::Dcmf(q.normalized()));
    _zeroCal.raw = {a.phi(),a.theta(),a.psi()};
    _zeroCal.effective = _zeroCal.valid && _board != 0 ?
        rsls::zerocal::offsetCorrected(_zeroCal.raw, _zeroCal.offsets) : _zeroCal.raw;
    const auto &b = _zeroCal.effective;
    sensor.attitude = rsls::rotation(b.roll,b.pitch,b.yaw);
    for (unsigned i=0; i<3; ++i) {
        if (!std::isfinite(angular.xyz[i])) { return false; }
        sensor.gyro[i] = angular.xyz[i];
    }
    if (_board == 0) {
        _airspeedSub.update(&_airspeed);
        if (_airDataSub.update(&_airData)) {
            _airBaroVelocity.observeBarometer(_airData.timestamp_sample, _airData.baro_device_id, _airData.baro_alt_meter);
        }
        const auto air = _airBaroVelocity.update(angular.timestamp_sample, now, b.roll, b.pitch,
            pitotValid(now) ? _airspeed.true_airspeed_m_s : NAN, _reference.velocity);
        sensor.velocity = air.velocity;
        _velocityObservationMask = air.mask;
    }
    return true;
}

bool RslsDualRateCtrl::pitotValid(uint64_t now) const
{
    return net::fresh(now, _airspeed.timestamp, SensorTimeout) && _airspeed.selected_airspeed_index > 0 &&
        _airspeed.airspeed_sensor_measurement_valid && std::isfinite(_airspeed.true_airspeed_m_s) &&
        _airspeed.true_airspeed_m_s >= 0.f && _airspeed.true_airspeed_m_s <= 35.f;
}

void RslsDualRateCtrl::updateTakeoffIntegral(uint64_t now)
{
    _landSub.update(&_landed);
    auto &in = _takeoffInputs;
    in.now = now;
    in.barometerSample = _airData.timestamp_sample;
    in.barometerDevice = _airData.baro_device_id;
    in.barometerCalibration = _airData.calibration_count;
    in.altitude = _airData.baro_alt_meter;
    in.barometerValid = in.barometerDevice && std::isfinite(in.altitude) && net::fresh(now, in.barometerSample, 250000);
    in.airspeed = _airspeed.true_airspeed_m_s;
    in.pitotValid = pitotValid(now) && !_airFilter.data().fallback;
    in.throttle = rsls::stickFraction(_stick.throttle);
    in.throttleValid = _stick.valid && std::isfinite(_stick.throttle) && net::fresh(now, _stick.timestamp, StickTimeout);
    in.centerPitchRad = _validSensor ? _zeroCal.raw.pitch : NAN;
    in.centerRollRad = _validSensor ? _zeroCal.raw.roll : NAN;
    in.pitotStuck = _airFilter.holdPitotStuck();
    in.armed = _armed.armed && !hardLock();
    in.stabilized = _nav == net::Nav::Stabilized;
    in.manual = _nav == net::Nav::Manual;
    in.landedValid = net::fresh(now, _landed.timestamp, 2000000);
    in.landed = in.landedValid && _landed.landed;
    bool auxiliary = false;
    if (_groundChannel) {
        input_rc_s rc{};
        auxiliary = _groundRcSub.copy(&rc) && net::fresh(now, rc.timestamp_last_signal, StickTimeout) &&
            !rc.rc_failsafe && !rc.rc_lost && _groundChannel <= rc.channel_count &&
            rc.values[_groundChannel-1] > 1750;
    }
    // [Chainwing Xin2] 物理通道与软件请求分开；Active 不接受软件回地面。
    _groundLock = auxiliary || (_softwareGroundLock && _takeoffIntegral.softwareLockAllowed(in));
    in.groundLock = _groundLock;
    _takeoffIntegral.update(in);
    if (!auxiliary && !_takeoffIntegral.softwareLockAllowed(in)) { in.groundLock = _groundLock = false; }
    _ground = _takeoffIntegral.groundOutput(in, _armed.armed);
    _pivotAllowed = _pivotEnabled && _groundChannel != _zeroCal.channel && auxiliary && in.throttleValid &&
        _throttleMaximum > 0.f &&
        in.landedValid && in.landed && _takeoffIntegral.phase() == rsls::TakeoffPhase::GroundRoll;
}

void RslsDualRateCtrl::updateLinks(uint64_t now)
{
    if (_receive.read(_snapshot)) { receiveZeroCal(); }
    _spanMailbox.read(_span);
    _links.update(_snapshot, _board, now);
    if (_board != 0) {
        const auto &master = _snapshot.latest[0];
        _freshMaster = net::fresh(now, master.time);
        const bool next = _freshMaster && master.time != _masterTime;
        if (next) {
            _masterMessage = master.value;
            _masterTime = master.time;
            _nav = master.value.flags.nav;
        }
        followerArming(now, next);
        if (!_freshMaster && !net::controlled(_nav)) { _nav = net::Nav::Disabled; }
    }
}

void RslsDualRateCtrl::updateReference(const rsls::Sensor &sensor, uint64_t now, bool slow)
{
    if (_board != 0) {
        _reference.mode = coreMode(_nav);
        const auto &ref = _masterMessage.reference;
        _reference.takeoffPhase = ref.takeoffPhase;
        _reference.attitude = rsls::rotation(ref.roll, ref.pitch, ref.heading);
        _reference.gyro = ref.gyro;
        _collective = ref.throttle;
        _groundLock = ref.thrustScale == .5f;
        _ground = _groundLock || ref.takeoffPhase == rsls::TakeoffPhase::GroundRoll || !_armed.armed;
        return;
    }

    _stickSub.update(&_stick);
    _accelerationSub.update(&_acceleration);
    const bool stickOk = _stick.valid && net::fresh(now, _stick.timestamp, StickTimeout);
    _nav = stickOk ? navMode(_vehicle.nav_state) : net::Nav::Disabled;
    _collective = stickOk ? rsls::effectiveThrottle(rsls::stickFraction(_stick.throttle), _throttleMaximum) : 0.f;
    _yawStick = stickOk ? stick(_stick.yaw) : 0.f;
    const float fy = net::fresh(now, _acceleration.timestamp, SensorTimeout) ? _acceleration.xyz[1] : 0.f;
    const auto &air = _airFilter.update(_airspeed.true_airspeed_m_s, pitotValid(now), !_ground && _armed.armed, fy, _tuning);
    updateTakeoffIntegral(now);
    if (!slow) { return; }

    rsls::Pilot p{};
    p.mode = coreMode(_nav);
    p.takeoffPhase = _takeoffIntegral.phase();
    p.roll = stickOk ? stick(_stick.roll) : 0.f;
    p.pitch = stickOk ? stick(_stick.pitch) : 0.f;
    p.yaw = _yawStick;
    p.armed = _armed.armed;
    p.ground = _ground;
    p.speed = air.slow;
    p.runwayPitch = _takeoffIntegral.runwayPitchRad();
    p.runwayWeight = _takeoffIntegral.runwayPitchWeight();
    _reference = _generator.update(p, sensor, _tuning);

    const auto a = rsls::euler(_reference.attitude);
    _broadcast.roll = _nav == net::Nav::Manual ? p.roll : a[0];
    _broadcast.pitch = _nav == net::Nav::Manual ? p.pitch : a[1];
    _broadcast.heading = a[2];
    _broadcast.measuredHeading = _zeroCal.raw.yaw;
    _broadcast.measuredYawRate = sensor.gyro[2];
    _broadcast.gyro = _reference.gyro;
    _broadcast.takeoffPhase = _groundLock ? rsls::TakeoffPhase::GroundRoll : p.takeoffPhase;
    _broadcast.throttle = _collective;
    _broadcast.airspeed = air.slow;
    _broadcast.aeroScale = air.qScale;
    _broadcast.thrustScale = _groundLock ? .5f : 1.f;
}

bool RslsDualRateCtrl::hardLock() const
{
	return _armed.lockdown || _armed.manual_lockdown || _armed.force_failsafe || _armed.in_esc_calibration_mode ||
	       _switches.kill_switch == manual_control_switches_s::SWITCH_POS_ON;
}

// [Chainwing Xin2] C0 发解锁意图，翼板分别否决；地面收齐四翼动力就绪才允许动力。
// 空中不把单翼掉线变成整机停桨，保留独立看门狗和最后一次明确的总动力否决。
void RslsDualRateCtrl::updateAuthority(uint64_t now)
{
    bool powerPermit = true;
    // [Chainwing Xin2] 地面跟随需持续通过本地否决；离地后丢包由独立看门狗接管。
    const bool peer = !_board || (_followerEnabled && _masterArmed && !_guard.inhibit &&
        (_freshMaster || net::controlled(_nav)) && (!(_span.reference.flags & wire2::Ground) || !_followDenied.load()));
    const auto &r = _span.reference;
    if (_board) {
        const bool fresh = net::fresh(now, r.time, wire2::MaxAge);
        if (fresh) {
            _ground = (r.flags & wire2::Ground) != 0;
            _groundLock = (r.flags & wire2::GroundLock) != 0;
            _masterPower = (r.flags & wire2::MotorPermit) && (r.flags & wire2::Armed);
        }
        if (!_masterArmed || !_armed.armed || hardLock()) { _masterPower = false; }
        powerPermit = _masterPower && (!_ground || (fresh && _freshMaster));
    } else if (_ground) {
        for (unsigned b=1; b<net::BoardCount; ++b) {
            const auto &node = _span.nodes[b];
            const auto &reply = _snapshot.latest[b];
            powerPermit &= rsls::ControlAuthority::groundPeerReady(now, node.time, reply.time, net::PeerDeadlineUs,
                node.health & wire2::SensorValid, node.health & wire2::MotorReady,
                reply.value.flags.armed, reply.value.flags.failsafe);
        }
    }
    const bool group = net::controlled(_nav) && !_ground && _links.ready() &&
        _watchdog.state() != rsls::WatchdogState::Failsafe;
    _authority = rsls::ControlAuthority::evaluate({hardLock(), _armed.armed, _armed.prearmed,
        _validSensor, _ioReady.load(), _nav != net::Nav::Disabled, peer, group, powerPermit,
        _publishFault.load(), _motorMaximum});
    _denied.store(_authority.denied);
}

// [Chainwing Xin2] 只注册本机跟随模式，不替换任何 PX4 内置模式，不申请执行器或强制解锁。
void RslsDualRateCtrl::unregisterFollower(uint64_t now)
{
    if (_checkId < 0) { return; }
    unregister_ext_component_s request{};
    request.timestamp = now;
    strncpy(request.name, "RSLS CAN follower", sizeof(request.name)-1);
    request.arming_check_id = _checkId;
    request.mode_id = _externalMode;
    request.mode_executor_id = -1;
    _unregister.publish(request);
    _checkId = _externalMode = -1;
    _registrationId = 0;
}

void RslsDualRateCtrl::followerMode(uint64_t now, uint32_t denied)
{
    if (!_followerEnabled) { unregisterFollower(now); return; }
    if (_checkId < 0) {
        register_ext_component_reply_s reply{};
        while (_registrationReply.update(&reply)) {
            if (reply.success && _registrationId && reply.request_id == _registrationId &&
                reply.arming_check_id >= 0 && reply.mode_id >= vehicle_status_s::NAVIGATION_STATE_EXTERNAL1 &&
                reply.mode_id <= vehicle_status_s::NAVIGATION_STATE_EXTERNAL8 &&
                strncmp(reply.name, "RSLS CAN follower", sizeof(reply.name)) == 0) {
                _checkId = reply.arming_check_id;
                _externalMode = reply.mode_id;
                PX4_INFO("RSLS native follower mode %d", int(_externalMode));
                break;
            }
        }
        if (_checkId < 0 && !_armed.armed && (!_registrationId || now-_registrationId >= 1000000)) {
            register_ext_component_request_s request{};
            request.timestamp = request.request_id = now;
            _registrationId = now;
            strncpy(request.name, "RSLS CAN follower", sizeof(request.name)-1);
            request.px4_ros2_api_version = register_ext_component_request_s::LATEST_PX4_ROS2_API_VERSION;
            request.register_arming_check = request.register_mode = true;
            _register.publish(request);
        }
        if (_checkId < 0) { return; }
    }
    arming_check_request_s check{};
    if (_armingRequest.update(&check)) {
        auto &reply = _armingReply;
        reply.timestamp = now;
        reply.request_id = check.request_id;
        reply.registration_id = _checkId;
        // [Chainwing Xin2] 已在空中的链路失效留给独立 Watchdog，不能切去需要本地 RC 的模式。
        // 禁止新解锁与继续执行局部降级是两件事；锁、姿态及发布故障不可豁免。
        constexpr unsigned linkOnly = rsls::FollowerGuard::Master | rsls::FollowerGuard::Reference |
            rsls::FollowerGuard::Watchdog | rsls::FollowerGuard::MasterVeto;
        reply.mode_req_prevent_arming = denied != 0;
        reply.can_arm_and_run = !denied || (_armed.armed && !(denied & ~linkOnly));
        reply.mode_req_angular_velocity = true;
        reply.mode_req_attitude = true;
        _reply.publish(reply);
    }
    if (!denied && _vehicle.system_id && !_armed.armed && _vehicle.nav_state != _externalMode &&
        now-_lastMode >= 700000) {
        vehicle_command_s cmd{};
        cmd.timestamp = now;
        cmd.command = vehicle_command_s::VEHICLE_CMD_SET_NAV_STATE;
        cmd.param1 = _externalMode;
        cmd.source_system = cmd.target_system = _vehicle.system_id;
        cmd.source_component = cmd.target_component = _vehicle.component_id;
        _commandPub.publish(cmd);
        _lastMode = now;
    }
}

void RslsDualRateCtrl::followerArming(uint64_t now, bool newMaster)
{
    const auto &r = _span.reference;
    const auto &flags = _masterMessage.flags;
    const auto arch = _tuning.mode == fp::Architecture::Distributed ? wire2::Distributed : wire2::Central;
    if (newMaster) { _masterArmed = flags.armed && flags.nav != net::Nav::Disabled; }
    const bool reference = net::fresh(now, r.time, wire2::MaxAge) && r.q > 0.f;
    const bool safety = _vehicle.safety_button_available && !_vehicle.safety_off;
    const bool commander = _vehicle.system_id && net::fresh(now, _vehicle.timestamp, ArmedTimeout) &&
        net::fresh(now, _armed.timestamp, ArmedTimeout);
    const uint32_t deny = _guard.check({
        _followerEnabled, _validSensor && net::fresh(now, _lastFastSample, GyroTimeout),
        hardLock() || safety, _freshMaster && _masterMessage.board == 0, reference,
        _profileValid && (r.flags & wire2::ArchitectureMask) == arch,
        _watchdog.state() == rsls::WatchdogState::Normal && _links.ready() && !_links.alert(),
        commander && _ioReady.load() && !_publishFault.load(),
        flags.failsafe || (flags.armed && !_masterArmed), newMaster,
        flags.armed, (r.flags & wire2::Armed) != 0, _armed.armed});
    _followDenied.store(deny);
    followerMode(now, deny);

    // [Chainwing Xin2] 失联不推断上锁。新鲜 C0 上锁立即撤输出，不等待 Commander 的应答。
    if (!_followerEnabled || !newMaster || !commander || (_lastArmRequest && now-_lastArmRequest < 200000)) {
        return;
    }
    const bool wantArm = !deny && _masterArmed && (r.flags & wire2::Armed) && _armed.ready_to_arm &&
        _checkId >= 0 && _vehicle.nav_state == _externalMode;

	if ((wantArm && !_armed.armed) || (!_masterArmed && _armed.armed)) {
		vehicle_command_s command{};
		command.timestamp = now;
		command.command = vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM;
		command.param1 = wantArm ? 1.f : 0.f;
		command.param2 = 0.f;
		command.target_system = _vehicle.system_id;
		command.target_component = _vehicle.component_id;
		command.source_system = _vehicle.system_id;
		command.source_component = _vehicle.component_id;
		command.from_external = false;
		_commandPub.publish(command);
		_lastArmRequest = now;
	}
}

void RslsDualRateCtrl::publishTakeoffIntegral(uint64_t sample, uint64_t now)
{
	rsls_integral_gate_status_s status{};
	status.timestamp = now;
	status.timestamp_sample = sample;
	status.last_resume_timestamp = _takeoffIntegral.lastResumeTimestamp();
	status.state = static_cast<uint8_t>(_takeoffIntegral.state());
	status.ground_altitude_m = _takeoffIntegral.groundAltitude();
	status.relative_altitude_m = _takeoffIntegral.relativeAltitude();
	status.true_airspeed_m_s = _takeoffInputs.pitotValid ? _takeoffInputs.airspeed : NAN;
	status.throttle = _takeoffInputs.throttleValid ? _takeoffInputs.throttle : NAN;
	status.debounce_s = _takeoffIntegral.debounceSeconds();
	status.resume_count = _takeoffIntegral.resumeCount();
	status.landing_reason = _takeoffIntegral.landingReason();
	status.baro_valid = _takeoffIntegral.barometerValid();
	status.pitot_valid = _takeoffInputs.pitotValid;
	status.throttle_valid = _takeoffInputs.throttleValid;
	status.armed = _board == 0 ? _takeoffInputs.armed : _authority.armed;
	status.stabilized = _board == 0 ? _takeoffInputs.stabilized : _nav == net::Nav::Stabilized;
	status.reported_landed = _takeoffInputs.landed;
	status.board_id = _board;
	status.takeoff_phase = static_cast<uint8_t>(_reference.takeoffPhase);
	_takeoffPub.publish(status);
}

// [Chainwing Xin2] 最低位为最后一次发布是否处于受控解锁态，剩余位为无符号代数。
void RslsDualRateCtrl::published(bool both, bool live)
{
    if (both) { _published.store(((_published.load() + 2u) & ~1u) | unsigned(live)); }
}

void RslsDualRateCtrl::publishLocked(uint64_t sample, uint64_t now)
{
	actuator_motors_s motors{};
	motors.timestamp = now;
	motors.timestamp_sample = sample;
	rsls::fillValues(motors.control, float(NAN));
	const bool sent = _motorPub.publish(motors);
	actuator_servos_s servos{};
	servos.timestamp = now;
	servos.timestamp_sample = sample;
	rsls::fillValues(servos.control, float(NAN));
	published(_servoPub.publish(servos) && sent, false);
}

bool RslsDualRateCtrl::laneLost(unsigned lane, uint64_t now) const
{
	for (unsigned b = 0; b < net::BoardCount; ++b) {
		if (b != _board && !net::fresh(now, _snapshot.laneTime[lane][b])) { return true; }
	}

	return false;
}

bool RslsDualRateCtrl::collectBoards(uint64_t slot, xn::Input &input, unsigned &age) const
{
#ifdef RSLS_XIN1_SITL
    if (_offlineSamples && _xin1Bus.snapshot(slot, input, age)) { return true; }
#endif
    const uint64_t now = hrt_absolute_time();
    if (!net::fresh(now, _span.cohort.time, wire2::MaxAge)) { return false; }
    for (unsigned b=1; b<net::BoardCount; ++b) {
        const auto &node = _span.cohort.nodes[b];
        const auto &g = node.gravity;
        input.boards[fp::WireToMeasurement[b]] = {
            ::atan2f(g[1], g[2]), ::atan2f(-g[0], ::hypotf(g[1],g[2])), asDouble(node.gyro)};
    }
    age = unsigned((now-_span.cohort.time)/3000u);
    (void)slot;
    return true;
}

void RslsDualRateCtrl::updateBattery(uint64_t sample)
{
    _batterySub.update(&_battery);
    // [Chainwing Xin2] 按发布时钟剔除超龄、未来与非有限值，不让陈旧的低压长期抬升推力。
    const bool valid = rsls::usableBattery(hrt_absolute_time(), _battery.timestamp, _battery.connected, _battery.voltage_v);
    float voltage = valid ? _battery.voltage_v : NAN;
    _busCurrent = valid && std::isfinite(_battery.current_a) && _battery.current_a >= 0.f ? _battery.current_a : NAN;
#ifdef RSLS_XIN1_SITL
    double simVoltage{}, simCurrent{};
    const bool freshPower = _xin1Bus.readPower(sample/3000, simVoltage, simCurrent);
    voltage = freshPower && simVoltage > 0. ? float(simVoltage) : NAN;
    _busCurrent = freshPower && std::isfinite(float(simCurrent)) && simCurrent >= 0. ? float(simCurrent) : NAN;
#else
    (void)sample;
#endif
    _batteryValid.store(std::isfinite(voltage));
    if (std::isfinite(voltage)) {
        _batteryFiltered = std::isfinite(_batteryFiltered) ? _batteryFiltered+.025f*(voltage-_batteryFiltered) : voltage;
    } else {
        _batteryFiltered = NAN;
    }
}

bool RslsDualRateCtrl::updateDistributed(xn::Input &in, const rsls::AirData &air, uint16_t slot, uint64_t now, bool slow)
{
    // [Chainwing Xin2] 仅新拍填充创新量，失配列保持零。
    auto &previous = _work.previous;
    previous.fill(0.f);
    uint8_t mask{};
    const uint16_t target = uint16_t(slot-1);
    const bool newSlot = slow && (!_localInnovation.time || _localInnovation.sequence != slot);
    if (newSlot) {
        for (unsigned b=0; b<net::BoardCount; ++b) {
            const auto &latest = _span.innovations[b];
            const auto &peer = latest.sequence == target ? latest : _span.previousInnovations[b];
            const auto &obs = b == _board ? _localInnovation : peer;
            if (obs.sequence != target || !net::fresh(now, obs.time, wire2::MaxAge)) { continue; }
            mask |= uint8_t(1u<<b);
            for (unsigned i=0; i<fp::StateCount[b]; ++i) {
                previous[fp::observationColumn(b,i)] = obs.values[i];
            }
        }
    }
    auto &local = _work.local;
    local.fill(0.f);
    if (!_newSls.updateDistributed(in, newSlot, air, _board, slot, previous, mask, _outerPI, _result, local)) {
        return false;
    }
    if (newSlot) {
        if (_board != 0) { local[5] = _result.motorDifference[net::Layout[_board].motor0]; }
        // [Chainwing Xin2] 缺上一拍新息时仍发送自己的新息以便重新成组，但不可续期整组舵量。
        _localInnovation = {slot, now, local};
        if (mask != 31) { _age.servoValid = false; return false; }
        _age.acceptSlow(slot, now);
    }
    return true;
}

void RslsDualRateCtrl::computeWing(const rsls::Sensor &sensor, uint64_t now, bool slow)
{
    if (_tuning.mode != fp::Architecture::Distributed) { return; }
    const auto &ref = _span.reference;
    const auto &cmd = _span.command;
    _controllerActive = false;
    const bool flying = _authority.group_allowed && (ref.flags & wire2::Controlled) && !(ref.flags & wire2::Ground) &&
        net::fresh(now, ref.time, wire2::MaxAge) && net::fresh(now, _masterTime, wire2::MaxAge);
    if (!flying) {
        if (_inFlight) { _newSls.reset(); _localInnovation = {}; }
        _inFlight = false;
        _age.servoValid = false;
        return;
    }
    _inFlight = true;
    // [Chainwing Xin2] 清空工作输入，防止未收到的通道继承前一拍。
    auto &in = _work.input;
    in = {};
    const auto a = rsls::euler(sensor.attitude);
    const auto &center = _masterMessage.innovation;
    in.boards[fp::WireToMeasurement[_board]] = {a[0],a[1],asDouble(sensor.gyro)};
    in.boards[fp::WireToMeasurement[0]] = {center[0],center[1],{center[2],center[3],center[4]}};
    for (unsigned b=1; b<net::BoardCount; ++b) {
        if (b == _board) { continue; }
        const auto &node = _span.nodes[b];
        if (!net::fresh(now, node.time, wire2::MaxAge) || !(node.health & wire2::SensorValid)) { return; }
        const auto &g = node.gravity;
        in.boards[fp::WireToMeasurement[b]] = {
            ::atan2f(g[1],g[2]), ::atan2f(-g[0],::hypotf(g[1],g[2])), asDouble(node.gyro)};
    }
    in.rollReference = ref.roll;
    in.pitchReference = ref.pitch;
    in.desiredRatesFrd = asDouble(ref.rates);
    auto &air = _work.air;
    air = {};
    air.qScale = ref.q;
    // [Chainwing Xin2] 缺少同序动压时不以名义值续期实际舵基值。
    if (!(cmd.invQ > 0.f) || !std::isfinite(cmd.invQ) || cmd.sequence != ref.sequence || !net::fresh(now, cmd.time, wire2::MaxAge)) { return; }
    air.qSlow = 1.f / cmd.invQ;
    // [Chainwing Xin2] 实板和仿真使用同一慢拍寿命；本地创新量的发布不依赖解算已完整。
    const bool solved = updateDistributed(in, air, ref.sequence, now, slow);
    _controllerActive = _age.usable(solved, now, fp::slowUs(_tuning.mode));
}

void RslsDualRateCtrl::computeGroup(const rsls::Sensor &sensor, uint64_t sample, uint64_t now, bool slow)
{
    const uint64_t slot = sample / 3000;
    const auto a = rsls::euler(sensor.attitude);
#ifdef RSLS_XIN1_SITL
    if (_offlineSamples && _validSensor) { _xin1Bus.publish(fp::WireToMeasurement[_board], slot, {a[0],a[1],asDouble(sensor.gyro)}, asDouble(sensor.velocity)); }
#endif
    if (_board != 0) { computeWing(sensor, now, slow); return; }
    if (_validSensor) { _groundYawHistory.push(now,sensor.gyro[2]); }

    _controllerActive = false;
    _airSlotValid = false;
    if (!_authority.armed) {
        if (_inFlight) { _newSls.reset(); _outerPI = {}; _localInnovation = {}; }
        _inFlight = false;
        _motorMixer.reset();
        _group = {};
        _age = {};
        _resumeHold = false;
        return;
    }
    // [Chainwing Xin2] 组控退出时立即撤销许可，即使下一拍链路恢复也要等新慢解。
    const bool flying = _authority.group_allowed;
    if (!flying) { _age.servoValid = false; }
    if (!flying && _inFlight) { _newSls.reset(); _outerPI = {}; _localInnovation = {}; }
    _inFlight = flying;
    const auto &air = _airFilter.data();
    _airDown = sensor.velocity[2];
    _airTas = _airspeed.true_airspeed_m_s;
    // [Chainwing Xin2] 清空工作输入，防止未收到的通道继承前一拍。
    auto &in = _work.input;
    in = {};
    in.velocityFrd = asDouble(sensor.velocity);
    unsigned age = 0;
    const bool available = collectBoards(slot, in, age);
    auto &motors = _work.demand;
    motors = {};
    motors.collective = _collective;
    motors.yaw = _yawStick;
    motors.slowSpeed = air.slow;
    motors.armed = _authority.motors_allowed;
    motors.pivotAllowed = _pivotAllowed;
    motors.ground = _ground;
    // [Chainwing Xin2] 地面反馈直接取本机陀螺，低油门增推必须有真实接地与有效驾驶输入。
    motors.yawRate = sensor.gyro[2];
    motors.taxiAllowed = _takeoffInputs.landedValid && _takeoffInputs.landed && _takeoffInputs.throttleValid &&
        _takeoffIntegral.phase() == rsls::TakeoffPhase::GroundRoll;
    if (_ground) {
        for (unsigned b=1; b<net::BoardCount; ++b) {
            const auto &node = _span.nodes[b];
            float center{};
            if (net::fresh(now,node.time,wire2::MaxAge) && (node.health & wire2::SensorValid) &&
                _groundYawHistory.at(node.time,center)) {
                motors.relativeYawRates[b-1] = node.gyro[2]-center;
            } else {
                motors.wingRateMask &= ~(1u<<(b-1));
            }
        }
    }

    if (flying && available) {
        in.boards[fp::WireToMeasurement[0]] = {a[0], a[1], asDouble(sensor.gyro)};
        const auto ref = rsls::euler(_reference.attitude);
        // [Chainwing Xin2] 两架构共用参考加积分上界，避免仅限制杆量、积分却能继续越界。
        _outerPI.reserveBank(ref[0], rsls::radians(_tuning.maxBankDeg));
        in.rollReference = ref[0];
        in.pitchReference = ref[1];
        in.desiredRatesFrd = asDouble(_reference.gyro);
        // [Chainwing Xin2] 复飞保持请求跨快拍保留，直到第一次真正执行积分的慢拍。
        if (slow) {
            const auto state = _takeoffIntegral.takeSlowState();
            _resumeHold |= state == rsls::TakeoffIntegralGate::State::LandingHold &&
                _takeoffIntegral.phase() == rsls::TakeoffPhase::Active;
        }
        in.holdEta = _takeoffIntegral.holdIntegral(_integralGateEnabled, _resumeHold);
#ifdef RSLS_XIN1_SITL
        _airSlotValid = _tuning.airSlot && _xin1Bus.readAirspeed(slot - age, in.velocityFrd[2], in.airspeed);
#endif
        if (!_airSlotValid) { in.airspeed = pitotValid(now) ? double(_airspeed.true_airspeed_m_s) : 0.; }
        _airDown = in.velocityFrd[2];
        _airTas = in.airspeed;
        _controllerActive = _tuning.mode == fp::Architecture::Distributed ?
            updateDistributed(in, air, _spanSeq, now, slow) :
            _newSls.update(in, slow, air, _tuning, _outerPI, _result);
        if (_controllerActive && slow) {
            if (_tuning.mode == fp::Architecture::Central) { _age.acceptSlow(_spanSeq, now); }
            _resumeHold = false;
        }
        _controllerActive = _age.usable(_controllerActive, now, fp::slowUs(_tuning.mode));
        if (_controllerActive) {
            for (auto port : fp::Servo) { _group[port] = _result.servoBase[port]; }
            _broadcast.roll = ref[0] + _outerPI.eta[0];
            _broadcast.pitch = ref[1] + _outerPI.eta[1];
            _sampleAge = age * 3000;
            for (unsigned i=0; i<fp::Motor.size(); ++i) { motors.difference[i] = _result.motorDifference[fp::Motor[i]]; }
            if (_tuning.mode == fp::Architecture::Distributed) {
                for (unsigned b=1; b<net::BoardCount; ++b) {
                    const auto port = net::Layout[b].motor0;
                    const auto &obs = _span.innovations[b];
                    const auto wanted = uint16_t(_spanSeq-(slow ? 1 : 2));
                    const auto &previous = obs.sequence == wanted ? obs : _span.previousInnovations[b];
                    for (unsigned i=0; i<fp::Motor.size(); ++i) {
                        if (fp::Motor[i] == port) {
                            motors.difference[i] = previous.sequence == wanted && net::fresh(now, previous.time, wire2::MaxAge) ?
                                previous.values[5] : fp::RearWing.trim[port];
                        }
                    }
                }
                float mean = 0.f;
                for (float demand : motors.difference) { mean += demand / 6.f; }
                for (float &demand : motors.difference) { demand -= mean; }
            }
        }
    } else if (flying) {
        ++_missedSamples;
    }
    // [Chainwing Xin2] 只在空中组控正常且有可信空速时启用桨效保护。
    motors.coordinated = _controllerActive && pitotValid(now) && !air.fallback;
    motors.voltage = _tuning.sharedVoltage ? _batteryFiltered : NAN;
    _motorResult = _motorMixer.step(motors, _tuning);
    for (unsigned i=0; i<fp::Motor.size(); ++i) { _group[fp::Motor[i]] = _motorResult.output[i]; }
    // [Chainwing Xin2] 电机刷新独立计时，不给慢舵续命。解算失败只能走局部路径。
    _age.motor(now, _authority.motors_allowed);
    if (!_controllerActive) {
        for (auto p : fp::Servo) { _group[p] = NAN; }
    }
#ifdef RSLS_XIN1_SITL
    if (_offlineSamples) { _xin1Bus.writeCommand(slot, _group); }
#endif
}

void RslsDualRateCtrl::publishActuators(const rsls::Sensor &sensor, uint64_t sample, uint64_t now, bool slow)
{
    (void)slow;
    // [Chainwing Xin2] 不复用前一次解锁周期的舵基值、滑翔锚点或执行量。
    if (!_authority.servos_allowed) {
        _age = {};
        _glide = {};
        _lastMotor = {};
        _lastServo = {};
        _lastDemand = {};
        publishLocked(sample, now);
        return;
    }

    xn::Actuators group = _group;
    bool haveServo = !_board && _controllerActive;
    bool haveMotor = !_board && _age.motorFresh(now, GyroTimeout);
    const wire2::Reference &latest = _span.reference;
    const wire2::Command &command = _span.command;
    const auto &ref = command.sequence == latest.sequence ? latest : _span.previousReference;
    const bool haveRef = net::fresh(now, ref.time, wire2::MaxAge);
    if (_board && haveRef && command.sequence == ref.sequence && net::fresh(now, command.time, wire2::MaxAge)) {
        // [Chainwing Xin2] 同序配对，禁止新一拍否决后回用旧的地面动力或解算。
        haveMotor = (ref.flags & wire2::MotorPermit) && (ref.flags & wire2::Armed) &&
            (!_ground || (ref.sequence == latest.sequence && (ref.flags & wire2::Ground)));
        _age.motor(command.time, haveMotor);
        haveMotor = _age.motorFresh(now, wire2::MaxAge);
        if (_tuning.mode == fp::Architecture::Central) {
            if (ref.flags & wire2::SolutionValid) { _age.acceptSlow(ref.sequence, ref.time); }
            else { _age.servoValid = false; }
        }
        haveServo = (ref.flags & wire2::SolutionValid) && (latest.flags & wire2::SolutionValid) &&
            !(ref.flags & wire2::Ground) && _age.servoFresh(now, fp::slowUs(_tuning.mode)) &&
            (_tuning.mode == fp::Architecture::Central || _controllerActive);
        for (unsigned j=0; j<2; ++j) {
            const auto port = fp::BoardServo[_board][j];
            if (_tuning.mode == fp::Architecture::Distributed) {
                group[port] = _controllerActive ? _result.servoBase[port] : NAN;
            } else {
                group[port] = ref.flags & wire2::SolutionValid ? command.servo[j] : NAN;
            }
        }
        group[net::Layout[_board].motor0] = command.motor;
    }
    const auto &map = net::Layout[_board];
    const auto &w = _watchdog.params();
    const auto attitude = rsls::euler(sensor.attitude);
    const float trimPitch = rsls::trimPitch();
    const auto mode = coreMode(_nav);
    const float blend = 1.f - _watchdog.alpha();
    const bool healthy = _watchdog.state() != rsls::WatchdogState::Failsafe;
    const bool useGroup = _authority.group_allowed && haveServo;
    const float scale = _board == 0 ? _airFilter.data().qScale : (haveRef ? ref.q : 1.f);
    const auto &master = _masterMessage.reference;
    const float manualRoll = _board == 0 ? stick(_stick.roll) : master.roll;
    const float manualPitch = _board == 0 ? stick(_stick.pitch) : master.pitch;
    _fastGap = 0.f;
    _satMask = 0U;
    actuator_servos_s servos{};
    actuator_motors_s motors{};
    servos.timestamp = motors.timestamp = now;
    servos.timestamp_sample = motors.timestamp_sample = sample;
    rsls::fillValues(servos.control, float(NAN));
    rsls::fillValues(motors.control, float(NAN));
    {
        for (unsigned j = 0; j < 2; ++j) {
            const unsigned port = fp::BoardServo[_board][j];
            const auto sign = fp::ServoSign[port];
            const float trim = _ground ? 0.f : rsls::trimActuator(port);
            float raw{}, target{};
            const auto referenceRates = _board == 0 || !haveRef ? _reference.gyro : ref.rates;
            const auto desired = _ground || !healthy ? rsls::Vec<3>{} : referenceRates;
            float fast = rsls::localFeedback(_board, port, sensor.gyro, desired);
            if (mode == rsls::Mode::Manual) {
                raw = trim - 20.f * (float(sign[0])*manualRoll + float(sign[1])*manualPitch);
                fast = 0.f;
            } else if (_ground) {
                raw = _board == 0 ? fast : _tuning.groundOuterDamping * fast;
            } else {
                const float kp = _board == 0 ? w.c0Roll : w.wingRoll;
                const float kq = _board == 0 ? w.c0Pitch : w.wingPitch;
                const float limit = _board == 0 ? w.c0Limit : w.wingLimit;
                const float sas = _board == 0 ? w.sasC0 : w.sasWing;
                const float center = clampValue(sign[0]*kp*attitude[0] + sign[1]*kq*(attitude[1]-trimPitch), -limit, limit);
                const float oldSlow = !healthy ?
                    (_lastDemand[j]-trim) * (_watchdog.alpha()/rsls::maxValue(.001f, _watchdog.tripAlpha())) : 0.f;
                const float base = useGroup && std::isfinite(group[port]) ? float(group[port]) : trim;
                // [Chainwing Xin2] 恢复从完整降级端点淡入，参考速率、本地阻尼和回中同时过渡。
                if (_watchdog.state() == rsls::WatchdogState::Recovery) {
                    const float local = rsls::localFeedback(_board, port, sensor.gyro, rsls::Vec<3>{});
                    raw = rsls::restoreServo(trim + scale*local*sas + center, base + scale*fast, _watchdog.alpha());
                    fast = rsls::restoreServo(local*sas, fast, _watchdog.alpha());
                } else if (healthy) {
                    raw = base + scale*fast;
                } else {
                    raw = trim + oldSlow + scale*fast*(1.f+blend*(sas-1.f)) + blend*center;
                }
                if (healthy) { _lastDemand[j] = useGroup ? raw - scale*fast : trim; }
            }
            _localFast[j] = fast;
            target = clampValue(raw, -fp::ServoLimit, fp::ServoLimit);
            _fastGap = rsls::maxValue(_fastGap, std::fabs(raw-target));
            if (raw != target) { _satMask |= 1u << port; }
            _lastServo[j] += clampValue(target-_lastServo[j], -fp::ServoStep, fp::ServoStep);
            servos.control[j] = servoNorm(_lastServo[j]);
        }
    }
    if (_authority.motors_allowed) {
        const float v = _batteryFiltered;
        const float localScale = rsls::voltageScale(v, _tuning.voltageCompensation && !_tuning.sharedVoltage);
        for (unsigned j=0; j<(_board == 0 ? 2u : 1u); ++j) {
            const unsigned port = j == 0 ? map.motor0 : map.motor1;
            // [Chainwing Xin2] 统一在最终占空比域做滑翔与恢复，锚点绝不再乘电压系数。
            const float u = haveMotor && std::isfinite(group[port]) ? float(group[port]) : (_ground ? 0.f : _collective);
            float duty = localScale * u;
            if (_board && !_ground) {
                duty = _glide.step(duty, _lastMotor[j], w.glideThrottle, _watchdog.wingGlideMix(_phase),
                    _watchdog.state() == rsls::WatchdogState::Recovery, _watchdog.alpha());
            } else { _glide = {}; }
            // [Chainwing Xin2] 原地与带油转向同样禁止本地电压补偿突破地面上限。
            const float upper = _ground ? rsls::minValue(u, _motorMaximum) : _motorMaximum;
            motors.control[j] = _lastMotor[j] = clampValue(duty, 0.f, upper);
        }
    } else {
        _lastMotor = {};
        _glide = {};
    }
    // [Chainwing Xin2] 计算中途若被独立监视器否决，恢复执行时也只能发布锁定值。
    if (_publishFault.load()) { publishLocked(sample, now); return; }
    // [Chainwing Xin2] 两个话题均成功才更新心跳，单边失败不续命。
    // [Chainwing Xin2] 首次受控写入前就启用观察。部分发布失败不前移高位成功代数。
    if (_authority.armed) { _published.store(_published.load() | 1u); }
    const bool servoSent = _servoPub.publish(servos);
    if (_publishFault.load()) { publishLocked(sample, now); return; }
    const bool motorSent = _motorPub.publish(motors);
    published(servoSent && motorSent, _authority.armed);
}

void RslsDualRateCtrl::sendSlow(const rsls::Sensor &sensor)
{
    // [Chainwing Xin2] 组帧空间归此实例，SPSC 仍按值传给 I/O 线程。
    auto &m = _work.message;
    m = {};
    m.board = _board;
    if (_board == 0) {
        m.seq = _seq++;
        m.reference = _broadcast;
    } else {
        if (!_masterTime) { return; }
        m.seq = _freshMaster ? _masterMessage.seq : uint8_t(_lastWingSeq + 1);
        if (_haveWingSeq && m.seq == _lastWingSeq) { return; }
        _lastWingSeq = m.seq;
        _haveWingSeq = true;
    }
    m.flags.nav = _nav;
    m.flags.armed = _authority.armed;
    m.flags.failsafe = _watchdog.localFlag();
    if (_validSensor) {
        const auto a = rsls::euler(sensor.attitude);
        m.innovation[0] = a[0];
        m.innovation[1] = a[1];
        for (unsigned i = 0; i < 3; ++i) { m.innovation[2+i] = sensor.gyro[i]; }
    }
    if (_zeroCal.ready && !m.flags.armed) {
        if (_board == 0) { rsls::zerocal::overlayReference(m, _zeroCal.outgoing); }
        else { rsls::zerocal::overlayReport(m, _zeroCal.reply); }
    }
    auto &fastFrames = _work.frames;
    fastFrames.count = 0;
    uint16_t slot{};
    if (_board == 0) {
        slot = _spanSeq++;
        wire2::Reference r{};
        r.sequence = slot;
        r.roll = _broadcast.roll;
        r.pitch = _broadcast.pitch;
        r.q = _airFilter.data().qScale;
        r.rates = _broadcast.gyro;
        r.flags = (m.flags.armed ? wire2::Armed : 0) | (_ground ? wire2::Ground : 0) |
            (net::controlled(_nav) ? wire2::Controlled : 0) | (_controllerActive ? wire2::SolutionValid : 0) |
            // [Chainwing Xin2] 解锁与动力分开广播，无许可的翼板不能用总油门自行补位。
            (_groundLock ? wire2::GroundLock : 0) | (_authority.motors_allowed ? wire2::MotorPermit : 0);
        // [Chainwing Xin2] 认证 C0 角色与架构。硬锁、假上锁、失效传感器均不形成有效上锁沿。
        if (_profileValid && _validSensor && _ioReady.load() && !_publishFault.load() &&
            !hardLock() && net::fresh(hrt_absolute_time(), _armed.timestamp, ArmedTimeout) &&
            (!_armed.armed || _authority.armed)) {
            r.flags |= _tuning.mode == fp::Architecture::Distributed ? wire2::Distributed : wire2::Central;
        }
        r.calibration = static_cast<uint8_t>(_zeroCal.outgoing.command);
        wire2::references(fastFrames, r);
        for (unsigned b=1; b<net::BoardCount; ++b) {
            const auto &p = net::Layout[b];
            fastFrames.frames[fastFrames.count++] = wire2::command(b, slot, _group[p.servo0], _group[p.servo1],
                _group[p.motor0], _airFilter.data().invQSlow, _ground);
        }
    } else {
        slot = _span.reference.time ? _span.reference.sequence : m.seq;
        // During a bilateral outage no new C0 slot exists. Do not transmit stale fields.
        if (_haveSpanWing && slot == _lastSpanWing) { return; }
        _haveSpanWing = true;
        _lastSpanWing = slot;
        const auto &gravity = sensor.attitude[2];
        const uint8_t saturations = uint8_t((_satMask >> fp::BoardServo[_board][0]) & 3u);
        // [Chainwing Xin2] 只报告本机就绪，不能等待总许可而造成循环依赖。
        const bool ready = _authority.armed && _freshMaster && _motorMaximum > 0.f && !_watchdog.localFlag();
        const uint8_t health = (_validSensor ? wire2::SensorValid : 0) | (ready ? wire2::MotorReady : 0);
        wire2::observations(fastFrames, _board, slot, gravity, sensor.gyro, saturations, health);
    }
    if (_tuning.mode == fp::Architecture::Distributed && _authority.group_allowed && _inFlight &&
        net::fresh(hrt_absolute_time(), _localInnovation.time, fp::slowUs(_tuning.mode)) && _localInnovation.sequence == slot) {
        wire2::innovations(fastFrames, _board, slot, _localInnovation.values);
    }
    if (m.seq % 4 == 0) {
        fastFrames.frames[fastFrames.count++] = wire2::power(_board,slot,_batteryFiltered,_busCurrent,
            // [Chainwing Xin2] 电源记录原有告警字节的低两位标明电压或电流无效。
            uint8_t((!_batteryValid.load() ? 1u : 0u) | (!std::isfinite(_busCurrent) ? 2u : 0u)));
    }
    const auto packet=net::fd::pack(m,slot,fastFrames);
    if (!packet.count || !_transmit.push(packet)) { _txDrops.fetch_add(1); }
#if defined(__linux__)
    else { _txWake.notify(); }
#endif
}
void RslsDualRateCtrl::diagnostics(const rsls::Sensor &sensor, uint64_t sample, uint64_t start)
{
    const uint64_t now = hrt_absolute_time();
    const auto &air = _airFilter.data();
    const auto &wire = _board == 0 ? _broadcast : _masterMessage.reference;
    const auto angles = rsls::euler(_reference.attitude);
#ifndef RSLS_XIN1_SITL
    if (_armed.armed && _batteryValid.load() && now - _lastBatteryWarning >= 5000000 &&
        (_busCurrent > (_board == 0 ? 65.f : 38.f) ||
         (_battery.voltage_v > 0.f && _battery.voltage_v < 19.2f))) {
        mavlink_log_warning(&_zeroCal.mavlinkLog, "RSLS battery alert on board %u", unsigned(_board));
        _lastBatteryWarning = now;
    }
#endif
    rsls_ctrl_status_s status{};
    status.timestamp = now;
    status.timestamp_sample = sample;
    status.exec_time_us = executionClockUs() - start;
    status.board_id = _board;
    status.nav_mode = static_cast<uint8_t>(_nav);
    status.wd_state = static_cast<uint8_t>(_watchdog.state());
    status.outer_fade_alpha = _watchdog.alpha();
    status.s_aero = wire.aeroScale;
    status.s_thr = 1.f;
    status.effective_throttle = _collective;
    status.schedule_airspeed_m_s = _board == 0 ? air.slow : wire.airspeed;
    status.schedule_pitch_rad = angles[1];
    status.schedule_bank_rad = angles[0];
    status.roll_reference_rad = angles[0];
    status.pitch_reference_rad = angles[1];
    status.reference_valid = _validSensor && (_board == 0 || _freshMaster);
    status.reference_seq = _board == 0 ? uint8_t(_seq - 1) : _lastWingSeq;
    status.common_heading_reference_rad = wire.measuredHeading;
    status.yaw_heading_rate_c0_rad_s = wire.measuredYawRate;
    status.yaw_heading_extrap_rad = wire.measuredHeading;
    status.yaw_ekf_rad = _zeroCal.raw.yaw;
    status.yaw_common_rad = _zeroCal.effective.yaw;
    status.roll_error_rad = rsls::euler(sensor.attitude)[0] - angles[0];
    rsls::copyRange(sensor.gyro.begin(), sensor.gyro.end(), status.yaw_gyro_rad_s);
    rsls::copyRange(sensor.velocity.begin(), sensor.velocity.end(), status.velocity_frd);
    rsls::copyRange(_reference.gyro.begin(), _reference.gyro.end(), status.rate_ref_body_c0);
    status.velocity_observation_valid_mask = _velocityObservationMask;
    status.velocity_observation_valid = _velocityObservationMask ==
        (rsls::AirBaroVelocity::Forward | rsls::AirBaroVelocity::DownBody);
    status.armed = _authority.armed;
    status.saturated = _satMask != 0;
    status.differential_scale = _motorResult.differentialScale;
    status.integral_hold_mask = _result.integralHoldMask;
    for (unsigned i=0; i<2; ++i) {
        status.u_fast[i] = _localFast[i];
        status.u_rsls[i] = _lastServo[i];
        status.eta[i] = _result.eta[i];
    }
    status.xin1_active = _controllerActive;
    status.xin1_tail_scale = 1.f; // Neutral compatibility value for existing log readers.
    status.xin1_sample_age_us = _sampleAge;
    status.xin1_missed_samples = _missedSamples;
    _ctrlPub.publish(status);

    rsls_can_status_s can{};
    can.timestamp = now;
    can.board_id = _board;
    can.seq = status.reference_seq;
    can.can1_lost = laneLost(0, now);
    can.can2_lost = laneLost(1, now);
    can.can_miss_count = _watchdog.misses();
    can.can_ok_count = _watchdog.goodTicks();
    can.rx_transport_error_count = _rxDrops.load();
    can.rx_reassembly_drop_count = _snapshot.dropped;
    can.rx_duplicate_count = _snapshot.duplicates + _span.duplicates;
    can.rx_drop_count = can.rx_transport_error_count + can.rx_reassembly_drop_count;
    can.tx_drop_count = _txDrops.load();
    can.heartbeat_mask = _links.mask();
    can.primary_failover = _canMode.load() == 1 && _txLane.load() == 1;
    _canPub.publish(can);

    if (_board == 0) {
        rsls_xin1_status_s x{};
        x.timestamp = now;
        x.timestamp_sample = sample;
        x.body_down_airspeed_m_s = _airDown;
        x.true_airspeed_m_s = _airTas;
        x.eta[0] = _result.eta[0];
        x.eta[1] = _result.eta[1];
        x.q_scale = air.qScale;
        x.t2_scale = 1.f;
        x.pitch_reference_rad = angles[1];
        x.runway_pitch_weight = _takeoffIntegral.runwayPitchWeight();
        x.sample_age_us = _sampleAge;
        x.integral_hold_mask = _result.integralHoldMask;
        x.takeoff_phase = static_cast<uint8_t>(_takeoffIntegral.phase());
        x.active = _controllerActive;
        x.air_observation_valid = _airSlotValid;
        x.slow_tick = true;
        x.fy_norm = air.fyNorm;
        x.q_slow = air.qSlow;
        x.du_sat_max = _fastGap;
        x.sat_mask = _satMask;
        x.airmode_lift = _motorResult.lift;
        x.decoder_wg = _result.decoderWeight;
        x.est_bus_current = _busCurrent;
        x.ground_mode = _armed.armed && _ground;
#ifdef RSLS_XIN1_SITL
        x.ground_diag_valid = _motorResult.groundDiagValid;
        for (unsigned i=0; i<4; ++i) {
            x.ground_rate[i] = _motorResult.forwardRate[i];
            x.ground_angle[i] = _motorResult.forwardAngle[i];
            x.ground_scale[i] = _motorResult.groundScale[i];
        }
        for (unsigned b=0; b<fp::BoardCount; ++b) {
            for (unsigned j=0; j<2; ++j) {
                x.slow_servo_deg[2*b+j] = _result.servoBase[fp::BoardServo[b][j]];
            }
        }
#endif
        x.air_idle_active = _motorResult.idleActive;
        x.sw_gnd_lock = _groundLock;
        x.pitot_fallback = air.fallback;
        x.can_fault_mask = uint8_t(can.can1_lost) | (uint8_t(can.can2_lost) << 1) | (uint8_t(can.primary_failover) << 2);
        _xin1StatusPub.publish(x);
    }
}

void RslsDualRateCtrl::Run()
{
    const uint64_t executionStart = executionClockUs();
    const uint64_t start = hrt_absolute_time();
    if (should_exit()) {
        if (_gyroRegistered) {
            _gyro.unregisterCallback();
            _gyroRegistered = false;
            publishLocked(_lastFastSample, start);
        }
        // [Chainwing Xin2] 正常退出还原注册槽，不残留第二个外部跟随模式。
        unregisterFollower(start);
        _ioStop.store(true);
        if (_ioRunning.load()) { ScheduleDelayed(2000); return; }
        ScheduleClear();
        exit_and_cleanup();
        return;
    }

    ScheduleDelayed(GyroTimeout);
    // [Chainwing Xin2] 工作队列回调只保留引用，传感器临时值驻实例内。
    auto &angular = _work.angular;
    if (!_gyro.update(&angular) || angular.timestamp_sample <= _lastFastSample) {
        if (!net::fresh(start, _lastFastSample, GyroTimeout)) { publishLocked(_lastFastSample, start); }
        return;
    }
#if !defined(__PX4_NUTTX)
    if (_simClockPhased) {
        constexpr uint64_t offset[]{0,6000,6000,7000,8000};
        unsigned phase{};
        const auto period = fp::slowUs(_tuning.mode);
        const auto shift = period == 6000 && _board ? 3000u : offset[_board];
        if (!_simSlots.accept((angular.timestamp_sample+period-shift)/3000, phase, fp::ratio(_tuning.mode))) { return; }
        _phase = phase;
    } else
#endif
    {
        if (_lastFastSample && angular.timestamp_sample - _lastFastSample < 2700) { return; }
        if (_board != 0 && net::fresh(start, _span.reference.time, wire2::MaxAge)) {
            _spanClock.align(_span.reference.time, _board, fp::slowUs(_tuning.mode));
        }
        if (_board != 0 && _spanClock.locked()) {
            const unsigned phase = _spanClock.phase(angular.timestamp_sample);
            if (_lastFastSample && phase == _phase && angular.timestamp_sample-_lastFastSample < 4500u) { return; }
            _phase = phase;
        } else {
            _phase = (_phase + 1u) % fp::ratio(_tuning.mode);
        }
    }

    _lastFastSample = angular.timestamp_sample;
    _armedSub.update(&_armed);
    _switchSub.update(&_switches);
    _vehicleSub.update(&_vehicle);
    const bool freshArming = net::fresh(hrt_absolute_time(), _armed.timestamp, ArmedTimeout);
    if (!freshArming) { _armed.armed = _armed.prearmed = false; }
    // [Chainwing Xin2] 失去解锁订阅不等于确认上锁，不能借此清除发布故障。
    else if (!_armed.armed && _publishFault.load()) { _publishFault.store(false); }
    parameter_update_s update{};
    if (_parameterSub.update(&update)) {
        _softwareGroundLock = flag("RSLS_GND_LOCK", false);
        _parametersPending = true;
    }
    // A lost arming message is not a confirmed disarm. Keep pending updates
    // until Commander reports disarmed, even if no further parameter changes.
    if (_parametersPending && freshArming && !_armed.armed) {
        parameters();
        _parametersPending = false;
    }
    auto &sensor = _work.sensor;
    sensor = {};
    _validSensor = readSensor(sensor, angular, start);
    const uint64_t now = hrt_absolute_time();
    const bool slow = _phase == 0;
    updateLinks(now);
    updateReference(sensor, now, slow);
    updateBattery(angular.timestamp_sample);
    if (_canMode.load() == 1 && _txLane.load() == 0) {
        for (unsigned b = 0; b < net::BoardCount; ++b) {
            if (b == _board || (_board != 0 && b != 0)) { continue; }
            // [Chainwing Xin2] CRC、完整重组与序号去重之后的对端到达时刻，覆盖 t=0 冷启。
            if (_laneSelector[b].backup(now, _snapshot.laneTime[0][b], _snapshot.laneTime[1][b])) {
                _txLane.store(1);
                break;
            }
        }
    }
    if (slow) {
        const bool controlReceived = _board == 0 ? net::fresh(now, _span.cohort.time, wire2::MaxAge) :
            net::fresh(now, _span.reference.time, wire2::MaxAge);
        if (_armed.armed && net::controlled(_nav)) {
            const auto t = _board == 0 ? _span.cohort.time : _span.reference.time;
            const bool expired = t && now >= t && now-t >= 60000u;
            _watchdog.update(_links.ready() && controlReceived, _links.alert(), expired, now);
        } else { _watchdog.reset(); }
        updateZeroCal(sensor, now);
    }
    updateAuthority(now);
    computeGroup(sensor, angular.timestamp_sample, now, slow);
    publishActuators(sensor, angular.timestamp_sample, now, slow);
    if (slow) {
        sendSlow(sensor);
        diagnostics(sensor, angular.timestamp_sample, executionStart);
        if (_board == 0 || _reference.takeoffPhase != rsls::TakeoffPhase::Disabled) {
            publishTakeoffIntegral(angular.timestamp_sample, now);
        }
        publishZeroCal(angular.timestamp_sample, now);
    }
    _ticks.fetch_add(1);
}
int RslsDualRateCtrl::task_spawn(int, char *[])
{
	const int32_t board = parameter<int32_t>("RSLS_BOARD_ID", 0);

	if (board < 0 || board >= int32_t(net::BoardCount)) {
		PX4_ERR("RSLS_BOARD_ID must be in 0..4");
		return PX4_ERROR;
	}

	auto *instance = new RslsDualRateCtrl(board);

	if (!instance) { return PX4_ERROR; }

	_object.store(instance);
	_task_id = task_id_is_work_queue;

	if (instance->init()) { return PX4_OK; }

	delete instance;
	_object.store(nullptr);
	_task_id = -1;
	return PX4_ERROR;
}

int RslsDualRateCtrl::custom_command(int, char *[])
{
	return print_usage("unknown command");
}

int RslsDualRateCtrl::print_status()
{
	PX4_INFO("board %u | MODE %u | gyro callbacks %u | CAN I/O %s | TX drops %u",
		 _board, _activeMode.load(), _ticks.load(), _ioReady.load() ? "ready" : "unavailable", _txDrops.load());
    // [Chainwing Xin2] 无需改变既有 ULog 布局即可核查拒绝位图、供电和独立心跳。
    // [Chainwing Xin2] 拒绝位含义见 FollowerGuard::Reason，避免热路径刷屏。
    if (_board) { PX4_INFO("follower_deny=0x%x", _followDenied.load()); }
    PX4_INFO("deny=0x%x battery_valid=%u output_seq=%u timeouts=%u latched=%u",
             _denied.load(), unsigned(_batteryValid.load()), _published.load() >> 1,
             _timeouts.load(), unsigned(_publishFault.load()));
	return PX4_OK;
}

int RslsDualRateCtrl::print_usage(const char *reason)
{
	if (reason) { PX4_WARN("%s", reason); }

	PRINT_MODULE_DESCRIPTION("Chainwing Xin2 RSLS controller (MODE 1: 15 ms centralized, MODE 2: 6 ms distributed CAN FD)");
	PRINT_MODULE_USAGE_NAME("rsls_dualrate_ctrl", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int rsls_dualrate_ctrl_main(int argc, char *argv[])
{
	return RslsDualRateCtrl::main(argc, argv);
}
