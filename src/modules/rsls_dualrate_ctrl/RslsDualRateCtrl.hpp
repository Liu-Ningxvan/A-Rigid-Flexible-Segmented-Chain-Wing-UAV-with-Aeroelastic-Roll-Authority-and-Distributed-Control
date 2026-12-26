// [Chainwing Xin2] 飞控集成｜声明模块生命周期、订阅和通信状态，连接 PX4 工作队列与控制核心。
#pragma once

#include "can/DualCanTransport.hpp"
#include "can/PeerLinkMonitor.hpp"
#include "core/rsls_core.hpp"
#include "core/AirBaroVelocity.hpp"
#include "core/Xin1Control.hpp"
#include "core/ZeroCalWire.hpp"
#include "ZeroCalStorage.hpp"
#ifdef RSLS_XIN1_SITL
#include "core/Xin1SitlBus.hpp"
#endif
#if !defined(__PX4_NUTTX)
#include "core/SimSlowSlot.hpp"
#endif
#if defined(__linux__)
#include "can/TxWake.hpp"
#endif

#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/actuator_servos.h>
#include <uORB/topics/airspeed_validated.h>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/manual_control_switches.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/rsls_can_status.h>
#include <uORB/topics/rsls_ctrl_status.h>
#include <uORB/topics/rsls_integral_gate_status.h>
#include <uORB/topics/rsls_zero_cal_status.h>
#include <uORB/topics/rsls_xin1_status.h>
#include <uORB/topics/vehicle_acceleration.h>
#include <uORB/topics/tune_control.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_air_data.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_status.h>

class RslsDualRateCtrl final : public ModuleBase<RslsDualRateCtrl>, public px4::ScheduledWorkItem
{
public:
	explicit RslsDualRateCtrl(unsigned board);
	static int task_spawn(int argc, char *argv[]);
	static RslsDualRateCtrl *instantiate(int argc, char *argv[]) { return nullptr; }
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;

private:
    bool init();
    void Run() override;
    static int ioEntry(int argc, char *argv[]);
    void ioLoop();
    void parameters();
    bool readSensor(rsls::Sensor &sensor, const vehicle_angular_velocity_s &angular, uint64_t now);
    void updateReference(const rsls::Sensor &sensor, uint64_t now, bool slow);
    void updateLinks(uint64_t now);
    void updateBattery(uint64_t sample);
    void followerArming(uint64_t now, bool newMaster);
    void sendSlow(const rsls::Sensor &sensor);
    void publishLocked(uint64_t sample, uint64_t now);
    void publishActuators(const rsls::Sensor &sensor, uint64_t sample, uint64_t now, bool slow);
    bool updateDistributed(rsls::xin1::Input &input, const rsls::AirData &air, uint16_t sequence,
                           uint64_t now, bool slow);
    void computeWing(const rsls::Sensor &sensor, uint64_t now, bool slow);
    void computeGroup(const rsls::Sensor &sensor, uint64_t sample, uint64_t now, bool slow);
    bool collectBoards(uint64_t slot, rsls::xin1::Input &input, unsigned &age) const;
    void diagnostics(const rsls::Sensor &sensor, uint64_t sample, uint64_t start);
    bool pitotValid(uint64_t now) const;
    void updateTakeoffIntegral(uint64_t now);
    void publishTakeoffIntegral(uint64_t sample, uint64_t now);
    void zeroCalParameters();
    void receiveZeroCal();
    void updateZeroCal(const rsls::Sensor &sensor, uint64_t now);
    void coordinateZeroCal(uint64_t now, uint8_t localSafety);
    void followerZeroCal(uint64_t now, uint8_t localSafety);
    void applyZeroCal(bool valid, rsls::zerocal::Angles offsets);
    void saveZeroCal(uint8_t sequence, rsls::zerocal::Angles offsets, uint64_t deadline);
    void serviceZeroCalStorage(uint64_t now, bool disarmed);
    void announceZeroCal(uint64_t now);
    void publishZeroCal(uint64_t sample, uint64_t now);
    bool hardLock() const;
    bool armedOutput() const;
    bool laneLost(unsigned lane, uint64_t now) const;

	struct ZeroCal {
		enum class Work : uint8_t { None, Save, Rollback };
		rsls::zerocal::Coordinator coordinator{};
		rsls::zerocal::Sampler sampler{};
		rsls::zerocal::PwmSwitch pwmSwitch{};
		rsls::zerocal::Angles raw{}, effective{}, offsets{}, buffered{};
		rsls::zerocal::ZeroCalReference outgoing{}, c0{};
		rsls::Array<rsls::zerocal::ZeroCalReport, rsls::can::BoardCount> received{};
		rsls::Array<uint64_t, rsls::can::BoardCount> rxTime{};
		rsls::ZeroCalStorage *storage{};
		input_rc_s rc{};
		orb_advert_t mavlinkLog{};
		uint64_t saveStart{};
		uint64_t lastSampleReference{};
		int32_t channel{}, target{1900}, tolerance{150};
		uint16_t pwm{};
		uint8_t localSequence{}, onlineMask{}, disarmedMask{}, staticMask{}, stagedMask{}, savedMask{}, appliedMask{};
		rsls::zerocal::Switch position{};
		rsls::zerocal::ZeroCalReport reply{};
		Work work{};
		bool valid{}, ready{}, pending{}, rollbackRequested{}, rollbackFailed{}, confirming{}, applyTimeout{};
	};

    const unsigned _board;
    ZeroCal _zeroCal{};
    rsls::FlightTuning _tuning{};
    px4::atomic<unsigned> _activeMode{unsigned(rsls::profiles::DefaultArchitecture)};
    bool _parametersPending{};
    rsls::WatchdogV3b _watchdog{};
    rsls::RefGenerator _generator;
    rsls::AirBaroVelocity _airBaroVelocity;
    rsls::AirDataFilter _airFilter{};
    rsls::TakeoffIntegralGate _takeoffIntegral;
    rsls::TakeoffIntegralGate::Input _takeoffInputs{};
    rsls::MotorMixer _motorMixer{};
    rsls::GroundYawHistory _groundYawHistory{};
    rsls::NewSls _newSls{};
    rsls::OuterPI _outerPI{};
    rsls::can::span::Observation _localInnovation{};
    rsls::Reference _reference{};
    rsls::can::PublicReference _broadcast{};
    rsls::can::Message _masterMessage{};
    rsls::can::Nav _nav{rsls::can::Nav::Disabled};
    rsls::can::Snapshot _snapshot{};
    rsls::can::Reassembly _reassembly{};
    rsls::can::PeerLinkMonitor _links{};
    rsls::can::span::Receiver _spanRx{};
    rsls::can::span::Snapshot _span{};
    rsls::can::DoubleMailbox<rsls::can::span::Snapshot> _spanMailbox{};
    px4::atomic<unsigned> _canMode{0}, _txLane{0};
    uint16_t _spanSeq{}, _lastSpanWing{};
    rsls::can::span::SlotClock _spanClock{};
    bool _haveSpanWing{};
    rsls::can::DoubleMailbox<rsls::can::Snapshot> _receive{};
    rsls::can::SpscRing<rsls::can::FdBatch, 4> _transmit{};
    rsls::xin1::Actuators _group{};
    rsls::xin1::Result _result{};
    rsls::MotorResult _motorResult{};
    rsls::Vec<2> _lastServo{}, _lastDemand{}, _glideAnchor{};
    rsls::Vec<2> _lastMotor{};
    rsls::Vec<3> _localFast{};
    px4::atomic<bool> _ioRunning{false}, _ioStop{false}, _ioReady{false};
    px4::atomic<unsigned> _rxDrops{0}, _txDrops{0}, _ticks{0};
    uint64_t _masterTime{}, _lastFastSample{}, _lastArmRequest{}, _groupTime{};
    uint8_t _seq{}, _lastWingSeq{}, _velocityObservationMask{}, _phase{};
    uint16_t _satMask{};
    uint64_t _lastBatteryWarning{};
    bool _haveWingSeq{}, _masterArmed{}, _seenMasterDisarmed{}, _localInhibit{}, _freshMaster{};
    bool _gyroRegistered{}, _validSensor{}, _ground{}, _groundLock{}, _inFlight{}, _controllerActive{}, _airSlotValid{};
    bool _gliding{}, _softwareGroundLock{};
    float _throttleMaximum{1.f}, _motorMaximum{1.f};
    int32_t _groundChannel{};
    float _collective{}, _yawStick{}, _batteryFiltered{NAN}, _busCurrent{NAN};
    float _fastGap{}, _airDown{}, _airTas{};
    unsigned _sampleAge{}, _missedSamples{};
#if !defined(__PX4_NUTTX)
    rsls::SimSlowSlot _simSlots;
    bool _simClockPhased{};
#endif
#if defined(__linux__)
    rsls::can::TxWake _txWake;
#endif
#ifdef RSLS_XIN1_SITL
    bool _offlineSamples{};
    rsls::xin1::SitlBus _xin1Bus{};
#endif
    actuator_armed_s _armed{};
    vehicle_status_s _vehicle{};
    vehicle_attitude_s _attitude{};
    vehicle_air_data_s _airData{};
    vehicle_land_detected_s _landed{};
    manual_control_setpoint_s _stick{};
    manual_control_switches_s _switches{};
    airspeed_validated_s _airspeed{};
    battery_status_s _battery{};
    vehicle_acceleration_s _acceleration{};
    uORB::SubscriptionCallbackWorkItem _gyro{this, ORB_ID(vehicle_angular_velocity)};
    uORB::Subscription _armedSub{ORB_ID(actuator_armed)};
    uORB::Subscription _vehicleSub{ORB_ID(vehicle_status)};
    uORB::Subscription _attitudeSub{ORB_ID(vehicle_attitude)};
    uORB::Subscription _airDataSub{ORB_ID(vehicle_air_data)};
    uORB::Subscription _landSub{ORB_ID(vehicle_land_detected)};
    uORB::Subscription _inputRcSub{ORB_ID(input_rc)};
    uORB::Subscription _calArmedSub{ORB_ID(actuator_armed)};
    uORB::Subscription _stickSub{ORB_ID(manual_control_setpoint)};
    uORB::Subscription _switchSub{ORB_ID(manual_control_switches)};
    uORB::Subscription _airspeedSub{ORB_ID(airspeed_validated)};
    uORB::Subscription _batterySub{ORB_ID(battery_status)};
    uORB::Subscription _accelerationSub{ORB_ID(vehicle_acceleration)};
    uORB::Subscription _parameterSub{ORB_ID(parameter_update)};
    uORB::Publication<actuator_motors_s> _motorPub{ORB_ID(actuator_motors)};
    uORB::Publication<actuator_servos_s> _servoPub{ORB_ID(actuator_servos)};
    uORB::Publication<rsls_ctrl_status_s> _ctrlPub{ORB_ID(rsls_ctrl_status)};
    uORB::Publication<rsls_integral_gate_status_s> _takeoffPub{ORB_ID(rsls_integral_gate_status)};
    uORB::Publication<rsls_zero_cal_status_s> _zeroCalPub{ORB_ID(rsls_zero_cal_status)};
    uORB::Publication<tune_control_s> _zeroCalTune{ORB_ID(tune_control)};
    uORB::Publication<rsls_can_status_s> _canPub{ORB_ID(rsls_can_status)};
    uORB::Publication<rsls_xin1_status_s> _xin1StatusPub{ORB_ID(rsls_xin1_status)};
    uORB::Publication<vehicle_command_s> _commandPub{ORB_ID(vehicle_command)};
};
