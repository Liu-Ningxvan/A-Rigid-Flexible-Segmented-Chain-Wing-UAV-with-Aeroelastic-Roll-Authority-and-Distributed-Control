// [Chainwing Xin2] 仿真桥接｜采集各板 uORB 遥测并送往手飞工具，仅在默认 SITL 目标加载。
#include <drivers/drv_hrt.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/actuator_servos.h>
#include <uORB/topics/airspeed_validated.h>
#include <uORB/topics/arming_check_reply.h>
#include <uORB/topics/arming_check_request.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/register_ext_component_reply.h>
#include <uORB/topics/register_ext_component_request.h>
#include <uORB/topics/rsls_can_status.h>
#include <uORB/topics/rsls_ctrl_status.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

#include <arpa/inet.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <sys/socket.h>
#include <unistd.h>

using namespace time_literals;

class RslsManualTools final : public ModuleBase<RslsManualTools>, public px4::ScheduledWorkItem
{
public:
	RslsManualTools(unsigned board, unsigned port) :
		ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default),
		_board(board)
	{
		_destination.sin_family = AF_INET;
		_destination.sin_port = htons(port);
		_destination.sin_addr.s_addr = inet_addr("239.0.0.42");
	}

	~RslsManualTools() override
	{
		if (_fd >= 0) { close(_fd); }
	}

	bool init()
	{
		_fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
		const in_addr loopback{htonl(INADDR_LOOPBACK)};
		const unsigned char ttl = 0;

		if (_fd < 0 || setsockopt(_fd, IPPROTO_IP, IP_MULTICAST_IF, &loopback, sizeof(loopback)) ||
		    setsockopt(_fd, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof(ttl))) { return false; }

		ScheduleOnInterval(10_ms);
		return true;
	}

	static int task_spawn(int argc, char *argv[])
	{
		if (argc != 3) { return print_usage("missing board ID or telemetry port"); }

		char *board_end = nullptr;
		char *port_end = nullptr;
		const auto board = std::strtol(argv[1], &board_end, 10);
		const auto port = std::strtol(argv[2], &port_end, 10);

		if (board_end == argv[1] || *board_end || board < 0 || board > 4 ||
		    port_end == argv[2] || *port_end || port < 1024 || port > 65535) {
			return print_usage("invalid board ID (0..4) or telemetry port (1024..65535)");
		}

		auto *module = new (std::nothrow) RslsManualTools(board, port);
		_object.store(module);
		_task_id = task_id_is_work_queue;

		if (module && module->init()) { return PX4_OK; }

		_object.store(nullptr);
		_task_id = -1;
		delete module;
		return PX4_ERROR;
	}

	static int custom_command(int, char *[]) { return print_usage(); }

	static int print_usage(const char *reason = nullptr)
	{
		if (reason) { PX4_WARN("%s", reason); }

		PX4_INFO("rsls_manual_tools start <board id> <local multicast port>");
		return PX4_OK;
	}

private:
	bool fresh(hrt_abstime now, hrt_abstime stamp, hrt_abstime limit = 150_ms)
	{
		return stamp && now >= stamp && now - stamp <= limit;
	}

	void followerMode(hrt_abstime now, bool attitudeOk)
	{
		if (_checkId < 0) {
			register_ext_component_reply_s reply{};

			while (_registrationReply.update(&reply)) {
				if (reply.success && reply.request_id == _registrationId && reply.mode_id >= 0 &&
				    reply.arming_check_id >= 0) {
					_mode = reply.mode_id;
					_checkId = reply.arming_check_id;
					PX4_INFO("RSLS follower external mode %d", _mode);
					break;
				}
			}

			if (_checkId < 0 && (!_lastRequest || now - _lastRequest >= 1_s)) {
				register_ext_component_request_s request{};
				request.timestamp = now;
				request.request_id = now;
				_registrationId = now;
				strncpy(request.name, "RSLS CAN follower", sizeof(request.name) - 1);
				request.px4_ros2_api_version = register_ext_component_request_s::LATEST_PX4_ROS2_API_VERSION;
				request.register_arming_check = true;
				request.register_mode = true;
				_register.publish(request);
				_lastRequest = now;
			}

			return;
		}

		arming_check_request_s check{};

		if (_armingRequest.update(&check)) {
			arming_check_reply_s answer{};
			answer.timestamp = now;
			answer.request_id = check.request_id;
			answer.registration_id = _checkId;
			answer.can_arm_and_run = attitudeOk;
			answer.mode_req_angular_velocity = true;
			answer.mode_req_attitude = true;
			_armingReply.publish(answer);
		}

		if (attitudeOk && _status.system_id && !_armed.armed && _status.nav_state != _mode &&
		    now - _lastMode > 700_ms) {
			vehicle_command_s cmd{};
			cmd.timestamp = now;
			cmd.command = vehicle_command_s::VEHICLE_CMD_SET_NAV_STATE;
			cmd.param1 = _mode;
			cmd.target_system = _status.system_id;
			cmd.target_component = _status.component_id;
			cmd.source_system = cmd.target_system;
			cmd.source_component = cmd.target_component;
			_command.publish(cmd);
			_lastMode = now;
		}
	}

	void Run() override
	{
		if (should_exit()) {
			ScheduleClear();
			exit_and_cleanup();
			return;
		}

		const auto now = hrt_absolute_time();
		_statusSub.update(&_status);
		_armedSub.update(&_armed);
		_ctrlSub.update(&_ctrl);
		_attSub.update(&_att);
		_gyroSub.update(&_gyro);

		if (_canSub.update(&_can)) {
			if (_can.can_miss_count > _previousMisses) { _missedTotal += _can.can_miss_count - _previousMisses; }

			_previousMisses = _can.can_miss_count;
		}

		const bool attitudeOk = fresh(now, _att.timestamp) && fresh(now, _gyro.timestamp) &&
					std::isfinite(_att.q[0]) && std::isfinite(_gyro.xyz[0]);

		if (_board > 0) { followerMode(now, attitudeOk); }

		if (now - _lastTelemetry < 50_ms) { return; }

		_lastTelemetry = now;
		_manualSub.update(&_manual);
		_motorsSub.update(&_motors);
		_servosSub.update(&_servos);
		_posSub.update(&_pos);
		_speedSub.update(&_speed);
		const bool valid = _manual.valid && fresh(now, _manual.timestamp, 250_ms);
		const float throttle = valid ? (.5f * (_manual.throttle + 1.f)) : NAN;
		const float motor0 = fresh(now, _motors.timestamp) ? _motors.control[0] : NAN;
		const float motor1 = fresh(now, _motors.timestamp) ? _motors.control[1] : NAN;

		char packet[448];
		const int len = snprintf(packet, sizeof(packet),
					"RSLS5 %u %llu %llu %u %u %u %u %u %u %u %u %u %u %u %u "
					"%.5f %.5f %.5f %.6f %.6f %u %u %.6f %.6f %.6f %.6f "
					"%.6f %.6f %.6f %.6f %u %u %.5f %u %u %u %u\n",
					_board, (unsigned long long)now, (unsigned long long)_status.armed_time,
					_armed.ready_to_arm, _armed.armed, _ctrl.armed, _ctrl.nav_mode, _status.nav_state,
					_can.heartbeat_mask, _can.can1_lost, _can.can2_lost, _can.can_miss_count,
					_missedTotal, _ctrl.wd_state, attitudeOk, (double)_ctrl.outer_fade_alpha,
					(double)_ctrl.s_aero, (double)_ctrl.s_thr, (double)_ctrl.yaw_ekf_rad,
					(double)_ctrl.yaw_common_rad, _ctrl.can_innovation_clip_count, valid,
					(double)_manual.roll, (double)_manual.pitch, (double)_manual.yaw, (double)throttle,
					(double)motor0, (double)motor1, (double)_servos.control[0], (double)_servos.control[1],
					_pos.xy_valid && _pos.v_xy_valid, _manual.data_source, (double)_speed.true_airspeed_m_s,
					_can.seq, _can.can_ok_count, _can.rx_drop_count,
					_armed.lockdown || _armed.manual_lockdown || _armed.force_failsafe);

		if (len > 0 && (size_t)len < sizeof(packet)) {
			sendto(_fd, packet, len, MSG_DONTWAIT, reinterpret_cast<const sockaddr *>(&_destination),
			       sizeof(_destination));
		}
	}

	const unsigned _board;
	int _fd{-1};
	sockaddr_in _destination{};
	hrt_abstime _lastTelemetry{}, _lastRequest{}, _lastMode{};
	uint64_t _registrationId{};
	int _mode{-1}, _checkId{-1};
	unsigned _missedTotal{}, _previousMisses{};

	actuator_armed_s _armed{};
	actuator_motors_s _motors{};
	actuator_servos_s _servos{};
	airspeed_validated_s _speed{};
	manual_control_setpoint_s _manual{};
	rsls_can_status_s _can{};
	rsls_ctrl_status_s _ctrl{};
	vehicle_attitude_s _att{};
	vehicle_angular_velocity_s _gyro{};
	vehicle_local_position_s _pos{};
	vehicle_status_s _status{};

	uORB::Subscription _armedSub{ORB_ID(actuator_armed)}, _motorsSub{ORB_ID(actuator_motors)},
	     _servosSub{ORB_ID(actuator_servos)}, _speedSub{ORB_ID(airspeed_validated)},
	     _manualSub{ORB_ID(manual_control_setpoint)}, _canSub{ORB_ID(rsls_can_status)},
	     _ctrlSub{ORB_ID(rsls_ctrl_status)}, _attSub{ORB_ID(vehicle_attitude)},
	     _gyroSub{ORB_ID(vehicle_angular_velocity)}, _posSub{ORB_ID(vehicle_local_position)},
	     _statusSub{ORB_ID(vehicle_status)}, _registrationReply{ORB_ID(register_ext_component_reply)},
	     _armingRequest{ORB_ID(arming_check_request)};
	uORB::Publication<register_ext_component_request_s> _register{ORB_ID(register_ext_component_request)};
	uORB::Publication<arming_check_reply_s> _armingReply{ORB_ID(arming_check_reply)};
	uORB::Publication<vehicle_command_s> _command{ORB_ID(vehicle_command)};
};

extern "C" __EXPORT int rsls_manual_tools_main(int argc, char *argv[])
{
	return RslsManualTools::main(argc, argv);
}

