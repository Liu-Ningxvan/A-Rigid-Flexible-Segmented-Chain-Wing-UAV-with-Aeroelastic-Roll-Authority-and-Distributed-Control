// [Chainwing Xin2] 存储接口｜在独立工作项中检查解锁状态并处理校零参数写入，避免阻塞控制环。
#include "ZeroCalStorage.hpp"

#include <drivers/drv_hrt.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/vehicle_status.h>

namespace rsls
{
namespace
{
constexpr float ToRadians = .01745329251994329577f;
constexpr float ToDegrees = 57.29577951308232088f;
constexpr uint64_t StatusTimeoutUs = 1500000;

bool fresh(uint64_t now, uint64_t stamp)
{
	return stamp != 0 && stamp <= now && now - stamp <= StatusTimeoutUs;
}
} // namespace

ZeroCalStorage &ZeroCalStorage::instance()
{
	static ZeroCalStorage storage;
	return storage;
}

ZeroCalStorage::ZeroCalStorage() :
	WorkItem("rsls_zerocal_save", px4::wq_configurations::lp_default),
	_roll(param_find("RSLS_CAL_R_DEG")),
	_pitch(param_find("RSLS_CAL_P_DEG")),
	_yaw(param_find("RSLS_CAL_Y_DEG")),
	_valid(param_find("RSLS_CAL_VALID"))
{
}

bool ZeroCalStorage::read(Values &values) const
{
	return param_get(_roll, &values.roll_deg) == 0 && param_get(_pitch, &values.pitch_deg) == 0 &&
	       param_get(_yaw, &values.yaw_deg) == 0 && param_get(_valid, &values.valid) == 0;
}

bool ZeroCalStorage::load(zerocal::Angles &offsets) const
{
	if (busy()) { return false; }

	Values values{};

	const bool loaded = read(values);
	const zerocal::Angles converted{values.roll_deg * ToRadians, values.pitch_deg * ToRadians,
				       values.yaw_deg * ToRadians};

	if (!loaded || values.valid != 1 || !zerocal::validOffsets(converted)) {
		offsets = {};
		return false;
	}

	offsets = converted;
	return true;
}

bool ZeroCalStorage::busy() const
{
	const auto slot = _slot.load();
	return slot == Pending || slot == Running;
}

bool ZeroCalStorage::submit(uint8_t sequence, const zerocal::Angles &offsets, uint64_t deadline_us, bool valid)
{
	if (_slot.load() != Idle) { return false; }

	_request = {sequence, offsets, deadline_us, valid};
	_slot.store(Pending);
	ScheduleNow();
	return true;
}

bool ZeroCalStorage::takeResult(Result &result)
{
	if (_slot.load() != Done) { return false; }

	result = _result;
	_slot.store(Idle);
	return true;
}

bool ZeroCalStorage::write(const Values &values) const
{
	const bool roll_ok = param_set_no_notification(_roll, &values.roll_deg) == 0;
	const bool pitch_ok = param_set_no_notification(_pitch, &values.pitch_deg) == 0;
	const bool yaw_ok = param_set_no_notification(_yaw, &values.yaw_deg) == 0;
	const bool angles_ok = roll_ok && pitch_ok && yaw_ok;
	const int32_t valid = angles_ok ? values.valid : 0;
	const bool flag_ok = param_set_no_notification(_valid, &valid) == 0;
	return angles_ok && flag_ok;
}

bool ZeroCalStorage::disarmed()
{
	uORB::SubscriptionData<actuator_armed_s> actuator{ORB_ID(actuator_armed)};
	uORB::SubscriptionData<vehicle_status_s> vehicle{ORB_ID(vehicle_status)};
	const auto &armed = actuator.get();
	const auto &status = vehicle.get();
	const uint64_t now = hrt_absolute_time();
	return fresh(now, armed.timestamp) && fresh(now, status.timestamp) &&
	       !armed.armed && status.arming_state == vehicle_status_s::ARMING_STATE_DISARMED;
}

ZeroCalStorage::Result ZeroCalStorage::save(const Request &request) const
{
	Result result{};
	result.sequence = request.sequence;
	result.offsets = request.offsets;
	const Values candidate{request.offsets.roll * ToDegrees, request.offsets.pitch * ToDegrees,
			       request.offsets.yaw * ToDegrees, request.valid ? 1 : 0};
	Values previous{};

	if (!zerocal::validOffsets(request.offsets) ||
	    hrt_absolute_time() >= request.deadline_us || !disarmed() || !read(previous)) {
		return result;
	}

	const bool installed = write(candidate);
	const bool ready_to_save = installed && hrt_absolute_time() < request.deadline_us && disarmed();

	if (ready_to_save && param_save_default(false) == 0 &&
	    hrt_absolute_time() < request.deadline_us && disarmed()) {
		result.success = true;
		return result;
	}

	// ParamAutosave is also on lp_default. Roll RAM back before returning so
	// it can only observe the restored state when it runs. The recovery export
	// also covers a failed or late write that may have modified the medium.
	const bool restored = write(previous);
	result.rollback_ok = restored && (!ready_to_save || (disarmed() && param_save_default(false) == 0));
	return result;
}

void ZeroCalStorage::Run()
{
	if (_slot.load() != Pending) { return; }

	_slot.store(Running);
	_result = save(_request);
	_slot.store(Done);
}

} // namespace rsls
