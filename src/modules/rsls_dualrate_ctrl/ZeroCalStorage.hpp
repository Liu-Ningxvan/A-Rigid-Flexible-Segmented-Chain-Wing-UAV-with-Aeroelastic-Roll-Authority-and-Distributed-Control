// [Chainwing Xin2] 存储接口｜声明校零存储工作项及其请求和完成状态，供控制模块异步交接。
#pragma once

#include "core/ZeroCal.hpp"

#include <px4_platform_common/atomic.h>
#include <px4_platform_common/param.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>

namespace rsls
{

class ZeroCalStorage final : public px4::WorkItem
{
public:
	struct Result {
		uint8_t sequence{};
		bool success{};
		bool rollback_ok{true};
		zerocal::Angles offsets{};
	};

	// Acquire this process-lifetime work item during module construction.
	static ZeroCalStorage &instance();
	// Reads the RAM image imported by PX4 at boot. Returns true for valid offsets.
	bool load(zerocal::Angles &offsets) const;
	bool busy() const;
	bool submit(uint8_t sequence, const zerocal::Angles &offsets, uint64_t deadline_us, bool valid = true);
	bool takeResult(Result &result);

private:
	ZeroCalStorage();
	void Run() override;

	enum Slot : unsigned { Idle, Pending, Running, Done };

	struct Values {
		float roll_deg{};
		float pitch_deg{};
		float yaw_deg{};
		int32_t valid{};
	};

	struct Request {
		uint8_t sequence{};
		zerocal::Angles offsets{};
		uint64_t deadline_us{};
		bool valid{};
	};

	bool read(Values &values) const;
	bool write(const Values &values) const;
	static bool disarmed();
	Result save(const Request &request) const;

	const param_t _roll;
	const param_t _pitch;
	const param_t _yaw;
	const param_t _valid;

	// The controller is the single producer and result consumer. The worker
	// only accesses the request after Pending and publishes the result as Done.
	px4::atomic<unsigned> _slot{Idle};
	Request _request{};
	Result _result{};
};

} // namespace rsls
