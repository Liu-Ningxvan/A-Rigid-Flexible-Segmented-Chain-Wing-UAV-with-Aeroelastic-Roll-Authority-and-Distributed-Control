// [Chainwing Xin2] 仿真桥接｜声明跨实例采样总线接口，供仿真控制模块交换带时标的数据。
#pragma once
#include "Xin1Control.hpp"

#include <cstdint>

namespace rsls { namespace xin1 {

// Both Xin2 modes use RSLS_XIN1_BUS for Gazebo air and power samples.
// Optional offline sample exchange is scoped to this run. CAN FD owns control,
// calibration and arming. Keep the existing shared-memory layout and key.
class SitlBus {
public:
	~SitlBus() noexcept;
	bool open() noexcept;
	void publish(unsigned board, std::uint64_t slot, const BoardTiltGyro &data,
		     const Vec3 &velocity) noexcept;
	bool snapshot(std::uint64_t slot, Input &in, unsigned &age) const noexcept;
	void publishAirspeed(std::uint64_t slot, double bodyDown, double tas) noexcept;
	bool readAirspeed(std::uint64_t slot, double &bodyDown, double &tas) const noexcept;
    void publishPower(std::uint64_t slot, double volts, double amperes) noexcept;
    bool readPower(std::uint64_t slot, double &volts, double &amperes) const noexcept;
	void writeCommand(std::uint64_t slot, const Actuators &data) noexcept;
	bool readCommand(std::uint64_t slot, Actuators &data) const noexcept;

private:
	struct Map;
	Map *_map{};
};

} } // namespace rsls::xin1
