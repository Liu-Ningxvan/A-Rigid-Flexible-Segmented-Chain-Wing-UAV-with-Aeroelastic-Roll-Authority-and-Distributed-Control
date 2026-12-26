// [Chainwing Xin2] 兼容接口｜保留历史命名，定义集中式和分布式控制共用的状态与运算接口。
#pragma once

#include "Platform.hpp"
#include <cstddef>

// Shared by both Xin2 architectures. Keep the original namespace and filenames
// for the yaw-free decoder, SITL transport and existing host consumers.
namespace rsls { namespace xin1 {

using Vec3 = rsls::Array<double, 3>;
using PhysicalState = rsls::Array<double, 32>;
using Actuators = rsls::Array<double, 16>;

struct BoardTiltGyro {
	double roll{};
	double pitch{};
	Vec3 gyro{};
};

using Boards = rsls::Array<BoardTiltGyro, 5>; // F2, F1, C0, R1, R2

struct DecoderGeometry {
    // Joints are ordered F1, F2, R1, R2. Mounts are ordered C0, F1, F2, R1, R2.
    rsls::Array<double,45> imu{};
    rsls::Array<double,36> parent{}, child{};
    rsls::Array<double,4> fraction{};
    double lateralTrim{};
};

class YawFreeDecoder {
public:
    bool update(const Boards &boards, const Vec3 &velocity, PhysicalState &out, double &weight,
                const DecoderGeometry *geometry = nullptr) noexcept;
    void reset() noexcept { *this = {}; }

private:
    rsls::Array<Vec3, 4> position_{}, rate_{};
    bool initialized_{};
};

struct Input {
	Boards boards{};
	Vec3 velocityFrd{};
	Vec3 desiredRatesFrd{};
	double rollReference{};
	double pitchReference{};
	double airspeed{}; // Optional independently measured scalar TAS.
	bool holdEta{};
};

struct Result {
	PhysicalState decoded{};
	Actuators command{};
	Actuators servoBase{}, motorDifference{};
	double decoderWeight{1.};
	rsls::Array<double, 2> eta{};
	unsigned integralHoldMask{};
};

} } // namespace rsls::xin1
