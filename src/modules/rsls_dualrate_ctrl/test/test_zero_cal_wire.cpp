// [Chainwing Xin2] 主机测试｜核对校零消息和总线帧之间的转换，防止板间字段解释不一致。
#include "../core/ZeroCalWire.hpp"
#include <cstdio>
#include <cstdlib>

namespace wire = rsls::zerocal;
namespace can = rsls::can;

static void check(bool condition, const char *what)
{
	if (!condition) {
		std::fprintf(stderr, "%s\n", what);
		std::exit(1);
	}
}

static can::Message roundTrip(const can::Message &message)
{
	const auto batch = can::encode(message);
	can::Payload payload{};

	for (unsigned j = 0; j < batch.count; ++j) {
		const auto wireBytes = can::serialize(batch.frames[j]);
		can::Frame frame{};
		check(wireBytes.size() == 16 && can::deserialize(wireBytes, frame), "16 byte ABI");

		for (unsigned i = 0; i < 7; ++i) { payload[7 * j + i] = frame.data[i + 1]; }
	}

	return can::decode(message.board, message.seq, message.flags, payload);
}

int main()
{
	const wire::ZeroCalReference command{wire::Command::Sample, 255, 3, {.027f, -.035f, 3.1413f}};
	const wire::ZeroCalReport report{wire::Report::Saved, 255, 3};
	unsigned fragments{};

	for (unsigned board = 0; board < 5; ++board) {
		can::Message message{};
		message.board = uint8_t(board);
		message.seq = 151;
		message.flags = {false, true, can::Nav::Stabilized};
		message.reference.measuredYawRate = .3f;
		message.reference.headingShift = -.012f;
		message.reference.integralInnovation = {{-.375f, .399f}};
		message.reference.feedforward[2] = .09f;
		message.innovation[2] = -.42f;
		const auto baseline = can::encode(message);
		wire::overlayReference(message, command);
		wire::overlayReport(message, report);
		const auto armed = can::encode(message);
		fragments += armed.count;
		check(armed.count == baseline.count, "armed fragments unchanged");

		for (unsigned f = 0; f < armed.count; ++f) {
			const auto oldFrame = can::serialize(baseline.frames[f]);
			const auto newFrame = can::serialize(armed.frames[f]);
			for (unsigned j = 0; j < 16; ++j) { check(oldFrame[j] == newFrame[j], "armed bytes unchanged"); }
		}

		message.flags.armed = false;
		wire::ZeroCalReference unmarked{};
		wire::ZeroCalReport noReport{};
		const auto normal = roundTrip(message);
		check(!wire::readReference(normal, unmarked) && !wire::readReport(normal, noReport), "ordinary no overlay");
		wire::overlayReference(message, command);
		wire::overlayReport(message, report);
		auto decoded = roundTrip(message);
		check(decoded.seq == 151 && can::encode(message).count == baseline.count, "same transport sequence and budget");

		if (!board) {
			wire::ZeroCalReference actual{};
			check(wire::readReference(decoded, actual) && actual.command == command.command
			      && actual.sequence == command.sequence && actual.safety == command.safety, "C0 envelope");
			check(std::fabs(actual.angles.roll - command.angles.roll) < .000062f &&
			      std::fabs(actual.angles.pitch - command.angles.pitch) < .000062f &&
			      std::fabs(actual.angles.yaw - command.angles.yaw) < .000062f, "Euler fixed point");
			check(std::fabs(decoded.reference.measuredYawRate - normal.reference.measuredYawRate) < .000001f &&
			      std::fabs(decoded.reference.headingShift - normal.reference.headingShift) < .000001f &&
			      std::fabs(decoded.reference.integralInnovation[0] - normal.reference.integralInnovation[0]) < .000001f &&
			      std::fabs(decoded.reference.integralInnovation[1] - normal.reference.integralInnovation[1]) < .000001f,
			      "v2 yaw and integral words unchanged");

		} else {
			wire::ZeroCalReport actual{};
			check(wire::readReport(decoded, actual) && actual.status == report.status && actual.sequence == report.sequence
			      && actual.safety == report.safety, "follower save ACK envelope");
		}

		wire::stripOverlay(decoded);
		check(!wire::readReference(decoded, unmarked) && !wire::readReport(decoded, noReport), "no overlay in control data");
	}

	check(fragments == 17, "17 frames per round");
}
