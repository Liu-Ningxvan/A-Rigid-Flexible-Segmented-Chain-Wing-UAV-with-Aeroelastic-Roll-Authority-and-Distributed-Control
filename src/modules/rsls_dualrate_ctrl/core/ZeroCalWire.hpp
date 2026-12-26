// [Chainwing Xin2] 板间协议｜在校零数据与 CAN 载荷之间编解码，供各板同步校准流程。
#pragma once

#include "../can/CanProtocol.hpp"
#include "ZeroCal.hpp"

namespace rsls { namespace zerocal
{
enum class Command : uint8_t { None, Probe, Sample, Save, Finish, Abort };
enum class Report : uint8_t { None, Probe, Collecting, Staged, Writing, Saved, SampleInvalid, SaveError, Unsafe, Applied };
enum Safety : uint8_t { Disarmed = 1, Static = 2 };

struct ZeroCalReference {
	Command command{};
	uint8_t sequence{};
	uint8_t safety{};
	Angles angles{};
};

struct ZeroCalReport {
	Report status{};
	uint8_t sequence{};
	uint8_t safety{};
};

inline unsigned rawFeedforward(const can::Message &message, unsigned index) noexcept
{
	return static_cast<uint8_t>(can::quant(message.reference.feedforward[index],
					       can::motorOutput(index) ? 1024.f : 16.f, -128, 127));
}

inline void setRawFeedforward(can::Message &message, unsigned index, unsigned byte) noexcept
{
	message.reference.feedforward[index] = float(can::signed8(byte & 255u)) /
					       (can::motorOutput(index) ? 1024.f : 16.f);
}

// These 13 feedforward bytes are available to calibration only when local
// actuator and Commander status both indicate disarmed. Existing flight
// flags, framing, reference and innovation bytes are kept by the base codec.
inline void overlayReference(can::Message &message, const ZeroCalReference &reference) noexcept
{
	if (message.board || message.flags.armed || reference.command == Command::None) { return; }

	constexpr uint8_t magic[]{0x52, 0x53, 0x4c, 0xc7};
	for (unsigned j = 0; j < 4; ++j) { setRawFeedforward(message, j, magic[j]); }
	setRawFeedforward(message, 4, reference.sequence);
	setRawFeedforward(message, 5, static_cast<uint8_t>(reference.command));
	setRawFeedforward(message, 6, reference.safety);
	const float angles[]{reference.angles.roll, reference.angles.pitch, reference.angles.yaw};

	for (unsigned j = 0; j < 3; ++j) {
		const auto value = uint16_t(can::quant(angles[j], can::AttitudeScale, -32767, 32767));
		setRawFeedforward(message, 7 + 2 * j, value);
		setRawFeedforward(message, 8 + 2 * j, value >> 8);
	}
}

inline bool readReference(const can::Message &message, ZeroCalReference &reference) noexcept
{
	if (message.board || message.flags.armed || rawFeedforward(message, 0) != 0x52u ||
	    rawFeedforward(message, 1) != 0x53u || rawFeedforward(message, 2) != 0x4cu ||
	    rawFeedforward(message, 3) != 0xc7u) { return false; }

	const unsigned command = rawFeedforward(message, 5);
	const unsigned safety = rawFeedforward(message, 6);

	if (command < unsigned(Command::Probe) || command > unsigned(Command::Abort) || safety > 3) { return false; }

	reference.command = static_cast<Command>(command);
	reference.sequence = uint8_t(rawFeedforward(message, 4));
	reference.safety = uint8_t(safety);
	float angles[3]{};

	for (unsigned j = 0; j < 3; ++j) {
		const int word = can::signed16(rawFeedforward(message, 7 + 2 * j) |
					      (rawFeedforward(message, 8 + 2 * j) << 8));
		angles[j] = float(word) / can::AttitudeScale;
	}

	reference.angles = {angles[0], angles[1], angles[2]};
	return true;
}

inline unsigned rawWingWord(const can::Message &message, unsigned index) noexcept
{
	return uint16_t(can::quant(message.innovation[index], 2048.f, -32768, 32767));
}

inline void overlayReport(can::Message &message, const ZeroCalReport &report) noexcept
{
	if (!message.board || message.flags.armed || report.status == Report::None) { return; }

	const auto status = static_cast<uint8_t>(report.status);
	const unsigned words[]{0x5352u, 0xc84cu, unsigned(report.sequence) | unsigned(status) << 8,
			       unsigned(report.safety) | (0xa5u ^ report.sequence ^ status ^ report.safety) << 8};

	for (unsigned j = 0; j < 4; ++j) { message.innovation[j] = float(can::signed16(words[j])) / 2048.f; }
}

inline bool readReport(const can::Message &message, ZeroCalReport &report) noexcept
{
	if (!message.board || message.flags.armed || rawWingWord(message, 0) != 0x5352u ||
	    rawWingWord(message, 1) != 0xc84cu) { return false; }

	const unsigned statusWord = rawWingWord(message, 2);
	const unsigned validation = rawWingWord(message, 3);
	const unsigned sequence = statusWord & 255u;
	const unsigned status = statusWord >> 8;
	const unsigned safety = validation & 255u;

	if (status < unsigned(Report::Probe) || status > unsigned(Report::Applied) || safety > 3 ||
	    (validation >> 8) != (0xa5u ^ sequence ^ status ^ safety)) { return false; }

	report = {static_cast<Report>(status), uint8_t(sequence), uint8_t(safety)};
	return true;
}

// Disarmed calibration words must never leak into control histories, D10,
// or subsequent armed cycles. Interpret them only in the dedicated sampler.
inline void stripOverlay(can::Message &message) noexcept
{
	ZeroCalReference reference{};
	ZeroCalReport report{};

	if (readReference(message, reference)) {
		for (unsigned j = 0; j < 13; ++j) { message.reference.feedforward[j] = 0.f; }

	} else if (readReport(message, report)) {
		for (unsigned j = 0; j < 4; ++j) { message.innovation[j] = 0.f; }
	}
}
} } // namespace rsls::zerocal
