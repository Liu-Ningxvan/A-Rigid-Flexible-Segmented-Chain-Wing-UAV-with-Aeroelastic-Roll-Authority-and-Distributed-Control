// [Chainwing Xin2] 板间协议｜定义帧布局、编解码和总线预算，统一收发两端的字段解释。
#pragma once

#include "../core/Platform.hpp"
#include "../core/TakeoffIntegralGate.hpp"

namespace rsls { namespace can
{
constexpr unsigned BoardCount = 5;
constexpr unsigned StateCount = 32;
constexpr unsigned MaxBoardStates = 8;
constexpr float BodyRateScale = 4096.f;
constexpr float AttitudeScale = 8192.f;
constexpr float IntegralInnovationLimit = .50f;
constexpr float IntegralInnovationScale = 32767.f / IntegralInnovationLimit;
constexpr unsigned MaxFragments = 9;
constexpr unsigned TotalFragments = 17;
constexpr unsigned MaxClassicFrameBits = 67 + 8 * 8 + (54 + 8 * 8 - 1) / 4;
constexpr unsigned WorstBusMicroseconds = TotalFragments * MaxClassicFrameBits;
static_assert(WorstBusMicroseconds < 3000, "CAN budget exceeds the receiver slot");

struct BoardLayout {
	std::uint8_t archiveBoard;
	std::uint8_t priority;
	std::uint8_t stateOffset;
	std::uint8_t stateCount;
	std::uint8_t servo0;
	std::uint8_t servo1;
	std::uint8_t motor0;
	std::uint8_t motor1; // 0xff for wing boards.
	std::uint8_t fragments;
};

// External order C0, F1, F2, R1, R2. Virtual output indices are zero-based.
constexpr Array<BoardLayout, BoardCount> Layout{{
	{2, 0, 12, 8, 0, 1, 2, 3, 9},
	{1, 1, 6, 6, 4, 5, 6, 0xff, 2},
	{0, 3, 0, 6, 7, 8, 9, 0xff, 2},
	{3, 2, 20, 6, 10, 11, 12, 0xff, 2},
	{4, 4, 26, 6, 13, 14, 15, 0xff, 2},
}};

enum class Nav : std::uint8_t { Disabled = 0, Manual = 1, AcroLocal = 2, Stabilized = 4 };
struct Flags {
	bool failsafe{};
	bool armed{};
	Nav nav{Nav::Disabled};
};
constexpr std::uint32_t Domain = 0x15500000u;
constexpr std::uint32_t DomainMask = 0x1ff0001fu;
constexpr std::uint32_t Version = 2;
constexpr std::uint32_t ExtendedFlag = 0x80000000u;
constexpr std::uint32_t ExtendedMask = 0x1fffffffu;
struct Frame {
	std::uint32_t id{};
	Array<std::uint8_t, 8> data{};
};
struct Batch {
	Array<Frame, MaxFragments> frames{};
	std::uint8_t count{};
};

struct PublicReference {
	float throttle{};
	float heading{};
	Array<float, 3> gyro{};
	float aeroScale{1};
	float thrustScale{1};
	TakeoffPhase takeoffPhase{TakeoffPhase::Disabled};
	float airspeed{};
	float measuredHeading{NAN};
	float measuredYawRate{}; // C0 measured ZYX heading derivative in rad/s.
	float roll{};
	float pitch{};
	float headingShift{};
	Array<float, 2> integralInnovation{};
	float controlMix{};
	Array<float, 16> feedforward{};
};
struct Message {
	std::uint8_t board{};
	std::uint8_t seq{};
	Flags flags{};
	Array<float, MaxBoardStates> innovation{};
	Array<float, 2> servoGap{};
	PublicReference reference{};
};
struct Header {
	std::uint8_t board{};
	std::uint8_t fragment{};
	Flags flags{};
};

inline std::uint32_t idFor(unsigned board, unsigned fragment, Flags flags) noexcept
{
	return Domain | Version | (std::uint32_t(Layout[board].priority) << 17) |
	       (std::uint32_t(board) << 14) | (std::uint32_t(fragment) << 10) |
	       (std::uint32_t(flags.failsafe) << 9) | (std::uint32_t(flags.armed) << 8) |
	       (static_cast<std::uint32_t>(flags.nav) << 5);
}

inline bool parseId(std::uint32_t id, Header &header) noexcept
{
	if ((id & ~ExtendedMask) || (id & DomainMask) != (Domain | Version)) { return false; }

	const unsigned board = (id >> 14) & 7u;
	const unsigned frag = (id >> 10) & 15u;
	const unsigned nav = (id >> 5) & 7u;

	if (board >= Layout.size() || frag >= Layout[board].fragments || ((id >> 17) & 7u) != Layout[board].priority ||
	    nav == 3u || nav > static_cast<unsigned>(Nav::Stabilized)) { return false; }

	header.board = static_cast<std::uint8_t>(board);
	header.fragment = static_cast<std::uint8_t>(frag);
	header.flags = {bool(id & (1u << 9)), bool(id & (1u << 8)), static_cast<Nav>(nav)};
	return true;
}

inline bool newer(std::uint8_t current, std::uint8_t previous) noexcept
{
	const std::uint8_t delta = current - previous;
	return delta > 0 && delta < 128;
}

using Payload = Array<std::uint8_t, 7 * MaxFragments>;
using SocketBytes = Array<std::uint8_t, 16>;

inline int quant(float value, float scale, int minimum, int maximum) noexcept
{
	if (!std::isfinite(value)) { return 0; }

	const float x = value * scale;
	return x <= float(minimum) ? minimum : (x >= float(maximum) ? maximum : int(::lroundf(x)));
}
inline float quantizedReference(float value, float scale) noexcept
{
	return float(quant(value, scale, -32768, 32767)) / scale;
}

constexpr unsigned innovationOffset(unsigned board, unsigned localState) noexcept
{
	// C0 payload bytes 4/5 carry measured yaw rate, outside its innovation vector.
	return 2 * (board == 0 && localState >= 2 ? localState + 1 : localState);
}

inline void put16(Payload &payload, unsigned offset, int value) noexcept
{
	const auto raw = static_cast<std::uint16_t>(value);
	payload[offset] = static_cast<std::uint8_t>(raw);
	payload[offset + 1] = static_cast<std::uint8_t>(raw >> 8);
}
inline unsigned get16(const Payload &payload, unsigned offset) noexcept
{
	return unsigned(payload[offset]) | (unsigned(payload[offset + 1]) << 8);
}
inline int signed16(unsigned word) noexcept { return word >= 32768u ? int(word) - 65536 : int(word); }
inline int signed8(unsigned word) noexcept { return word >= 128u ? int(word) - 256 : int(word); }
inline bool motorOutput(unsigned output) noexcept
{
	for (const auto &board : Layout) {
		if (output == board.motor0 || output == board.motor1) { return true; }
	}

	return false;
}

inline Batch encode(const Message &value) noexcept
{
	if (value.board >= Layout.size() || static_cast<unsigned>(value.flags.nav) >
	    static_cast<unsigned>(Nav::Stabilized)) { return {}; }

	const auto &layout = Layout[value.board];
	Payload payload{};
	const auto set = [&payload](unsigned pos, float input, float scale) {
		put16(payload, pos, quant(input, scale, -32768, 32767));
	};

	for (unsigned j = 0; j < layout.stateCount; ++j) {
		set(innovationOffset(value.board, j), value.innovation[j], 2048.f);
	}

	const unsigned gaps = value.board == 0 ? 44u : 12u;

	for (unsigned j = 0; j < 2; ++j) {
		payload[gaps + j] = static_cast<std::uint8_t>(quant(value.servoGap[j], 16.f, -128, 127));
	}

	if (value.board == 0) {
		const auto &ref = value.reference;
		set(4, ref.measuredYawRate, BodyRateScale);
		put16(payload, 18, quant(ref.throttle, 65535.f, 0, 65535));
		set(20, ref.heading, AttitudeScale);

		for (unsigned j = 0; j < 3; ++j) { set(22 + 2 * j, ref.gyro[j], BodyRateScale); }

		payload[28] = quant(ref.aeroScale, 128.f, 0, 255);
		// Byte 29 carries thrust scale, including the C0 ground lock marker.
		// Full-span Ground and GroundLock flags are carried separately.
		payload[29] = quant(ref.thrustScale, 128.f, 0, 255);
		put16(payload, 30, quant(ref.airspeed, 256.f, 0, 65535));
		// The v1 voltage field had no receiver-side consumer. v2 carries
		// the continuous C0 heading independently of the pilot reference.
		put16(payload, 32, std::isfinite(ref.measuredHeading) ?
		      quant(ref.measuredHeading, AttitudeScale, -25736, 25736) : -32768);
		set(34, ref.roll, AttitudeScale);
		set(36, ref.pitch, AttitudeScale);
		set(38, ref.headingShift, AttitudeScale);
		for (unsigned j = 0; j < ref.integralInnovation.size(); ++j) {
			put16(payload, 40 + 2 * j, quant(ref.integralInnovation[j], IntegralInnovationScale, -32767, 32767));
		}
		payload[46] = quant(ref.controlMix, 255.f, 0, 255);

		for (unsigned j = 0; j < ref.feedforward.size(); ++j) {
			payload[47 + j] = static_cast<std::uint8_t>(
						  quant(ref.feedforward[j], motorOutput(j) ? 1024.f : 16.f, -128, 127));
		}
	}

	Batch batch{};
	batch.count = layout.fragments;

	for (unsigned frag = 0; frag < batch.count; ++frag) {
		auto &frame = batch.frames[frag];
		frame.id = idFor(value.board, frag, value.flags);
		frame.data[0] = value.seq;

		for (unsigned j = 0; j < 7; ++j) { frame.data[j + 1] = payload[7 * frag + j]; }
	}

	return batch;
}

inline Message decode(std::uint8_t board, std::uint8_t seq, Flags flags, const Payload &payload) noexcept
{
	Message out{};
	out.board = board;
	out.seq = seq;
	out.flags = flags;
	const auto get = [&payload](unsigned pos, float scale) { return float(signed16(get16(payload, pos))) / scale; };

	for (unsigned j = 0; j < Layout[board].stateCount; ++j) {
		out.innovation[j] = get(innovationOffset(board, j), 2048.f);
	}

	const unsigned gaps = board == 0 ? 44u : 12u;

	for (unsigned j = 0; j < 2; ++j) { out.servoGap[j] = float(signed8(payload[gaps + j])) / 16.f; }

	if (board == 0) {
		auto &ref = out.reference;
		ref.measuredYawRate = get(4, BodyRateScale);
		ref.throttle = float(get16(payload, 18)) / 65535.f;
		ref.heading = get(20, AttitudeScale);

		for (unsigned j = 0; j < 3; ++j) { ref.gyro[j] = get(22 + j * 2, BodyRateScale); }

		ref.aeroScale = float(payload[28]) / 128.f;
		ref.thrustScale = float(payload[29]) / 128.f;
		ref.airspeed = float(get16(payload, 30)) / 256.f;
		const auto measured = signed16(get16(payload, 32));
		ref.measuredHeading = measured == -32768 ? NAN : float(measured) / AttitudeScale;
		ref.roll = get(34, AttitudeScale);
		ref.pitch = get(36, AttitudeScale);
		ref.headingShift = get(38, AttitudeScale);
		for (unsigned j = 0; j < ref.integralInnovation.size(); ++j) {
			const int word = signed16(get16(payload, 40 + 2 * j));
			ref.integralInnovation[j] = float(word < -32767 ? -32767 : word) / IntegralInnovationScale;
		}
		ref.controlMix = float(payload[46]) / 255.f;

		for (unsigned j = 0; j < ref.feedforward.size(); ++j) {
			ref.feedforward[j] = float(signed8(payload[47 + j])) / (motorOutput(j) ? 1024.f : 16.f);
		}
	}

	return out;
}

inline SocketBytes serialize(const Frame &frame) noexcept
{
	SocketBytes bytes{};
	const std::uint32_t id = frame.id | ExtendedFlag;

	for (unsigned j = 0; j < 4; ++j) { bytes[j] = static_cast<std::uint8_t>(id >> (8 * j)); }

	bytes[4] = 8;

	for (unsigned j = 0; j < frame.data.size(); ++j) { bytes[8 + j] = frame.data[j]; }

	return bytes;
}

inline bool deserialize(const SocketBytes &bytes, Frame &frame) noexcept
{
	std::uint32_t id = 0;

	for (unsigned j = 0; j < 4; ++j) { id |= std::uint32_t(bytes[j]) << (8 * j); }

	if ((id & ~ExtendedMask) != ExtendedFlag || bytes[4] != 8 || bytes[5] || bytes[6] || bytes[7]) { return false; }

	frame.id = id & ExtendedMask;

	for (unsigned j = 0; j < frame.data.size(); ++j) { frame.data[j] = bytes[8 + j]; }

	return true;
}

// Public transport ABI. The eight-byte records above are only local semantic
// fields for the existing decoders and zero-calibration overlay.
struct FdFrame {
    uint32_t id{};
    uint8_t length{};
    Array<uint8_t,64> data{};
};
struct FdBatch { Array<FdFrame,2> frames{}; uint8_t count{}; };
namespace fd {
constexpr uint32_t VersionTag = 3u<<26; // bits 28..26
constexpr uint32_t HasPower = 1u<<22, HasInnovation = 1u<<21;
constexpr unsigned record(const FdFrame &f) { return (f.id>>23)&7u; }
constexpr unsigned board(const FdFrame &f) { return record(f)>1 ? record(f)-1 : 0; }
constexpr bool validLength(unsigned n) { return n==48 || n==64; }
// Conservative ISO CAN FD extended-ID bound with intermission, independent
// worst bit stuffing in both phases, CRC-21, stuff count and fixed stuffing.
constexpr unsigned busUs(unsigned n) {
    return 55u + 13u + (5u+8u*n+(5u+8u*n+3u)/4u+32u+1u)/2u;
}
constexpr unsigned PeakUs = 2*busUs(64)+4*busUs(48);
static_assert(PeakUs<2400, "FD budget exceeded");
inline uint16_t crc(const FdFrame &f) noexcept
{
    uint16_t c = 0xffff;
    const auto consume = [&c](uint8_t b) {
        c ^= uint16_t(b)<<8;
        for (unsigned i=0;i<8;++i) { c = uint16_t((c<<1)^((c&0x8000u)?0x1021u:0u)); }
    };
    for (unsigned j=0;j<4;++j) { consume(uint8_t(f.id>>(8*j))); }
    consume(f.length);
    for (unsigned i=0;i+2u<f.length && i<62;++i) { consume(f.data[i]); }
    return c;
}
inline bool valid(const FdFrame &f) noexcept
{
    const unsigned nav = (f.id>>16)&7u;
    if ((f.id>>26)!=3 || record(f)>5u || nav==3 || nav>4 ||
        f.length!=(record(f)<2?64:48)) { return false; }
    return crc(f)==uint16_t(f.data[f.length-2] | unsigned(f.data[f.length-1])<<8);
}
inline void seal(FdFrame &f) noexcept
{
    const uint16_t sum=crc(f);
    f.data[f.length-2]=uint8_t(sum); f.data[f.length-1]=uint8_t(sum>>8);
}
using Bytes=Array<uint8_t,72>;
inline Bytes serialize(const FdFrame &f) noexcept
{
    Bytes b{};
    for (unsigned i=0; i<4;++i) { b[i]=uint8_t((f.id|ExtendedFlag)>>(8*i)); }
    b[4]=f.length; b[5]=1; // BRS
    for (unsigned i=0;i<f.length && i<64;++i) { b[8+i]=f.data[i]; }
    return b;
}
inline bool deserialize(const Bytes &b,FdFrame &f) noexcept
{
    if (!validLength(b[4]) || b[5]!=1 || b[6] || b[7] || (b[3]&0xe0)!=0x80) { return false; }
    f.id=0; f.length=b[4];
    for (unsigned i=0;i<4;++i) { f.id|=uint32_t(b[i])<<(8*i); }
    f.id&=ExtendedMask;
    for (unsigned i=0;i<64;++i) {
        if (i>=f.length && b[8+i]) { return false; }
        f.data[i]=b[8+i];
    }
    return valid(f);
}
} // namespace fd

} } // namespace rsls::can
