// [Chainwing Xin2] 接收处理｜按通道接收并重组帧，向控制环交付同一批次的板间数据。
#include "Reassembly.hpp"

namespace rsls { namespace can
{
bool Reassembly::ingest(unsigned lane, const Frame &frame, std::uint64_t now,
			std::uint64_t completion) noexcept
{
	Header header{};

	if (lane >= _lanes.size() || !parseId(frame.id, header)) { return false; }

	const auto board = header.board;
	auto &source = _lanes[lane][board];
	const auto seq = frame.data[0];

	if (source.lastComplete && now - source.lastComplete <= RestartUs &&
	    !newer(seq, source.lastSeq)) { return false; }

	auto &pending = source.pending[seq % source.pending.size()];
	const std::uint32_t identity = frame.id & ~(15u << 10);

	if (!pending.fragments || pending.seq != seq || now - pending.first > ReassemblyUs) {
		if (pending.fragments) { drop(); }

		pending = {};
		pending.seq = seq;
		pending.first = now;
		pending.identity = identity;
	}

	if (pending.identity != identity) { drop(); return false; }

	const auto bit = std::uint16_t(1u << header.fragment);

	if (pending.fragments & bit) { return false; }

	for (unsigned i = 0; i < 7; ++i) { pending.data[7 * header.fragment + i] = frame.data[i + 1]; }

	pending.fragments |= bit;

	if (pending.fragments != (1u << Layout[board].fragments) - 1u) { return false; }

	if (!completion) { completion = now; }

	source.lastComplete = now;
	source.lastSeq = seq;
	_output.laneTime[lane][board] = completion;
	auto &latest = _output.latest[board];

	if (!_latestWall[board] || now - _latestWall[board] > RestartUs || newer(seq, latest.value.seq)) {
		_latestWall[board] = now;
		latest = {decode(board, seq, header.flags, pending.data), completion};
		++_output.committed;
		assemble(latest.value, now, completion);

	} else {
		++_output.duplicates;
	}

	pending.fragments = 0;
	return true;
}

void Reassembly::assemble(const Message &value, std::uint64_t now, std::uint64_t completion) noexcept
{
	auto &slot = _cohorts[value.seq % _cohorts.size()];

	if (!slot.mask || slot.seq != value.seq || now - slot.first > RestartUs) {
		slot.first = now;
		slot.mask = 0;
		slot.seq = value.seq;
	}

	slot.values[value.board] = value;
	slot.mask |= 1u << value.board;

	if (slot.mask == FullMask &&
	    (!_cohortWall || now - _cohortWall > RestartUs ||
	     newer(slot.seq, _output.cohort.seq))) {
		_cohortWall = now;
		_output.cohort = {slot.values, completion, slot.seq};
	}
}
} } // namespace rsls::can
