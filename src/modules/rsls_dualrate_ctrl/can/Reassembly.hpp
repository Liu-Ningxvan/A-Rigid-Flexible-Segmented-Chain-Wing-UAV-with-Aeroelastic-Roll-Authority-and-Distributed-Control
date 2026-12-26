// [Chainwing Xin2] 接收处理｜声明重组缓存和单生产者单消费者队列，隔离通信与控制任务。
#pragma once

#include "CanProtocol.hpp"

#include <px4_platform_common/atomic.h>

namespace rsls { namespace can
{
constexpr std::uint64_t ReassemblyUs = 3000;
constexpr std::uint64_t RestartUs = 250000;
constexpr std::uint8_t FullMask = (1u << BoardCount) - 1u;

struct Reception {
	Message value{};
	std::uint64_t time{}; // Completion timestamp, zero until first commit.
};

struct Cohort {
	Array<Message, BoardCount> values{};
	std::uint64_t completed{};
	std::uint8_t seq{};
};

struct Snapshot {
	Array<Reception, BoardCount> latest{};
	Array<Array<std::uint64_t, BoardCount>, 2> laneTime{};
	Cohort cohort{};
	std::uint32_t committed{};
	std::uint32_t duplicates{};
	std::uint32_t dropped{};
};

// Owned by the I/O thread. A lane must complete all its own fragments.
// Mixing fragments from two lanes could otherwise conceal a degraded lane.
class Reassembly
{
public:
	// Wall time measures the 3 ms physical-frame burst. The optional
	// completion time is the caller's simulation clock for freshness.
	bool ingest(unsigned lane, const Frame &frame, std::uint64_t now,
		    std::uint64_t completion = 0) noexcept;
	const Snapshot &snapshot() const noexcept { return _output; }
	void drop() noexcept { ++_output.dropped; }

private:
	struct Packet {
		Payload data{};
		std::uint64_t first{};
		std::uint32_t identity{};
		std::uint16_t fragments{};
		std::uint8_t seq{};
	};
	struct LaneBoard {
		Array<Packet, 2> pending{};
		std::uint64_t lastComplete{};
		std::uint8_t lastSeq{};
	};
	struct CohortSlot {
		Array<Message, BoardCount> values{};
		std::uint64_t first{};
		std::uint8_t mask{};
		std::uint8_t seq{};
	};
	void assemble(const Message &value, std::uint64_t now, std::uint64_t completion) noexcept;
	Array<std::uint64_t, BoardCount> _latestWall{};
	std::uint64_t _cohortWall{};
	Array<Array<LaneBoard, BoardCount>, 2> _lanes{};
	Array<CohortSlot, 4> _cohorts{};
	Snapshot _output{};
};

static_assert(__atomic_always_lock_free(sizeof(unsigned), 0), "communications require lock-free native atomics");

// SPSC double mailbox: reader ownership protects a slot during its copy.
// A producer may replace an unread snapshot but can never write a held slot.
template<typename T>
class DoubleMailbox
{
public:
	bool write(const T &value) noexcept
	{
		const unsigned preferred = (_hint.load() + 1u) % 2u;

		for (unsigned attempt = 0; attempt < 2; ++attempt) {
			const unsigned i = (preferred + attempt) % 2u;
			unsigned state = _slots[i].state.load();

			if ((state == Free || state == Ready) &&
			    _slots[i].state.compare_exchange(&state, Writing)) {
				_slots[i].value = value;
				_slots[i].generation = ++_produced;
				_slots[i].state.store(Ready);
				_hint.store(i);
				return true;
			}
		}

		return false;
	}

	bool read(T &value) noexcept
	{
		const unsigned newest = _hint.load();

		for (unsigned attempt = 0; attempt < 2; ++attempt) {
			auto &slot = _slots[(newest + attempt) % 2u];
			unsigned ready = Ready;

			if (!slot.state.compare_exchange(&ready, Reading)) { continue; }

			const bool fresh = static_cast<std::int32_t>(slot.generation - _consumed) > 0;

			if (fresh) {
				value = slot.value;
				_consumed = slot.generation;
			}

			slot.state.store(Free);

			if (fresh) { return true; }
		}

		return false;
	}
private:
	enum : unsigned { Free, Writing, Ready, Reading };
	struct Slot {
		px4::atomic<unsigned> state{Free};
		std::uint32_t generation{};
		T value{};
	};
	Array<Slot, 2> _slots{};
	px4::atomic<unsigned> _hint{0};
	std::uint32_t _produced{};
	std::uint32_t _consumed{};
};

// The rate queue is the producer and never waits for the I/O thread.
template<typename T, unsigned Size>
class SpscRing
{
public:
	bool push(const T &value) noexcept
	{
		const unsigned head = _head.load();
		const unsigned next = (head + 1) % Size;

		if (next == _tail.load()) { return false; }

		_storage[head] = value;
		_head.store(next);
		return true;
	}

	bool pop(T &value) noexcept
	{
		const unsigned tail = _tail.load();

		if (tail == _head.load()) { return false; }

		value = _storage[tail];
		_tail.store((tail + 1) % Size);
		return true;
	}
private:
	static_assert(Size > 1, "SPSC ring requires at least two slots");
	Array<T, Size> _storage{};
	px4::atomic<unsigned> _head{0};
	px4::atomic<unsigned> _tail{0};
};
} } // namespace rsls::can
