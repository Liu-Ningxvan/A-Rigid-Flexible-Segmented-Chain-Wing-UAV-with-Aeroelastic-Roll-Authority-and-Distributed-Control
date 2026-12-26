// [Chainwing Xin2] 任务同步｜通过事件描述符唤醒发送任务，将控制更新通知传输线程。
#pragma once

#include <cerrno>
#include <cstdint>
#include <sys/eventfd.h>
#include <unistd.h>

namespace rsls { namespace can
{
// Nonblocking wakeup for the SITL socket thread. The SPSC ring carries the data.
class TxWake
{
public:
	TxWake() = default;
	TxWake(const TxWake &) = delete;
	TxWake &operator=(const TxWake &) = delete;
	~TxWake() { if (_fd >= 0) { close(_fd); } }

	bool open() noexcept
	{
		_fd = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
		return _fd >= 0;
	}

	int descriptor() const noexcept { return _fd; }

	void notify() const noexcept
	{
		const std::uint64_t one = 1;
		// With a full counter the descriptor is already readable.
		auto result = write(_fd, &one, sizeof(one));

		if (result < 0 && errno == EINTR) { result = write(_fd, &one, sizeof(one)); }

		(void)result;
	}

	void consume() const noexcept
	{
		std::uint64_t pending;
		auto result = read(_fd, &pending, sizeof(pending));

		if (result < 0 && errno == EINTR) { result = read(_fd, &pending, sizeof(pending)); }

		(void)result;
	}

private:
	int _fd{-1};
};
} }
