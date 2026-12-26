// [Chainwing Xin2] 硬件接口｜将通用帧接口映射到 CAN 套接字，供 7-Nano 使用物理总线。
#include "ICanTransport.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <net/if.h>
#include <netpacket/can.h>
#include <nuttx/can.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace rsls { namespace can
{
static_assert(sizeof(canfd_frame) == 72, "CAN FD socket frame ABI");
static_assert(offsetof(canfd_frame, data) == 8, "CAN FD payload offset");

namespace
{
int openLane(unsigned lane) noexcept
{
	const int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);

	if (fd < 0) { return -1; }

	ifreq request{};
	snprintf(request.ifr_name, sizeof(request.ifr_name), "can%u", lane);

	// The H753 driver selects BRS when the configured bitrates differ.
	const int32_t enable = 1;
	if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable, sizeof(enable)) < 0) {
		close(fd);
		return -1;
	}
	if (ioctl(fd, SIOCGIFFLAGS, reinterpret_cast<unsigned long>(&request)) < 0) {
		close(fd);
		return -1;
	}

	request.ifr_flags |= IFF_UP;

	if (ioctl(fd, SIOCSIFFLAGS, reinterpret_cast<unsigned long>(&request)) < 0 ||
	    ioctl(fd, SIOCGIFINDEX, reinterpret_cast<unsigned long>(&request)) < 0 ||
	    fcntl(fd, F_SETFL, O_NONBLOCK) < 0) {
		close(fd);
		return -1;
	}

	sockaddr_can address{};
	address.can_family = AF_CAN;
	address.can_ifindex = request.ifr_ifindex;

	if (bind(fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0) {
		close(fd);
		return -1;
	}

	return fd;
}
} // namespace

SocketCanTransport::~SocketCanTransport()
{
	for (int fd : _fd) {
		if (fd >= 0) { close(fd); }
	}
}

bool SocketCanTransport::open() noexcept
{
	for (unsigned lane = 0; lane < 2; ++lane) { _fd[lane] = openLane(lane); }

	return _fd[0] >= 0 || _fd[1] >= 0;
}

int SocketCanTransport::receive(unsigned lane, FdFrame &frame) noexcept
{
	canfd_frame native{};
	if (lane>=2) { return -1; }
	const auto length = recv(_fd[lane], &native, sizeof(native), MSG_DONTWAIT);

	if (length < 0) { return errno == EAGAIN || errno == EINTR ? 0 : -1; }

	if (length != static_cast<ssize_t>(sizeof(native)) || !fd::validLength(native.len) || (native.can_id & ~ExtendedMask) != ExtendedFlag) {
		return -1;
	}

	frame.id = native.can_id & ExtendedMask;
	frame.length = native.len;
	std::memcpy(frame.data.data(), native.data, frame.length);
	return fd::valid(frame) ? 1 : -1;
}

bool SocketCanTransport::send(unsigned lane, const FdFrame &frame) noexcept
{
	canfd_frame native{};
	native.can_id = frame.id | ExtendedFlag;
	if (lane>=2 || !fd::valid(frame)) { return false; }
	native.len = frame.length;
	native.flags = CANFD_BRS;
	std::memcpy(native.data, frame.data.data(), frame.length);
	return ::send(_fd[lane], &native, sizeof(native), MSG_DONTWAIT) == static_cast<ssize_t>(sizeof(native));
}
} } // namespace rsls::can
