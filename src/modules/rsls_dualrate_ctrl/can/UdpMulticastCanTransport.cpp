// [Chainwing Xin2] 仿真桥接｜以 UDP 组播模拟 CAN 收发，让多个 SITL 实例共享板间协议。
#include "ICanTransport.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstdlib>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace rsls { namespace can
{
namespace
{
constexpr const char *RxPort[2]{"RSLS_CAN1_RX_PORT", "RSLS_CAN2_RX_PORT"};
constexpr const char *TxPort[2]{"RSLS_CAN1_TX_PORT", "RSLS_CAN2_TX_PORT"};

std::uint16_t port(const char *name, std::uint16_t fallback) noexcept
{
	const char *text = std::getenv(name);

	if (!text || !*text) { return fallback; }

	char *end = nullptr;
	const long value = std::strtol(text, &end, 10);
	return *end || value <= 0 || value > 65535 ? 0 : static_cast<std::uint16_t>(value);
}
} // namespace

UdpMulticastCanTransport::~UdpMulticastCanTransport()
{
	for (int fd : _fd) {
		if (fd >= 0) { close(fd); }
	}
}

bool UdpMulticastCanTransport::open() noexcept
{
	const char *group = _allowEnvironment ? std::getenv("RSLS_CAN_GROUP") : nullptr;
	in_addr destination{};

	if (inet_pton(AF_INET, group && *group ? group : "239.0.0.1", &destination) != 1 ||
	    !IN_MULTICAST(ntohl(destination.s_addr))) { return false; }

	_group = destination.s_addr;
	const in_addr loopback{htonl(INADDR_LOOPBACK)};
	const unsigned char ttl = 0;
	const unsigned char enableLoop = 1;
	const int reuse = 1;

	for (unsigned lane = 0; lane < 2; ++lane) {
		const auto from = _allowEnvironment ? port(RxPort[lane], _base[lane]) : _base[lane];
		_to[lane] = _allowEnvironment ? port(TxPort[lane], _base[lane]) : _base[lane];

		if (!from || !_to[lane]) { continue; }

		const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);

		if (fd < 0) { continue; }

		sockaddr_in binding{};
		binding.sin_family = AF_INET;
		binding.sin_addr.s_addr = htonl(INADDR_ANY);
		binding.sin_port = htons(from);
		const ip_mreq subscription{destination, loopback};

		if (setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) < 0 ||
		    bind(fd, reinterpret_cast<const sockaddr *>(&binding), sizeof(binding)) < 0 ||
		    setsockopt(fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &subscription, sizeof(subscription)) < 0 ||
		    setsockopt(fd, IPPROTO_IP, IP_MULTICAST_IF, &loopback, sizeof(loopback)) < 0 ||
		    setsockopt(fd, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof(ttl)) < 0 ||
		    setsockopt(fd, IPPROTO_IP, IP_MULTICAST_LOOP, &enableLoop, sizeof(enableLoop)) < 0) {
			close(fd);
			continue;
		}

		_fd[lane] = fd;
	}

	return _fd[0] >= 0 || _fd[1] >= 0;
}

int UdpMulticastCanTransport::receive(unsigned lane, FdFrame &frame) noexcept
{
	if (lane>=2) { return -1; }
	fd::Bytes bytes{};
	const auto length = recv(_fd[lane], bytes.data(), bytes.size(), MSG_DONTWAIT | MSG_TRUNC);

	if (length < 0) { return errno == EAGAIN || errno == EINTR ? 0 : -1; }

	return length == static_cast<ssize_t>(bytes.size()) && fd::deserialize(bytes, frame) ? 1 : -1;
}

bool UdpMulticastCanTransport::send(unsigned lane, const FdFrame &frame) noexcept
{
	sockaddr_in address{};
	address.sin_family = AF_INET;
	address.sin_port = htons(_to[lane]);
	address.sin_addr.s_addr = _group;
	if (lane>=2 || !fd::valid(frame)) { return false; }
	const auto bytes = fd::serialize(frame);
	return sendto(_fd[lane], bytes.data(), bytes.size(), MSG_DONTWAIT,
		      reinterpret_cast<const sockaddr *>(&address), sizeof(address)) == static_cast<ssize_t>(bytes.size());
}
} } // namespace rsls::can
