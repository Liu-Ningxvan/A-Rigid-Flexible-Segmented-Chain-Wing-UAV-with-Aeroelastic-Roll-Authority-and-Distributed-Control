// [Chainwing Xin2] 传输接口｜抽象 CAN 帧收发，使控制模块可切换硬件套接字与仿真组播后端。
#pragma once

#include "CanProtocol.hpp"

namespace rsls { namespace can
{
class ICanTransport
{
public:
	virtual ~ICanTransport() = default;
	virtual bool open() noexcept = 0;
	virtual int descriptor(unsigned lane) const noexcept = 0;
	virtual int receive(unsigned lane, FdFrame &frame) noexcept = 0; // 1 valid, 0 would block, -1 invalid/error
	virtual bool send(unsigned lane, const FdFrame &frame) noexcept = 0;
};

#if defined(__PX4_NUTTX)
class SocketCanTransport final : public ICanTransport
{
public:
	~SocketCanTransport() override;
	bool open() noexcept override;
	int descriptor(unsigned lane) const noexcept override { return _fd[lane]; }
	int receive(unsigned lane, FdFrame &frame) noexcept override;
	bool send(unsigned lane, const FdFrame &frame) noexcept override;
private:
	Array<int, 2> _fd{{-1, -1}};
};
#else
class UdpMulticastCanTransport final : public ICanTransport
{
public:
	UdpMulticastCanTransport() = default;
	UdpMulticastCanTransport(std::uint16_t first, std::uint16_t second) noexcept
		: _base{{first, second}}, _allowEnvironment(false) {}
	~UdpMulticastCanTransport() override;
	bool open() noexcept override;
	int descriptor(unsigned lane) const noexcept override { return _fd[lane]; }
	int receive(unsigned lane, FdFrame &frame) noexcept override;
	bool send(unsigned lane, const FdFrame &frame) noexcept override;
private:
	Array<int, 2> _fd{{-1, -1}};
	Array<std::uint16_t, 2> _base{{15001, 15002}};
	Array<std::uint16_t, 2> _to{};
	std::uint32_t _group{};
	bool _allowEnvironment{true};
};
#endif
} } // namespace rsls::can
