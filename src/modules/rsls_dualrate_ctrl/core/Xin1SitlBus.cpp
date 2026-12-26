// [Chainwing Xin2] 仿真桥接｜借助 POSIX 共享内存交换多板样本，使 SITL 在统一时序下运行。
#include "Xin1SitlBus.hpp"
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace rsls { namespace xin1 {
namespace {
constexpr unsigned slots = 8;
constexpr unsigned sensorValues = 8;
constexpr unsigned commandValues = 16;
static_assert(__atomic_always_lock_free(sizeof(std::uint64_t), nullptr), "SITL requires native 64-bit atomics");

template<unsigned N>
struct Packet {
	std::uint64_t sequence;
	std::uint64_t slot;
	std::uint64_t words[N];
};

template<unsigned N>
void store(Packet<N> &dst, std::uint64_t slot, const double *p) noexcept
{
	const auto n = __atomic_load_n(&dst.sequence, __ATOMIC_RELAXED);
	__atomic_store_n(&dst.sequence, n + 1, __ATOMIC_SEQ_CST);
	__atomic_store_n(&dst.slot, slot, __ATOMIC_RELAXED);
	for (unsigned j = 0; j < N; ++j) {
		std::uint64_t word;
		std::memcpy(&word, p + j, sizeof(word));
		__atomic_store_n(&dst.words[j], word, __ATOMIC_RELAXED);
	}
	__atomic_store_n(&dst.sequence, n + 2, __ATOMIC_RELEASE);
}

template<unsigned N>
bool load(const Packet<N> &src, std::uint64_t slot, double *p) noexcept
{
	const auto n = __atomic_load_n(&src.sequence, __ATOMIC_ACQUIRE);
	if (!n || (n & 1) || __atomic_load_n(&src.slot, __ATOMIC_RELAXED) != slot) { return false; }

	for (unsigned j = 0; j < N; ++j) {
		const auto word = __atomic_load_n(&src.words[j], __ATOMIC_RELAXED);
		std::memcpy(p + j, &word, sizeof(word));
	}
	__atomic_thread_fence(__ATOMIC_ACQUIRE);
	return __atomic_load_n(&src.sequence, __ATOMIC_ACQUIRE) == n;
}
}

struct SitlBus::Map {
	Packet<sensorValues> frames[5][slots];
	Packet<commandValues> commands[slots];
	Packet<2> air[slots];
    Packet<2> power[slots];
};

SitlBus::~SitlBus() noexcept
{
	if (_map) { munmap(_map, sizeof(Map)); }
}

bool SitlBus::open() noexcept
{
	if (_map) { return true; }
	const char *path = std::getenv("RSLS_XIN1_BUS");
	if (!path || !*path) { return false; }
	const int fd = ::open(path, O_CLOEXEC | O_RDWR | O_NOFOLLOW);
	if (fd < 0) { return false; }
	struct stat info {};
	const bool valid = fstat(fd, &info) == 0 && S_ISREG(info.st_mode) && info.st_uid == getuid() &&
			   info.st_size >= static_cast<off_t>(sizeof(Map));
	void *address = valid ? mmap(nullptr, sizeof(Map), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0) : MAP_FAILED;
	close(fd);
	if (address == MAP_FAILED) { return false; }
	_map = static_cast<Map *>(address);
	return true;
}

void SitlBus::publish(unsigned board, std::uint64_t slot, const BoardTiltGyro &r,
		      const Vec3 &velocity) noexcept
{
	if (!_map || board >= 5) { return; }
	const double data[]{r.roll,r.pitch,r.gyro[0],r.gyro[1],r.gyro[2],velocity[0],velocity[1],velocity[2]};
	store(_map->frames[board][slot % slots], slot, data);
}

bool SitlBus::snapshot(std::uint64_t tick, Input &in, unsigned &age) const noexcept
{
	if (!_map || tick < 3) { return false; }
	for (unsigned dt = 0; dt <= 3; ++dt) {
		const auto slot = tick - dt;
		Boards frame{};
		Vec3 speed{};
		unsigned board = 0;
		for (; board < frame.size(); ++board) {
			double temp[sensorValues];
			if (!load(_map->frames[board][slot % slots], slot, temp)) { break; }
			frame[board] = {temp[0],temp[1],{temp[2],temp[3],temp[4]}};
			if (board == 2) { speed = {temp[5],temp[6],temp[7]}; }
		}
		if (board == frame.size()) {
			in.boards = frame;
			in.velocityFrd = speed;
			age = dt;
			return true;
		}
	}
	return false;
}

void SitlBus::publishAirspeed(std::uint64_t slot, double bodyDown, double tas) noexcept
{
	const double values[]{bodyDown, tas};
	if (_map) { store(_map->air[slot % slots], slot, values); }
}

bool SitlBus::readAirspeed(std::uint64_t slot, double &bodyDown, double &tas) const noexcept
{
	if (!_map || slot < 3) { return false; }
	for (unsigned dt = 0; dt <= 3; ++dt) {
		double values[2];
		const auto timestamp = slot - dt;
		if (load(_map->air[timestamp % slots], timestamp, values)) {
			bodyDown = values[0];
			tas = values[1];
			return true;
		}
	}
	return false;
}

void SitlBus::publishPower(std::uint64_t slot, double volts, double amperes) noexcept
{
    const double values[]{volts, amperes};
    if (_map) { store(_map->power[slot % slots], slot, values); }
}

bool SitlBus::readPower(std::uint64_t slot, double &volts, double &amperes) const noexcept
{
    if (!_map || slot < 3) { return false; }
    for (unsigned age = 0; age <= 3; ++age) {
        const auto stamp = slot - age;
        double values[2];
        if (load(_map->power[stamp % slots], stamp, values)) {
            volts = values[0];
            amperes = values[1];
            return true;
        }
    }
    return false;
}

void SitlBus::writeCommand(std::uint64_t slot, const Actuators &data) noexcept
{
	if (_map) { store(_map->commands[slot % slots], slot, data.data()); }
}

bool SitlBus::readCommand(std::uint64_t tick, Actuators &data) const noexcept
{
	if (!_map || tick < 3) { return false; }
	for (unsigned dt = 0; dt <= 3; ++dt) {
		const auto slot = tick - dt;
		if (load(_map->commands[slot % slots], slot, data.data())) { return true; }
	}
	return false;
}

} } // namespace rsls::xin1
