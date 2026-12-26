#pragma once

#include <common/mavlink.h>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <system_error>

namespace xin0::hitl {

using Clock = std::chrono::steady_clock;
inline constexpr unsigned BoardCount = 5;
inline constexpr uint8_t HostSystem = 190;
inline constexpr uint8_t HostComponent = MAV_COMP_ID_ONBOARD_COMPUTER;
inline constexpr uint64_t MaxCommandAge = 100'000'000;
inline constexpr uint32_t ImuFields = 0x003fu;
inline constexpr uint32_t AirFields = 0x1fc0u;

inline uint64_t nowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

class Link {
public:
    struct Statistics {
        unsigned sensors{}, actuators{}, rtts{}, discarded{};
        uint64_t minRtt{std::numeric_limits<uint64_t>::max()};
        double correctedAgeSum{};
        unsigned correctedAgeCount{};
    };

    Link() = default;
    Link(const Link &) = delete;
    Link &operator=(const Link &) = delete;
    ~Link() { if (fd_ >= 0) { close(fd_); } }

    void open(unsigned i, unsigned port, bool loopback)
    {
        board_ = static_cast<uint8_t>(i + 1);
        fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd_ < 0) { fail("socket"); }

        sockaddr_in local{};
        local.sin_family = AF_INET;
        local.sin_addr.s_addr = htonl(loopback ? INADDR_LOOPBACK : INADDR_ANY);
        local.sin_port = htons(port + i);
        if (bind(fd_, reinterpret_cast<sockaddr *>(&local), sizeof(local)) < 0) { fail("bind"); }

        remote_.sin_family = AF_INET;
        remote_.sin_port = htons(port + i + (loopback ? 100 : 0));
        const std::string address = loopback ? "127.0.0.1" : "192.168.10." + std::to_string(11 + i);
        if (inet_pton(AF_INET, address.c_str(), &remote_.sin_addr) != 1) {
            throw std::runtime_error("invalid autopilot address");
        }
        // Connected datagram sockets accept only this board's endpoint.
        if (connect(fd_, reinterpret_cast<const sockaddr *>(&remote_), sizeof(remote_)) < 0) { fail("connect"); }
    }

    void sensor(const mavlink_hil_sensor_t &sensor)
    {
        mavlink_message_t packet{};
        mavlink_msg_hil_sensor_encode_status(HostSystem, HostComponent, &tx_, &packet, &sensor);
        stats_.sensors += send(packet);
    }

    void maintenance(uint64_t now, double volts, double current, double consumed)
    {
        mavlink_timesync_t ping{};
        ping.ts1 = sequenceTime_ = now;
        mavlink_message_t packet{};
        mavlink_msg_timesync_encode_status(HostSystem, HostComponent, &tx_, &packet, &ping);
        send(packet);

        mavlink_heartbeat_t heartbeat{};
        heartbeat.type = MAV_TYPE_GENERIC;
        heartbeat.autopilot = MAV_AUTOPILOT_INVALID;
        heartbeat.system_status = MAV_STATE_ACTIVE;
        mavlink_msg_heartbeat_encode_status(HostSystem, HostComponent, &tx_, &packet, &heartbeat);
        send(packet);

        mavlink_battery_status_t battery{};
        battery.battery_function = MAV_BATTERY_FUNCTION_ALL;
        battery.type = MAV_BATTERY_TYPE_LIPO;
        battery.temperature = INT16_MAX;
        const auto cellMv = static_cast<uint16_t>(volts * 1000. / 6.);
        for (unsigned i = 0; i < 10; ++i) { battery.voltages[i] = i < 6 ? cellMv : UINT16_MAX; }
        battery.current_battery = static_cast<int16_t>(std::clamp(current * 100., 0., 32767.));
        battery.current_consumed = static_cast<int32_t>(std::clamp(consumed, 0., double(INT32_MAX)));
        battery.energy_consumed = -1;
        battery.battery_remaining = 100;  // Propulsion uses a fixed supply, without a state-of-charge model.
        // PX4's external-battery handler expects its own system ID and a distinct component.
        mavlink_msg_battery_status_encode_status(board_, HostComponent, &tx_, &packet, &battery);
        send(packet);
    }

    void receive()
    {
        std::array<uint8_t, 2048> datagram{};
        // Bound receiver work so a burst cannot delay the physics schedule indefinitely.
        for (unsigned n = 0; n < 8; ++n) {
            const auto size = recv(fd_, datagram.data(), datagram.size(), 0);
            if (size <= 0) { return; }
            const uint64_t t = nowNs();
            mavlink_message_t frame{};
            mavlink_status_t status{};
            for (ssize_t j = 0; j < size; ++j) {
                if (mavlink_frame_char_buffer(&rxBuffer_, &rx_, datagram[j], &frame, &status) == MAVLINK_FRAMING_OK
                    && frame.sysid == board_ && frame.compid == MAV_COMP_ID_AUTOPILOT1) {
                    handle(frame, t);
                }
            }
        }
    }

    bool armed(uint64_t now) const
    {
        return previousArrival_ && now >= previousArrival_ && now - previousArrival_ <= MaxCommandAge
               && (actuators_.mode & MAV_MODE_FLAG_SAFETY_ARMED);
    }

    const mavlink_hil_actuator_controls_t &actuators() const { return actuators_; }
    const Statistics &stats() const { return stats_; }

private:
    [[noreturn]] static void fail(const char *operation) { throw std::system_error(errno, std::generic_category(), operation); }

    bool send(const mavlink_message_t &packet)
    {
        std::array<uint8_t, MAVLINK_MAX_PACKET_LEN> payload{};
        const uint16_t size = mavlink_msg_to_send_buffer(payload.data(), &packet);
        return ::send(fd_, payload.data(), size, MSG_DONTWAIT) == size;
    }

    void handle(const mavlink_message_t &frame, uint64_t arrival)
    {
        if (frame.msgid == MAVLINK_MSG_ID_TIMESYNC) {
            mavlink_timesync_t sync{};
            mavlink_msg_timesync_decode(&frame, &sync);
            if (sync.tc1 == 0) {
                sync.tc1 = arrival;
                mavlink_message_t response{};
                mavlink_msg_timesync_encode_status(HostSystem, HostComponent, &tx_, &response, &sync);
                send(response);
            } else if (sync.tc1 > 0 && sequenceTime_ && static_cast<uint64_t>(sync.ts1) == sequenceTime_) {
                const uint64_t rtt = arrival - sequenceTime_;
                if (rtt < 50'000'000u) {
                    ++stats_.rtts;
                    stats_.minRtt = std::min(stats_.minRtt, rtt);
                    // The board and host use distinct monotonic clocks.
                    remoteOffset_ = sync.tc1 - static_cast<int64_t>(sequenceTime_ + rtt / 2);
                    oneWay_ = rtt / 2;
                }
                sequenceTime_ = 0;
            }
        } else if (frame.msgid == MAVLINK_MSG_ID_HIL_ACTUATOR_CONTROLS) {
            mavlink_hil_actuator_controls_t controls{};
            mavlink_msg_hil_actuator_controls_decode(&frame, &controls);
            if (!(controls.mode & MAV_MODE_FLAG_HIL_ENABLED)) {
                ++stats_.discarded;
                return;
            }
            if (previousArrival_ && arrival - previousArrival_ > MaxCommandAge) { actuators_.time_usec = 0; }
            if (!controls.time_usec || controls.time_usec <= actuators_.time_usec) {
                ++stats_.discarded;
                return;
            }
            if (stats_.rtts) {
                const double ageNs = double(arrival) - (double(controls.time_usec) * 1000. - double(remoteOffset_));
                if (ageNs >= -2'000'000. && ageNs <= MaxCommandAge) {
                    stats_.correctedAgeSum += std::max(0., ageNs - double(oneWay_));
                    ++stats_.correctedAgeCount;
                } else if (ageNs > MaxCommandAge) {
                    ++stats_.discarded;
                    return;
                }
            }
            actuators_ = controls;
            previousArrival_ = arrival;
            ++stats_.actuators;
        }
    }

    int fd_{-1};
    uint8_t board_{};
    sockaddr_in remote_{};
    mavlink_status_t tx_{}, rx_{};
    mavlink_message_t rxBuffer_{};
    mavlink_hil_actuator_controls_t actuators_{};
    uint64_t previousArrival_{}, sequenceTime_{}, oneWay_{};
    int64_t remoteOffset_{};
    Statistics stats_{};
};

} // namespace xin0::hitl
