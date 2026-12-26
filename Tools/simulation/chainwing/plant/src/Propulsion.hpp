#pragma once

#include <array>
#include <cstddef>
#include <vector>

namespace xin0 {

inline constexpr std::size_t MotorCount = 6;
inline constexpr double PhysicsStep = .000125;
inline constexpr std::array<const char *, MotorCount> MotorNames{"c0l", "f1", "f2", "c0r", "r1", "r2"};
using MotorVector = std::array<double, MotorCount>;

struct PropulsionConfig {
    double diameter{.3047};
    double density{1.205};
    double batteryVoltage{22.2};
    double inertia{8.4e-5};
    double kvRpmPerVolt{570.};
    double resistance{.125};
    double noLoadCurrent{.83};
    double escDelay{.015};
    double restartSpeed{2.};
    double restartThreshold{.04};
    double restartDelay{.35};
    double stoppedDrag{.025};
    double busEfficiency{.92};
    bool enableSensorlessRestartDelay{true};
    std::array<int, MotorCount> spinDirection{1, -1, 1, -1, 1, -1};

    void validate() const;
    static PropulsionConfig fromJson(const char *path);
};

struct PropulsionLoads {
    MotorVector thrust{};
    MotorVector torque{};
    MotorVector omega{};
    MotorVector phaseCurrent{};
    MotorVector delayedDuty{};
    double busCurrent{};
};

class Propulsion {
public:
    explicit Propulsion(const PropulsionConfig &config = {});
    void reset() noexcept;
    const PropulsionLoads &step(const MotorVector &duty, const MotorVector &axialSpeed) noexcept;
    const PropulsionLoads &loads() const noexcept { return loads_; }
    const PropulsionConfig &config() const noexcept { return config_; }

private:
    struct Rotor {
        unsigned restartElapsed{};
        bool hasSpun{};
        bool restartPending{};
    };
    PropulsionConfig config_;
    double kt_{}, friction_{}, thrustFactor_{}, torqueFactor_{}, dragFactor_{};
    unsigned restartTicks_{};
    std::vector<MotorVector> queue_;
    std::size_t cursor_{};
    std::array<Rotor, MotorCount> rotors_{};
    PropulsionLoads loads_{};
};

} // namespace xin0
