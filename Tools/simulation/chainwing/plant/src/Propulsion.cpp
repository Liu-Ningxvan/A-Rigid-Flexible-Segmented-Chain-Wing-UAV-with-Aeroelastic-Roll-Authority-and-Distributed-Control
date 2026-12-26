#include "Propulsion.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <json/json.h>
#include <set>
#include <stdexcept>
#include <string>

namespace xin0 {
namespace {

constexpr double Pi = 3.14159265358979323846;
constexpr double Tau = 2. * Pi;

unsigned samples(double seconds)
{
    return static_cast<unsigned>(std::llround(seconds / PhysicsStep));
}

double smooth(double u)
{
    return u * u * (3. - 2. * u);
}

} // namespace

void PropulsionConfig::validate() const
{
    const auto positive = [](double x) { return std::isfinite(x) && x > 0.; };
    const auto bounded = [](double x, double top) { return std::isfinite(x) && x >= 0. && x <= top; };

    if (!positive(diameter) || !positive(density) || !positive(batteryVoltage) ||
        !positive(inertia) || !positive(kvRpmPerVolt) || !positive(resistance) ||
        !bounded(noLoadCurrent, 30.) || !bounded(escDelay, 1.) || !bounded(restartDelay, 2.) ||
        !bounded(restartSpeed, 100.) || !bounded(restartThreshold, 1.) || !bounded(stoppedDrag, 2.) ||
        !positive(busEfficiency) || busEfficiency > 1.) {
        throw std::invalid_argument("Invalid propulsion constants");
    }

    for (std::size_t i = 0; i < MotorCount / 2; ++i) {
        if ((spinDirection[i] != -1 && spinDirection[i] != 1) || spinDirection[i + 3] != -spinDirection[i]) {
            throw std::invalid_argument("spin_dir must contain three mirror pairs in GZ motor order");
        }
    }
}

PropulsionConfig PropulsionConfig::fromJson(const char *path)
{
    PropulsionConfig config;
    if (path == nullptr || *path == '\0') { return config; }

    std::ifstream input(path);
    Json::CharReaderBuilder reader;
    reader["rejectDupKeys"] = true;
    reader["failIfExtra"] = true;
    Json::Value object;
    std::string errors;
    if (!input || !Json::parseFromStream(reader, input, &object, &errors) || !object.isObject()) {
        throw std::invalid_argument(std::string("Invalid propulsion JSON: ") + path + " " + errors);
    }

    const std::pair<const char *, double PropulsionConfig::*> fields[]{
        {"diameter_m", &PropulsionConfig::diameter},
        {"density_kg_m3", &PropulsionConfig::density},
        {"battery_voltage_v", &PropulsionConfig::batteryVoltage},
        {"inertia_kg_m2", &PropulsionConfig::inertia},
        {"kv_rpm_per_v", &PropulsionConfig::kvRpmPerVolt},
        {"resistance_ohm", &PropulsionConfig::resistance},
        {"no_load_current_a", &PropulsionConfig::noLoadCurrent},
        {"esc_delay_s", &PropulsionConfig::escDelay},
        {"restart_speed_rad_s", &PropulsionConfig::restartSpeed},
        {"restart_threshold", &PropulsionConfig::restartThreshold},
        {"restart_delay_s", &PropulsionConfig::restartDelay},
        {"stopped_drag_coefficient", &PropulsionConfig::stoppedDrag},
        {"bus_efficiency", &PropulsionConfig::busEfficiency},
    };
    std::set<std::string> known{"spin_dir", "enable_sensorless_restart_delay"};
    for (auto [name, member] : fields) {
        known.insert(name);
        if (!object.isMember(name)) { continue; }
        if (!object[name].isNumeric()) { throw std::invalid_argument(name); }
        config.*member = object[name].asDouble();
    }
    for (const auto &name : object.getMemberNames()) {
        if (known.count(name) == 0) { throw std::invalid_argument("Unknown propulsion field: " + name); }
    }
    if (object.isMember("enable_sensorless_restart_delay")) {
        const auto &enabled = object["enable_sensorless_restart_delay"];
        if (!enabled.isBool()) { throw std::invalid_argument("enable_sensorless_restart_delay must be boolean"); }
        config.enableSensorlessRestartDelay = enabled.asBool();
    }
    if (object.isMember("spin_dir")) {
        const auto &spin = object["spin_dir"];
        if (!spin.isArray() || spin.size() != MotorCount) {
            throw std::invalid_argument("spin_dir requires six entries");
        }
        for (Json::ArrayIndex i = 0; i < spin.size(); ++i) {
            if (!spin[i].isInt()) { throw std::invalid_argument("spin_dir entries must be integers"); }
            config.spinDirection[i] = spin[i].asInt();
        }
    }
    config.validate();
    return config;
}

Propulsion::Propulsion(const PropulsionConfig &config) : config_(config)
{
    config_.validate();
    kt_ = 30. / (Pi * config_.kvRpmPerVolt);
    friction_ = kt_ * config_.noLoadCurrent;
    thrustFactor_ = config_.density * std::pow(config_.diameter, 4);
    torqueFactor_ = thrustFactor_ * config_.diameter / Tau;
    dragFactor_ = .5 * config_.density * Pi * std::pow(.5 * config_.diameter, 2) * config_.stoppedDrag;
    restartTicks_ = samples(config_.restartDelay);
    queue_.resize(1 + samples(config_.escDelay));
}

void Propulsion::reset() noexcept
{
    for (auto &cell : queue_) { cell.fill(0.); }
    rotors_ = {};
    loads_ = {};
    cursor_ = 0;
}

const PropulsionLoads &Propulsion::step(const MotorVector &duty, const MotorVector &axialSpeed) noexcept
{
    const std::size_t read = (cursor_ + 1) % queue_.size();
    for (std::size_t i = 0; i < MotorCount; ++i) {
        queue_[cursor_][i] = std::isfinite(duty[i]) ? std::clamp(duty[i], 0., 1.) : 0.;
    }
    loads_.delayedDuty = queue_[read];
    cursor_ = read;

    loads_.busCurrent = 0.;
    for (std::size_t i = 0; i < MotorCount; ++i) {
        Rotor &state = rotors_[i];
        double &omega = loads_.omega[i];
        const double d = loads_.delayedDuty[i];
        const double v = std::isfinite(axialSpeed[i]) ? axialSpeed[i] : 0.;
        if (omega > config_.restartSpeed) { state.hasSpun = true; }
        if (state.hasSpun && omega <= config_.restartSpeed && config_.enableSensorlessRestartDelay) {
            state.hasSpun = false;
            state.restartPending = true;
            state.restartElapsed = 0;
        }

        if (state.restartPending) {
            if (d <= config_.restartThreshold) { state.restartElapsed = 0; }
            else if (state.restartElapsed < restartTicks_) { ++state.restartElapsed; }
            else { state.restartPending = false; }
        }

        const double n = omega / Tau;
        const double j = std::clamp(v / std::max(n * config_.diameter, .05), 0., 1.2);
        const double cp = std::max(.004, .047 + .014 * j - .064 * j * j);
        const double propTorque = torqueFactor_ * n * n * cp;
        double current = std::max(0., (d * config_.batteryVoltage - kt_ * omega) / config_.resistance);
        if (state.restartPending) {
            current = 0.;
            omega = 0.;
        } else {
            omega = std::max(0., omega + PhysicsStep * (kt_ * current - friction_ - propTorque) / config_.inertia);
        }

        const double newN = omega / Tau;
        const double newJ = std::clamp(v / std::max(newN * config_.diameter, .05), 0., 1.2);
        const double ct = .102 - .032 * newJ - .120 * newJ * newJ;
        const double thrust = thrustFactor_ * newN * newN * ct;
        loads_.thrust[i] = newN < 1. && v > 0. ?
            thrust * smooth(newN) - dragFactor_ * v * v * (1. - smooth(newN)) : thrust;
        loads_.phaseCurrent[i] = current;
        loads_.torque[i] = -config_.spinDirection[i] * std::max(0., kt_ * current - friction_);
        loads_.busCurrent += d * current / config_.busEfficiency;
    }
    return loads_;
}

} // namespace xin0
