#include "Actuators.hpp"
#include "ExactPlant.hpp"
#include "Link.hpp"

#include <cmath>
#include <csignal>
#include <cstdlib>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {
using namespace xin0;
using namespace xin0::hitl;

constexpr uint64_t StepNs = 125'000;
constexpr unsigned SensorTicks = 24;
constexpr double MaxFlap = 20.;
constexpr std::array<unsigned, BoardCount> FlapIn{0, 4, 7, 10, 13};
constexpr std::array<unsigned, BoardCount> FirstMotor{0, 1, 2, 4, 5};
const Vec3 Gravity = Eigen::Map<const Vec3>(frozen::Gravity.data());
const Vec3 MagneticNed(.22, .04, .43);
volatile std::sig_atomic_t stopped{};

void stop(int) { stopped = 1; }

struct Options {
    enum class Transport { Dry, Loopback, Network };
    Transport transport{Transport::Dry};
    unsigned port{14561};
    double duration{.6};
    const char *propulsion{XIN0_PROPULSION_CONFIG};
    const char *aero{"new-rear-wing"};
};

Options parse(int argc, char *argv[])
{
    Options opt{};
    bool bounded = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        auto next = [&]() {
            if (i + 1 == argc) { throw std::invalid_argument("missing value for " + std::string(arg)); }
            return argv[++i];
        };
        if (arg == "--dry-run") { opt.transport = Options::Transport::Dry; }
        else if (arg == "--loopback") { opt.transport = Options::Transport::Loopback; }
        else if (arg == "--connect") { opt.transport = Options::Transport::Network; }
        else if (arg == "--seconds") {
            const std::string text = next();
            std::size_t used{};
            opt.duration = std::stod(text, &used);
            if (used != text.size() || !std::isfinite(opt.duration) ||
                opt.duration < PhysicsStep || opt.duration > 86400.) {
                throw std::invalid_argument("duration must be between one physics step and 86400 seconds");
            }
            bounded = true;
        }
        else if (arg == "--port") {
            const std::string text = next();
            std::size_t used{};
            if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos) {
                throw std::invalid_argument("invalid port");
            }
            const auto port = std::stoul(text, &used);
            if (used != text.size() || port < 1024 || port > 65431) { throw std::invalid_argument("invalid port"); }
            opt.port = static_cast<unsigned>(port);
        }
        else if (arg == "--propulsion") { opt.propulsion = next(); }
        else if (arg == "--aero") { opt.aero = next(); }
        else if (arg == "--help") {
            std::cout << "hitl_realtime_runner [--dry-run|--loopback|--connect] [--seconds SEC]"
                      << " [--port FIRST_PORT] [--propulsion JSON] [--aero PROFILE]\n";
            std::exit(0);
        } else { throw std::invalid_argument("unknown option " + std::string(arg)); }
    }
    if (!bounded && opt.transport == Options::Transport::Network) { opt.duration = 0.; }
    return opt;
}

int waitUntil(uint64_t ns)
{
    const timespec deadline{static_cast<time_t>(ns / 1'000'000'000), static_cast<long>(ns % 1'000'000'000)};
    int result{};
    do { result = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr); }
    while (result == EINTR && !stopped);
    return result;
}

double channel(float v, double lo, double hi) { return std::isfinite(v) ? std::clamp(double(v), lo, hi) : 0.; }

Input inputFrom(const std::array<Link, BoardCount> &links, uint64_t t)
{
    Input request = Input::Zero();
    for (unsigned b = 0; b < links.size(); ++b) {
        if (!links[b].armed(t)) { continue; }
        const auto &control = links[b].actuators();
        request[FlapIn[b]] = MaxFlap * channel(control.controls[0], -1., 1.);
        request[FlapIn[b] + 1] = MaxFlap * channel(control.controls[1], -1., 1.);
        request[frozen::Motor[FirstMotor[b]] - 1] = channel(control.controls[4], 0., 1.);
        if (b == 0) { request[frozen::Motor[3] - 1] = channel(control.controls[5], 0., 1.); }
    }
    return request;
}

mavlink_hil_sensor_t sample(unsigned b, uint64_t time, const State &x, const Kinematics &k,
                           const Generalized &nu, const Generalized &accel, const Mat3 &attitude,
                           const Vec3 &wind, double density)
{
    const auto &body = k.rigid[b];
    const Eigen::Map<const Mat3> mount(frozen::IMURot.data() + 9 * b);
    const Mat3 imu = body.R * mount;
    const Vec3 specific = imu.transpose() * (body.Jv * accel + body.bv - attitude.transpose() * Gravity);
    const Vec3 gyro = imu.transpose() * (body.Jw * nu);
    mavlink_hil_sensor_t msg{};
    msg.time_usec = time / 1000;
    msg.fields_updated = ImuFields;
    msg.xacc = specific.x(); msg.yacc = specific.y(); msg.zacc = specific.z();
    msg.xgyro = gyro.x(); msg.ygyro = gyro.y(); msg.zgyro = gyro.z();

    if (b == 0) {
        const Vec3 mag = (attitude * imu).transpose() * MagneticNed;
        const double height = -x[2];
        const double axial = std::max(0., x[6] - wind.x());
        msg.fields_updated |= AirFields;
        msg.xmag = mag.x(); msg.ymag = mag.y(); msg.zmag = mag.z();
        msg.abs_pressure = 1013.25 * std::pow(std::max(.01, 1. - 2.25577e-5 * height), 5.25588);
        msg.diff_pressure = .005 * density * axial * axial;
        msg.pressure_alt = height;
        msg.temperature = 15. - .0065 * height;
    }
    return msg;
}

struct Timing {
    uint64_t integrated{}, workOverruns{}, wakesOverTwoTicks{}, peakLateness{}, peakWork{};
    uint64_t longestReceiveGap{}, lastReceive{};
};

class Simulation {
public:
    explicit Simulation(const Options &opt) :
        grid_(selectAeroGrid(opt.aero)), propulsion_(PropulsionConfig::fromJson(opt.propulsion))
    {
        // Level, zero-flex transport fixture at 15 m/s, not a solved flight trim.
        x_[2] = -100.;
        x_[6] = 15.;
        servo_.initialize(Input::Zero());
    }

    void setRequest(const Input &u) { servo_.step(u); }
    const State &state() const { return x_; }
    const Propulsion &propulsion() const { return propulsion_; }

    void step()
    {
        const Mat3 attitude = frdAttitude(x_.segment<3>(3));
        const Vec3 wind = attitude.transpose() * windNed_;
        Generalized nu;
        nu << x_.segment<6>(6), x_.tail<12>();
        const auto k = kinematics(x_);
        MotorVector duty{};
        for (std::size_t i = 0; i < MotorCount; ++i) { duty[i] = servo_.applied[frozen::Motor[i] - 1]; }
        const auto &loads = propulsion_.step(duty, motorAxialSpeeds(k, nu, wind, grid_ != nullptr));
        const auto result = evaluateExact(k, attitude.transpose() * Gravity, nu, x_.segment<12>(12),
                                          servo_.applied, wind, loads, grid_);
        acceleration_ = result.acceleration;
        const Generalized next = nu + PhysicsStep * acceleration_;
        x_.head<3>() += PhysicsStep * attitude * next.head<3>();
        const Vec3 delta = PhysicsStep * next.segment<3>(3);
        const double angle = delta.norm();
        if (angle > 1.e-12) { x_.segment<3>(3) = eulerAngles(attitude * Eigen::AngleAxisd(angle, delta / angle).toRotationMatrix()); }
        x_.segment<12>(12) += PhysicsStep * next.tail<12>();
        x_.segment<6>(6) = next.head<6>();
        x_.tail<12>() = next.tail<12>();
        if (!x_.allFinite()) { throw std::runtime_error("non-finite HITL plant state"); }
    }

    void sensors(std::array<Link, BoardCount> &links, uint64_t stamp) const
    {
        const auto k = kinematics(x_);
        const Mat3 attitude = frdAttitude(x_.segment<3>(3));
        Generalized nu;
        nu << x_.segment<6>(6), x_.tail<12>();
        for (unsigned b = 0; b < links.size(); ++b) {
            links[b].sensor(sample(b, stamp, x_, k, nu, acceleration_, attitude,
                                   attitude.transpose() * windNed_, propulsion_.config().density));
        }
    }

private:
    const AeroGrid *grid_{};
    Propulsion propulsion_;
    State x_{State::Zero()};
    Generalized acceleration_{Generalized::Zero()};
    Vec3 windNed_{Vec3::Zero()};
    Actuators servo_{};
};

int run(const Options &opt)
{
    const bool network = opt.transport != Options::Transport::Dry;
    std::array<Link, BoardCount> links{};
    if (network) {
        for (unsigned i = 0; i < links.size(); ++i) {
            links[i].open(i, opt.port, opt.transport == Options::Transport::Loopback);
        }
    }
    Simulation sim(opt);
    Timing timing{};
    const uint64_t start = nowNs();
    const uint64_t steps = opt.duration == 0. ? UINT64_MAX : std::llround(opt.duration / PhysicsStep);
    std::array<double,BoardCount> consumed{};
    for (uint64_t tick = 0; tick < steps && !stopped; ++tick) {
        const uint64_t deadline = start + (tick + 1) * StepNs;
        const int err = waitUntil(deadline);
        if (err && !stopped) { throw std::system_error(err, std::generic_category(), "clock_nanosleep"); }
        if (stopped) { break; }
        const uint64_t wake = nowNs();
        const uint64_t late = wake > deadline ? wake - deadline : 0;
        timing.peakLateness = std::max(timing.peakLateness, late);
        timing.wakesOverTwoTicks += late > 2 * StepNs;
        if (network) {
            for (auto &link : links) { link.receive(); }
            const auto now = nowNs();
            if (timing.lastReceive) { timing.longestReceiveGap = std::max(now - timing.lastReceive, timing.longestReceiveGap); }
            timing.lastReceive = now;
            if (tick % SensorTicks == 0) { sim.setRequest(inputFrom(links, now)); }
        }
        sim.step();
        ++timing.integrated;
        const auto &power = sim.propulsion();
        if (network) {
            if ((tick + 1) % SensorTicks == 0) { sim.sensors(links, deadline); }
            const auto &load = power.loads();
            std::array<double,BoardCount> current{};
            for (unsigned b = 0; b < links.size(); ++b) {
                const unsigned m = FirstMotor[b];
                current[b] = load.phaseCurrent[m] * load.delayedDuty[m];
            }
            current[0] += load.phaseCurrent[3] * load.delayedDuty[3];
            for (unsigned b = 0; b < links.size(); ++b) {
                current[b] /= power.config().busEfficiency;
                consumed[b] += current[b] * PhysicsStep / 3.6;
                if (tick % 8000 == 0) {
                    links[b].maintenance(nowNs(), power.config().batteryVoltage, current[b], consumed[b]);
                }
            }
        }
        const uint64_t work = nowNs() - wake;
        timing.peakWork = std::max(timing.peakWork, work);
        timing.workOverruns += work > StepNs;
    }
    const double wall = (nowNs() - start) * 1.e-9;
    const double simSeconds = timing.integrated * PhysicsStep;
    std::cout << std::fixed << std::setprecision(6)
              << "{\"sim_s\":" << simSeconds << ",\"wall_s\":" << wall << ",\"rtf\":" << simSeconds / wall
              << ",\"sensor_target_hz\":" << 1. / (SensorTicks * PhysicsStep)
              << ",\"overruns\":" << timing.workOverruns << ",\"late_over_250us\":" << timing.wakesOverTwoTicks
              << ",\"max_late_us\":" << timing.peakLateness / 1000. << ",\"max_work_us\":" << timing.peakWork / 1000.
              << ",\"max_rx_gap_us\":" << timing.longestReceiveGap / 1000. << ",\"end_speed_mps\":" << sim.state().segment<3>(6).norm()
              << ",\"boards\":[";
    for (unsigned b = 0; network && b < links.size(); ++b) {
        const auto &s = links[b].stats();
        if (b) { std::cout << ','; }
        std::cout << "{\"sysid\":" << b + 1 << ",\"sensor_tx\":" << s.sensors << ",\"actuator_rx\":" << s.actuators
                  << ",\"discarded\":" << s.discarded << ",\"rtt_count\":" << s.rtts << ",\"min_rtt_us\":";
        if (s.rtts) { std::cout << s.minRtt / 1000.; } else { std::cout << "null"; }
        std::cout << ",\"corrected_act_age_us\":";
        if (s.correctedAgeCount) { std::cout << s.correctedAgeSum / (1000. * s.correctedAgeCount); }
        else { std::cout << "null"; }
        std::cout << '}';
    }
    std::cout << "]}\n";
    return 0;
}
} // namespace

int main(int argc, char *argv[])
{
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    try { return run(parse(argc, argv)); }
    catch (const std::exception &e) {
        std::cerr << "hitl_realtime_runner: " << e.what() << '\n';
        return 1;
    }
}
