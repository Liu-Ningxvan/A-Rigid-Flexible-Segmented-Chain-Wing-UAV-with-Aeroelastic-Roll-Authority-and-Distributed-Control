#include "Actuators.hpp"
#include "AeroGrid.hpp"
#include "Propulsion.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>

namespace {
using namespace xin0;

MotorVector six(double value)
{
    MotorVector v{};
    v.fill(value);
    return v;
}

void require(bool ok, const char *what)
{
    if (!ok) { throw std::runtime_error(what); }
}

double run(Propulsion &plant, double duty, double speed, unsigned steps)
{
    for (unsigned i = 0; i < steps; ++i) { plant.step(six(duty), six(speed)); }
    return plant.loads().omega[0];
}

void stepResponse(const PropulsionConfig &config)
{
    for (double speed : {0., 10., 12.5, 15., 20.}) {
        Propulsion rotor(config);
        const double a = run(rotor, .35, speed, 32000);
        const double b = run(rotor, .55, speed, 32000);
        double up10 = -1., up90 = -1., down10 = -1., down90 = -1.;
        double up63 = -1., down63 = -1.;
        const double room = b - a;
        require(room > 0., "speed did not increase with the duty step");
        run(rotor, .35, speed, 32000);
        double current = 0.;
        for (unsigned t = 0; t < 24000; ++t) {
            const auto &l = rotor.step(six(.55), six(speed));
            const double ratio = (l.omega[0] - a) / room;
            if (up10 < 0. && ratio >= .1) { up10 = t * PhysicsStep; }
            if (up63 < 0. && ratio >= .6321205588) { up63 = t * PhysicsStep; }
            if (up90 < 0. && ratio >= .9) { up90 = t * PhysicsStep; }
            current = l.busCurrent;
            require(std::abs(std::accumulate(l.torque.begin(), l.torque.end(), 0.)) < 1.e-12,
                    "mirror pair net rotor torque");
        }
        bool noDeo = false;
        for (unsigned t = 0; t < 24000; ++t) {
            const auto &l = rotor.step(six(.35), six(speed));
            const double ratio = (b-l.omega[0]) / room;
            if (down10 < 0. && ratio >= .1) { down10 = t * PhysicsStep; }
            if (down63 < 0. && ratio >= .6321205588) { down63 = t * PhysicsStep; }
            if (down90 < 0. && ratio >= .9) { down90 = t * PhysicsStep; }
            if (l.delayedDuty[0] == .35 && l.phaseCurrent[0] == 0.) {
                noDeo = true;
                require(l.torque[0] == 0., "coasting torque reaction");
            }
        }
        require(noDeo && up10 >= 0. && up90 > up10 && down90 > down10, "non-physical step response");
        require(up90 - up10 < down90 - down10, "acceleration must beat coast-down");
        std::cout << "axial_m_s=" << speed << " rise_10_90_ms=" << 1000.*(up90-up10)
                  << " fall_10_90_ms=" << 1000.*(down90-down10)
                  << " duty_step_to_rise63_ms=" << 1000.*up63 << " duty_step_to_fall63_ms=" << 1000.*down63
                  << " bus_at_55_A=" << current << '\n';
    }
}

void restart(const PropulsionConfig &config)
{
    Propulsion model(config);
    for (unsigned t = 0; t < 120; ++t) {
        require(model.step(six(.55), six(0.)).phaseCurrent[0] == 0., "early ESC drive");
    }
    require(model.step(six(.55), six(0.)).phaseCurrent[0] > 0., "15 ms ESC delay");
    run(model, .55, 0., 8000);
    run(model, 0., 10., 48000);
    require(model.loads().omega[0] == 0., "rotor failed to stop");
    require(model.loads().thrust[0] < 0., "stationary propeller drag");
    for (unsigned t = 0; t < 120; ++t) {
        require(model.step(six(.55), six(10.)).phaseCurrent[0] == 0., "late throttle was not delayed");
    }
    for (unsigned t = 0; t < 2800; ++t) {
        require(model.step(six(.55), six(10.)).phaseCurrent[0] == 0., "restart occurred in dead time");
    }
    require(model.step(six(.55), six(10.)).phaseCurrent[0] > 0., "restart failed");
    std::cout << "esc_transport_ms=15 restart_from_delayed_duty_ms=350\n";

    PropulsionConfig bypass = config;
    bypass.enableSensorlessRestartDelay = false;
    Propulsion direct(bypass);
    run(direct, .55, 0., 8000);
    run(direct, 0., 10., 48000);
    require(direct.loads().omega[0] == 0., "bypass fixture failed to stop");
    run(direct, .55, 10., 121);
    require(direct.loads().phaseCurrent[0] > 0., "disabled restart delay applied");
}

void pchip()
{
    constexpr double speeds[]{10., 12.5, 15., 20., 25.};
    constexpr double alpha[]{-6.*Rad, 0., 16.*Rad};
    constexpr double beta[]{-20.*Rad, 20.*Rad};
    constexpr double flap[]{-20.*Rad, 0., 20.*Rad};
    std::array<AeroCell, AeroGrid::Zones * 5 * 3 * 2 * 3> cells{};
    std::size_t i = 0;
    for (std::size_t z = 0; z < AeroGrid::Zones; ++z) {
        for (double v : speeds) for (double a : alpha) for (double b : beta) for (double f : flap) {
            auto &c = cells[i++];
            c.coefficient[0] = .01*v + 2.*a + b + f + z;
            c.slipstream[0] = .3*a + .2*f;
            c.stallScale = 1. - std::max(0., a*f);
        }
    }
    const AeroGrid grid{{{{speeds,5},{alpha,3},{beta,2},{flap,3}}}, cells.data(), cells.size()};
    require(grid.valid(), "grid dimensions");
    const std::array<double, 4> p{17., 5.*Rad, .15, 10.*Rad};
    const auto e = grid.query(4, p);
    require(std::abs(e.coefficient[0] - (.01*p[0]+2.*p[1]+p[2]+p[3]+4.)) < 1.e-12, "PCHIP recovers linear field");
    const auto edge = grid.query(1, {25., 16.*Rad, 20.*Rad, 20.*Rad});
    const auto outside = grid.query(1, {200., 90.*Rad, 90.*Rad, 100.*Rad});
    require(edge.coefficient == outside.coefficient && edge.stallScale == outside.stallScale, "smooth grid clamp");
    require(std::abs(edge.stallScale - (1.-16.*Rad*20.*Rad)) < 1.e-12, "coupled stall value");
    require(edge.slipstream[0] > 0., "missing slipstream increment");
    bool absent = false;
    try { selectAeroGrid("missing-profile"); }
    catch (const std::invalid_argument &) { absent = true; }
    require(absent && !AeroGrid{}.valid(), "missing and empty grids rejected");
    const auto *rear = selectAeroGrid("new-rear-wing");
    require(rear && rear->valid() && rear->count == 44100, "populated Xin2 grid");
    require(selectAeroGrid(nullptr) == rear && selectAeroGrid("") == rear, "Xin2 is the runtime default");
    bool badZone = false;
    try { rear->query(AeroGrid::Zones, {}); }
    catch (const std::out_of_range &) { badZone = true; }
    require(badZone, "invalid zone rejected");
    auto truncated = *rear;
    --truncated.count;
    bool badSize = false;
    try { truncated.query(0, {}); }
    catch (const std::invalid_argument &) { badSize = true; }
    require(badSize, "truncated table rejected");
}
} // namespace

int main(int argc, char **argv)
{
    try {
        const auto config = PropulsionConfig::fromJson(argc > 1 ? argv[1] : nullptr);
        std::cout << std::fixed << std::setprecision(3);
        stepResponse(config);
        restart(config);
        Propulsion nominal(config);
        run(nominal, .3581506312, 15., 32000);
        const double nominalAmps = nominal.loads().busCurrent;
        require(std::isfinite(nominalAmps) && nominalAmps > 0., "Xin2 15 m/s trim current");
        std::cout << "trim_15m_s_bus_a=" << nominalAmps << '\n';
        // Preserve the independent higher-demand 6S propulsion regression point.
        Propulsion cruise(config);
        run(cruise, .460145926, 20., 32000);
        const double current = cruise.loads().busCurrent;
        require(current >= 10. && current <= 30. && current > nominalAmps, "higher-demand 6S current");
        std::cout << "higher_demand_20m_s_bus_a=" << current << '\n';
        pchip();
    } catch (const std::exception &ex) {
        std::cerr << ex.what() << '\n';
        return 1;
    }
    return 0;
}
