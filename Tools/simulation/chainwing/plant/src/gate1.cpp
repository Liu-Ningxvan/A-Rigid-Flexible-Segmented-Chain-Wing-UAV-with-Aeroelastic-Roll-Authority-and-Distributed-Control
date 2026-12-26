#include "ExactPlant.hpp"
#include "GateData.hpp"
#include "Actuators.hpp"

#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace {
using namespace xin0;

template<typename Matrix, std::size_t N>
Eigen::Map<const Matrix> map(const std::array<double, N> &buf)
{
    return Eigen::Map<const Matrix>(buf.data());
}

constexpr std::array<const char *, 18> Dofs{"u", "v", "w", "p", "q", "r",
    "LF1_x", "LF1_y", "LF1_z", "LF2_x", "LF2_y", "LF2_z",
    "RF1_x", "RF1_y", "RF1_z", "RF2_x", "RF2_y", "RF2_z"};

bool compare(std::string_view test, const State &x, const Input &u, const Vec3 &wind,
             const Zones &reference, const Generalized &acceleration, const Matrix18 &mass,
             const Generalized &rhs, const Generalized &qAir, const Generalized &qMotor,
             const Shape &internal, std::ostream &csv)
{
    // The archived MATLAB fixture supplies forces from its original linear actuator.
    PropulsionLoads fixture{};
    for (std::size_t i = 0; i < MotorCount; ++i) {
        fixture.thrust[i] = frozen::MaxThrust[i] * std::clamp(u[frozen::Motor[i]-1], 0., 1.);
    }
    const Evaluation result = evaluateExact(x, u, wind, fixture);
    const std::array<const char *, 6> components{"Fx", "Fy", "Fz", "Mx", "My", "Mz"};
    Eigen::Matrix<double, 6, 9> expected = Eigen::Matrix<double, 6, 9>::Zero(), actual = expected;
    for (int j = 0; j < 10; ++j) {
        actual.col(ZoneSegment[j]) += result.zoneWrench.col(j);
        expected.col(ZoneSegment[j]) += reference.col(j);
    }
    auto record = [&](std::string_view group, const char *name, const char *component,
                      std::string_view units, double ref, double measured) {
        csv << test << ',' << group << ',' << name << ',' << component << ',' << units
            << ',' << ref << ',' << measured << ',' << measured - ref << '\n';
    };
    for (int j = 0; j < 9; ++j) {
        for (int i = 0; i < 6; ++i) {
            record("wrench", Segments[j], components[i], i < 3 ? "N" : "N*m", expected(i, j), actual(i, j));
        }
    }
    for (int j = 0; j < 18; ++j) {
        record("acceleration", Dofs[j], "dot", j < 3 ? "m/s^2" : "rad/s^2",
            acceleration[j], result.acceleration[j]);
    }
    const auto d = (actual - expected).cwiseAbs();
    const auto a = (result.acceleration - acceleration).cwiseAbs();
    const double zoneError = (result.zoneWrench - reference).cwiseAbs().maxCoeff();
    const double massError = (mass - result.mass).cwiseAbs().maxCoeff();
    const double rhsError = (rhs - result.rhs).cwiseAbs().maxCoeff();
    const double airError = (qAir - result.air).cwiseAbs().maxCoeff();
    const double motorError = (qMotor - result.motor).cwiseAbs().maxCoeff();
    const double elasticError = (internal - result.internal).cwiseAbs().maxCoeff();
    std::cout << test << " force=" << d.topRows<3>().maxCoeff()
        << " moment=" << d.bottomRows<3>().maxCoeff() << " body_linear_accel=" << a.head<3>().maxCoeff()
        << " angular_accel=" << a.tail<15>().maxCoeff() << " all_10_zones=" << zoneError
        << " mass=" << massError << " rhs=" << rhsError << " air=" << airError
        << " motor=" << motorError << " elastic=" << elasticError << '\n';
    return result.acceleration.allFinite() && zoneError < 1.e-9 && massError < 1.e-9 &&
           rhsError < 1.e-9 && a.maxCoeff() < 1.e-8;
}

bool testActuators()
{
    Actuators model;
    model.initialize(Input::Zero());
    Input request = Input::Constant(100.);
    const int servo = frozen::Servo[0] - 1, motor = frozen::Motor[0] - 1;
    for (int i = 0; i < 80; ++i) {
        model.step(request);
        const double a = std::clamp((i - frozen::DelayTicks[servo] + 1) * .6, 0., 20.);
        constexpr double b = 1.;
        if (std::abs(model.applied[servo] - a) > 1.e-12 || std::abs(model.applied[motor] - b) > 1.e-12) {
            return false;
        }
    }
    request.setConstant(-100.);
    for (int i = 0; i < 120; ++i) {
        model.step(request);
    }
    return std::abs(model.applied[servo] + 20.) < 1.e-12 && std::abs(model.applied[motor]) < 1.e-12;
}

} // namespace

int main(int argc, char **argv)
{
    if (argc != 2) {
        std::cerr << "usage: xin0_gate1 /path/to/Gate1_MATLAB_CPP.csv\n";
        return 2;
    }
    std::ofstream csv(argv[1]);
    if (!csv) {
        throw std::runtime_error("could not create comparison CSV");
    }
    csv << "case,quantity,segment_or_dof,component,unit,MATLAB,C++,difference\n" << std::setprecision(17);
    std::cout << std::setprecision(10);
    const bool trim = compare("20mps_2kg_archived_v3", map<State>(gate::StateTrim),
        map<Input>(gate::InputTrim), map<Vec3>(gate::WindTrim), map<Zones>(gate::WrenchTrim),
        map<Generalized>(gate::AccelerationTrim), map<Matrix18>(gate::MassTrim),
        map<Generalized>(gate::RhsTrim), map<Generalized>(gate::AeroTrim),
        map<Generalized>(gate::MotorTrim), map<Shape>(gate::InternalTrim), csv);
    const bool dynamic = compare("off_trim_rates_and_wind", map<State>(gate::StateDynamic),
        map<Input>(gate::InputDynamic), map<Vec3>(gate::WindDynamic), map<Zones>(gate::WrenchDynamic),
        map<Generalized>(gate::AccelerationDynamic), map<Matrix18>(gate::MassDynamic),
        map<Generalized>(gate::RhsDynamic), map<Generalized>(gate::AeroDynamic),
        map<Generalized>(gate::MotorDynamic), map<Shape>(gate::InternalDynamic), csv);
    const Flaps flap = Flaps::Constant(19. * Rad);
    const Aero aero(flap);
    AeroDomain extrapolation;
    const auto zero = aero.station(0, 1, Vec3::Zero(), Vec3(1., 2., 3.), Mat3::Identity());
    const auto fast = aero.station(0, 1, Vec3(54., 13., 18.), Vec3(1., 2., 3.),
                                   Mat3::Identity(), &extrapolation);
    const auto calibration = aero.station(0, 1, Vec3(25., 0., 0.), Vec3(1., 2., 3.), Mat3::Identity());
    const bool unrestricted = zero.norm() == 0. && fast.allFinite() &&
        (fast - calibration).norm() > 1. && extrapolation.speed && extrapolation.alpha && extrapolation.flap;
    const bool actuators = testActuators();
    std::cout << "zero_speed_wrench=" << zero.norm() << " high_speed_wrench_norm=" << fast.norm()
              << " extrapolation=" << (unrestricted ? "PASS" : "FAIL")
              << " actuator_step_and_sign=" << (actuators ? "PASS" : "FAIL") << '\n';
    return trim && dynamic && unrestricted && actuators ? 0 : 1;
}
