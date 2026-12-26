#pragma once

#include "Aero.hpp"
#include "Propulsion.hpp"
#include <Eigen/Geometry>

namespace xin0 {

using State = Eigen::Matrix<double, 36, 1>;
using Generalized = Eigen::Matrix<double, 18, 1>;
using Matrix18 = Eigen::Matrix<double, 18, 18>;
using Jacobian = Eigen::Matrix<double, 3, 18>;
using Shape = Eigen::Matrix<double, 12, 1>;

struct Station {
    Vec3 r = Vec3::Zero();
    Mat3 R = Mat3::Identity();
    Jacobian Jv = Jacobian::Zero();
    Jacobian Jw = Jacobian::Zero();
    Vec3 bv = Vec3::Zero();
    Vec3 bw = Vec3::Zero();
};

struct Kinematics {
    std::array<Station, 5> rigid;
    std::array<Station, 4> midpoint;
    std::array<std::array<Station, 3>, 4> flex;
};

struct Evaluation {
    Matrix18 mass;
    Generalized acceleration, rhs, air, motor;
    Shape internal;
    Zones zoneWrench;
    Eigen::Matrix<double, 6, 1> thrust;
};

Mat3 skew(const Vec3 &v);
Mat3 coefficient(double angle);
Mat3 frdAttitude(const Vec3 &euler);
Vec3 eulerAngles(const Mat3 &rotation);
Vec3 rotationVector(const Mat3 &rotation);
Station transport(const Station &parent, const Vec3 &offset, const Mat3 &axes, const Generalized &nu);
Station arcFromMidpoint(const Station &mid, const Vec3 &a, const Vec3 &rate, int span,
                        double xi, const Generalized &nu, double length);
Kinematics kinematics(const State &x);
MotorVector motorAxialSpeeds(const State &x, const Vec3 &wind);
MotorVector motorAxialSpeeds(const Kinematics &k, const Generalized &nu, const Vec3 &wind, bool rearWing = false);
Evaluation evaluateExact(const State &x, const Input &u, const Vec3 &wind,
                         const PropulsionLoads &propulsion = {}, const AeroGrid *grid = nullptr);
Evaluation evaluateExact(const Kinematics &k, const Vec3 &gravity, const Generalized &nu, const Shape &shape,
                         const Input &u, const Vec3 &wind, const PropulsionLoads &propulsion, const AeroGrid *grid);

} // namespace xin0
