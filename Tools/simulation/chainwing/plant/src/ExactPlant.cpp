#include "ExactPlant.hpp"
#include "NominalPlantData.hpp"
#include <Eigen/LU>
#include <algorithm>
#include <cmath>

namespace xin0 {
namespace {

const Vec3 Ey = Vec3::UnitY();
const Mat3 BendAxes = Vec3(1., 0., 1.).asDiagonal();

template<std::size_t Size>
Vec3 vectorAt(const std::array<double, Size> &x, int k = 0)
{
    return Eigen::Map<const Vec3>(x.data() + 3 * k);
}

template<std::size_t Size>
Mat3 matrixAt(const std::array<double, Size> &x, int k)
{
    return Eigen::Map<const Mat3>(x.data() + 9 * k);
}

Station arcRotate(const Station &parent, const Vec3 &a, const Vec3 &rate, int span,
                  const Generalized &nu, double fraction, bool twistFirst)
{
    const int idx = 6 + 3 * span;
    const Vec3 phi = fraction * BendAxes * a;
    const Vec3 phiDot = fraction * BendAxes * rate;
    const Mat3 A = skew(phi);
    const Mat3 Ad = skew(phiDot);
    const Mat3 A2 = A * A;
    const Mat3 c = coefficient(phi.norm());
    const Mat3 E = Mat3::Identity() + c(0, 0) * A + c(1, 0) * A2;
    const Mat3 Jr = Mat3::Identity() - c(1, 0) * A + c(2, 0) * A2;
    const double radial = phi.dot(phiDot);
    const Mat3 Jrd = -c(1, 0) * Ad - c(1, 1) * radial * A +
        c(2, 0) * (A * Ad + Ad * A) + c(2, 1) * radial * A2;
    const Mat3 Ty = Eigen::AngleAxisd(fraction * a.y(), Ey).toRotationMatrix();
    Mat3 B = fraction * Jr * BendAxes;
    Mat3 Bd = fraction * Jrd * BendAxes;
    Mat3 relative;
    if (twistFirst) {
        relative = Ty * E;
        B.col(1) = fraction * E.transpose() * Ey;
        Bd.col(1) = -(Jr * phiDot).cross(B.col(1));
    } else {
        relative = E * Ty;
        B = (Ty.transpose() * B).eval();
        Bd = (Ty.transpose() * Bd - skew(fraction * rate.y() * Ey) * B).eval();
        B.col(1) = fraction * Ey;
    }
    Station s = parent;
    s.R = parent.R * relative;
    const Mat3 G = s.R * B;
    s.Jw.middleCols<3>(idx) += G;
    s.bw += (parent.Jw * nu).cross(G * rate) + s.R * (Bd * rate);
    return s;
}

Station arcTranslate(const Station &parent, const Vec3 &a, const Vec3 &rate, int span,
                     const Generalized &nu, double length, double offset, double direction)
{
    const Vec3 bend = BendAxes * a;
    const Vec3 bendDot = BendAxes * rate;
    const Vec3 curvature = bend.cross(Ey);
    const Vec3 curvatureDot = bendDot.cross(Ey);
    const Mat3 c = coefficient(offset * bend.norm());
    const double o2 = offset * offset;
    const double axial = offset * c(0, 0), radial = o2 * c(1, 0);
    const double axial1 = offset * o2 * c(0, 1), radial1 = o2 * o2 * c(1, 1);
    const double axial2 = offset * o2 * o2 * c(0, 2), radial2 = o2 * o2 * o2 * c(1, 2);
    const double u = bend.dot(bendDot), v = bendDot.squaredNorm();
    const double L = length * direction;
    const Vec3 local = L * (axial * Ey + radial * curvature);
    const Mat3 D = L * (axial1 * Ey * bend.transpose() +
                       radial1 * curvature * bend.transpose() - radial * skew(Ey) * BendAxes);
    const Vec3 bias = L * ((v * axial1 + u * u * axial2) * Ey +
        (v * radial1 + u * u * radial2) * curvature + 2. * u * radial1 * curvatureDot);
    Station s = transport(parent, local, Mat3::Identity(), nu);
    const Mat3 moving = parent.R * D;
    s.Jv.middleCols<3>(6 + 3 * span) += moving;
    s.bv += 2. * (parent.Jw * nu).cross(moving * rate) + parent.R * bias;
    return s;
}

Vec3 gradient(const Vec3 &a, const Vec3 &K)
{
    const Mat3 c = coefficient(a.y());
    const double mean = .5 * (K.x() + K.z());
    const double delta = .5 * (K.x() - K.z());
    return {(mean + delta * c(0, 0)) * a.x(),
            K.y() * a.y() + .5 * delta * a.y() * c(0, 1) * (a.x() * a.x() - a.z() * a.z()),
            (mean - delta * c(0, 0)) * a.z()};
}

} // namespace

Mat3 coefficient(double u)
{
    const double t = u * u;
    Mat3 c;
    if (std::abs(u) <= .5) {
        constexpr double Denominator[3][8] = {
            {1, -6, 120, -5040, 362880, -39916800, 6227020800., -1307674368000.},
            {2, -24, 720, -40320, 3628800, -479001600, 87178291200., -20922789888000.},
            {6, -120, 5040, -362880, 39916800., -6227020800., 1307674368000., -355687428096000.}
        };
        for (int i = 0; i < 3; ++i) {
            double y = 1. / Denominator[i][7], dy = 0., ddy = 0.;
            for (int j = 6; j >= 0; --j) {
                ddy = ddy * t + 2. * dy;
                dy = dy * t + y;
                y = y * t + 1. / Denominator[i][j];
            }
            c.row(i) << y, 2. * dy, 4. * ddy;
        }
    } else {
        const double s = std::sin(u), q = std::cos(u), h = 1. - q;
        c.row(0) << s / u, (u * q - s) / (t * u), ((3. - t) * s - 3. * u * q) / (t * t * u);
        c.row(1) << h / t, (u * s - 2. * h) / (t * t), (t * q - 5. * u * s + 8. * h) / (t * t * t);
        c.row(2) << (u - s) / (t * u), (3. * s - 2. * u - u * q) / (t * t * u),
            (8. * u + 7. * u * q + (t - 15.) * s) / (t * t * t * u);
    }
    return c;
}

Mat3 skew(const Vec3 &v)
{
    Mat3 m;
    m << 0., -v.z(), v.y(), v.z(), 0., -v.x(), -v.y(), v.x(), 0.;
    return m;
}

Mat3 frdAttitude(const Vec3 &angles)
{
    return (Eigen::AngleAxisd(angles.z(), Vec3::UnitZ()) * Eigen::AngleAxisd(angles.y(), Ey) *
            Eigen::AngleAxisd(angles.x(), Vec3::UnitX())).toRotationMatrix();
}

Vec3 eulerAngles(const Mat3 &R)
{
    return {std::atan2(R(2, 1), R(2, 2)),
            std::atan2(-R(2, 0), std::hypot(R(0, 0), R(1, 0))),
            std::atan2(R(1, 0), R(0, 0))};
}

Vec3 rotationVector(const Mat3 &R)
{
    const Eigen::AngleAxisd a(R);
    return a.angle() * a.axis();
}

Station transport(const Station &parent, const Vec3 &offset, const Mat3 &axes, const Generalized &nu)
{
    const Vec3 d = parent.R * offset;
    const Vec3 omega = parent.Jw * nu;
    Station s = parent;
    s.r += d;
    s.R *= axes;
    s.Jv -= skew(d) * parent.Jw;
    s.bv += parent.bw.cross(d) + omega.cross(omega.cross(d));
    return s;
}

Station arcFromMidpoint(const Station &mid, const Vec3 &a, const Vec3 &rate, int span,
                        double xi, const Generalized &nu, double length)
{
    const double t = xi - .5;
    const auto s = arcTranslate(mid, a, rate, span, nu, length, t, 1.);
    return arcRotate(s, a, rate, span, nu, t, false);
}

Kinematics kinematics(const State &x)
{
    using namespace frozen;
    Generalized nu;
    nu << x.segment<6>(6), x.tail<12>();
    Kinematics k;
    auto &base = k.rigid[0];
    base.Jv.leftCols<3>().setIdentity();
    base.Jw.middleCols<3>(3).setIdentity();
    base.bv = nu.segment<3>(3).cross(nu.head<3>());
    for (int j = 0; j < 4; ++j) {
        const auto a = x.segment<3>(12 + 3 * j);
        const auto rate = x.segment<3>(24 + 3 * j);
        const auto inlet = transport(k.rigid[FlexParent[j]], vectorAt(BParent, j), matrixAt(UParent, j), nu);
        const auto rotated = arcRotate(inlet, a, rate, j, nu, .5, true);
        auto &mid = k.midpoint[j];
        mid = arcTranslate(rotated, a, rate, j, nu, FlexLength[j], -.5, -1.);
        auto outlet = arcFromMidpoint(mid, a, rate, j, 1., nu, FlexLength[j]);
        outlet.R *= matrixAt(UChild, j).transpose();
        k.rigid[j + 1] = transport(outlet, -vectorAt(BChild, j), Mat3::Identity(), nu);
        for (int i = 0; i < 3; ++i) {
            k.flex[j][i] = i == 1 ? mid : arcFromMidpoint(mid, a, rate, j, Nodes[i], nu, FlexLength[j]);
        }
    }
    return k;
}

MotorVector motorAxialSpeeds(const State &x, const Vec3 &wind)
{
    Generalized nu;
    nu << x.segment<6>(6), x.tail<12>();
    return motorAxialSpeeds(kinematics(x), nu, wind);
}

MotorVector motorAxialSpeeds(const Kinematics &k, const Generalized &nu, const Vec3 &wind, bool rearWing)
{
    MotorVector result{};
    for (std::size_t j = 0; j < MotorCount; ++j) {
        const auto &body = k.rigid[frozen::MotorBody[j] - 1];
        const auto hub = transport(body, vectorAt(rearWing ? frozen::MotorArm : frozen::LegacyMotorArm, j), Mat3::Identity(), nu);
        result[j] = (hub.R * vectorAt(frozen::MotorAxis, j)).dot(hub.Jv * nu - wind);
    }
    return result;
}

Evaluation evaluateExact(const State &x, const Input &u, const Vec3 &wind,
                         const PropulsionLoads &propulsion, const AeroGrid *grid)
{
    Generalized nu;
    nu << x.segment<6>(6), x.tail<12>();
    const Vec3 g = frdAttitude(x.segment<3>(3)).transpose() * vectorAt(frozen::Gravity);
    return evaluateExact(kinematics(x), g, nu, x.segment<12>(12), u, wind, propulsion, grid);
}

Evaluation evaluateExact(const Kinematics &k, const Vec3 &g, const Generalized &nu, const Shape &shape,
                         const Input &u, const Vec3 &wind, const PropulsionLoads &propulsion, const AeroGrid *grid)
{
    using namespace frozen;
    Evaluation out;
    out.mass.setZero();
    out.rhs.setZero();
    out.air.setZero();
    out.motor.setZero();
    out.zoneWrench.setZero();

    for (int i = 0; i < 9; ++i) {
        const bool rigid = i < 5;
        const Station &s = rigid ? k.rigid[i] : k.midpoint[i - 5];
        const double m = rigid ? RigidMass[i] : FlexMass[i - 5];
        const Mat3 Icg = rigid ? matrixAt(RigidI, i) : matrixAt(FlexIcg, i - 5);
        const Vec3 offset = rigid ? Vec3::Zero().eval() : vectorAt(FlexOffset, i - 5);
        const Mat3 S = skew(offset);
        const Mat3 I = Icg - m * S * S;
        Eigen::Matrix<double, 6, 6> spatial;
        spatial << m * Mat3::Identity(), -m * S, m * S, I;
        Eigen::Matrix<double, 6, 18> J;
        J << s.R.transpose() * s.Jv, s.R.transpose() * s.Jw;
        const Vec3 w = J.bottomRows<3>() * nu;
        const Vec3 force = m * (s.R.transpose() * g);
        Wrench inertial, gravity, bias;
        inertial << m * w.cross(w.cross(offset)), w.cross(I * w);
        gravity << force, offset.cross(force);
        bias << s.R.transpose() * s.bv, s.R.transpose() * s.bw;
        out.mass.noalias() += J.transpose() * spatial * J;
        out.rhs.noalias() += J.transpose() * (gravity - inertial - spatial * bias);
    }
    out.mass = .5 * (out.mass + out.mass.transpose()).eval();

    Flaps flap;
    for (int i = 0; i < 10; ++i) {
        flap(i) = Rad * u(Servo[i] - 1);
    }
    const Aero aero(flap, grid, propulsion.busCurrent / 80.);
    for (int z = 0; z < 10; ++z) {
        const int j = ZoneFlex[z] - 1;
        const auto rigid = j < 0 ? transport(k.rigid[ZoneBody[z] - 1],
            vectorAt(ZoneOffset, z), Mat3::Identity(), nu) : Station{};
        const Vec3 ref = j < 0 ? rigid.r : k.midpoint[j].r;
        for (int i = j < 0 ? 1 : 0; i <= (j < 0 ? 1 : 2); ++i) {
            const Station &s = j < 0 ? rigid : k.flex[j][i];
            const Mat3 R = j < 0 ? s.R : s.R * matrixAt(FlexToFRD, j);
            const Wrench w = aero.station(z, i, s.Jv * nu - wind, s.Jw * nu, R);
            out.zoneWrench.col(z) += w;
            out.zoneWrench.col(z).tail<3>() += (s.r - ref).cross(w.head<3>());
            out.air.noalias() += s.Jv.transpose() * w.head<3>() + s.Jw.transpose() * w.tail<3>();
        }
    }
    for (int j = 0; j < 6; ++j) {
        const int b = MotorBody[j] - 1;
        const auto s = transport(k.rigid[b], vectorAt(grid ? MotorArm : LegacyMotorArm, j), Mat3::Identity(), nu);
        const Vec3 axis = s.R * vectorAt(MotorAxis, j);
        out.thrust(j) = propulsion.thrust[j];
        out.motor.noalias() += s.Jv.transpose() * (out.thrust(j) * axis) +
                               s.Jw.transpose() * (propulsion.torque[j] * axis);
    }

    const Eigen::Map<const Eigen::Matrix<double, 12, 12>> K(Ka.data()), D(Da.data());
    for (int j = 0; j < 4; ++j) {
        const int i = 3 * j;
        const auto a = shape.segment<3>(i);
        const auto rate = nu.segment<3>(6 + i);
        const Vec3 spring = K.diagonal().segment<3>(i);
        out.internal.segment<3>(i) = gradient(vectorAt(Rest, j), spring) - gradient(a, spring) -
                                      D.block<3, 3>(i, i) * rate;
    }
    out.rhs += out.air + out.motor;
    out.rhs.tail<12>() += out.internal;
    out.acceleration = out.mass.partialPivLu().solve(out.rhs);
    return out;
}

} // namespace xin0
