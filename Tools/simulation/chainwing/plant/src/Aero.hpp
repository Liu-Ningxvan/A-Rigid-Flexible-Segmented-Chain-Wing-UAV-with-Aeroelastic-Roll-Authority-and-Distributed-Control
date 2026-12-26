#pragma once

#include "AeroGrid.hpp"
#include <Eigen/Core>
#include <array>

namespace xin0 {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Wrench = Eigen::Matrix<double, 6, 1>;
using Input = Eigen::Matrix<double, 16, 1>;
using Flaps = Eigen::Matrix<double, 10, 1>;
using Zones = Eigen::Matrix<double, 6, 10>;
inline constexpr double Pi = 3.14159265358979323846;
inline constexpr double Rad = Pi / 180.;
inline constexpr std::array<double, 3> Nodes{.1127016653792583, .5, .8872983346207417};
// Zero-based mapping from coefficient zone to physical segment.
inline constexpr std::array<int, 10> ZoneSegment{0, 1, 2, 3, 4, 0, 5, 6, 7, 8};
inline constexpr std::array<const char *, 9> Segments{"C0", "LF1", "F1", "LF2", "F2", "RF1", "R1", "RF2", "R2"};
inline constexpr std::array<int, 5> RigidLink{0, 2, 4, 6, 8};
inline constexpr std::array<int, 4> FlexLink{1, 3, 5, 7};
inline constexpr std::array<int, 4> FlexParent{0, 1, 0, 3};
inline constexpr std::array<const char *, 10> FlapNames{
    "C0L", "F1_in", "F1_out", "F2_in", "F2_out", "C0R", "R1_in", "R1_out", "R2_in", "R2_out"
};

struct AeroDomain {
    unsigned speed{}, alpha{}, beta{}, flap{};
    void add(const AeroDomain &other);
};

const AeroGrid *selectAeroGrid(const char *profile);

class Aero {
public:
    explicit Aero(const Flaps &angles, const AeroGrid *grid = nullptr, double slipstream = 0.);
    Wrench station(int zone, int slot, const Vec3 &relativeAir, const Vec3 &omega,
                   const Mat3 &frdInFrame, AeroDomain *domain = nullptr) const;

private:
    Flaps flap_;
    const AeroGrid *grid_{};
    double slipstream_{};
    Zones deflection_;
    bool outsideFlap_{};
};

} // namespace xin0
