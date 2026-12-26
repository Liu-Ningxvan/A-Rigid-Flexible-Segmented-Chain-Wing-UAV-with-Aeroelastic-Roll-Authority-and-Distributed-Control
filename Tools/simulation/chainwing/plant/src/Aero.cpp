#include <algorithm>
#include "Aero.hpp"
#include "AeroData.hpp"
#include "AeroProfileNewRearWing.hpp"
#include <stdexcept>
#include <string_view>
#include <cmath>

namespace xin0 {
namespace {
using namespace aerodata;

template<int Rows, int Columns>
using MatMap = Eigen::Map<const Eigen::Matrix<double, Rows, Columns>>;

} // namespace

void AeroDomain::add(const AeroDomain &other)
{
    speed += other.speed;
    alpha += other.alpha;
    beta += other.beta;
    flap += other.flap;
}

const AeroGrid *selectAeroGrid(const char *profile)
{
    const std::string_view name = profile ? profile : "";
    if ((name.empty() || name == "new-rear-wing") && new_rear_wing::Table.valid() &&
        new_rear_wing::Inner.valid()) { return &new_rear_wing::Table; }
    throw std::invalid_argument("The requested aerodynamic profile has no valid CFD table");
}

Aero::Aero(const Flaps &angles, const AeroGrid *grid, double slipstream)
    : flap_(angles), grid_(grid), slipstream_(std::clamp(slipstream, 0., 1.))
{
    // The archived polynomial is only needed by the independent MATLAB
    // dynamics fixture. Never prepare its coefficients in the Xin2 CFD path.
    if (grid_ == &new_rear_wing::Table) { return; }
    const Flaps d = angles - Eigen::Map<const Flaps>(Delta0.data());
    const Flaps d2 = d.cwiseAbs2();
    const Flaps d3 = d2.cwiseProduct(d);
    for (int i = 0; i < 10; ++i) {
        outsideFlap_ |= angles[i] < ControlMin[i] - 1.e-12 || angles[i] > ControlMax[i] + 1.e-12;
    }
    for (int z = 0; z < 10; ++z) {
        deflection_.col(z) = MatMap<6, 10>(U1.data() + 60 * z) * d +
            MatMap<6, 10>(U2.data() + 60 * z) * d2 + MatMap<6, 10>(U3.data() + 60 * z) * d3;
    }
}

Wrench Aero::station(int z, int slot, const Vec3 &relativeAir, const Vec3 &omega,
                     const Mat3 &frdInFrame, AeroDomain *domain) const
{
    if (z < 0 || z >= 10 || slot < 0 || slot >= 3) { throw std::out_of_range("aero station"); }
    const double weight = Weight[slot + 3 * z];
    if (weight == 0.) {
        return Wrench::Zero();
    }
    const Vec3 v = frdInFrame.transpose() * relativeAir;
    const Vec3 w = frdInFrame.transpose() * omega;
    const double speed = v.norm();
    const double alpha = std::atan2(v.z(), v.x());
    const double beta = std::atan2(v.y(), std::hypot(v.x(), v.z()));
    const double a = alpha - Alpha0[z];
    const double b = beta - Beta0[z];
    if (domain) {
        if (grid_) {
            const double values[4]={speed,alpha,beta,flap_[z]};
            unsigned *fields[4]={&domain->speed,&domain->alpha,&domain->beta,&domain->flap};
            for (int i=0;i<4;++i) {
                const auto &ax=grid_->axes[i];
                *fields[i]+=values[i]<ax.knots[0] || values[i]>ax.knots[ax.size-1];
            }
        } else {
        domain->speed += speed < SpeedsRange[0] || speed > SpeedsRange[1];
        domain->alpha += alpha < AlphaDataRange[0] * Rad || alpha > AlphaDataRange[1] * Rad;
        domain->beta += std::abs(beta) > BetaDataRange[1] * Rad;
        domain->flap += outsideFlap_;
        }
    }

    if (grid_ && grid_ == &new_rear_wing::Table) {
        namespace nr = new_rear_wing;
        const bool passive = (z==1 || z==3 || z==6 || z==8);
        const bool wing = (z==2 || z==4 || z==7 || z==9);
        const auto cell = grid_->query(z,{speed,alpha,beta,passive ? 0. : flap_[z]});
        const auto load = [&](const AeroCell &c) -> Wrench {
            return c.stallScale*Eigen::Map<const Wrench>(c.coefficient.data())+
                slipstream_*Eigen::Map<const Wrench>(c.slipstream.data());
        };
        Wrench combined = load(cell);
        if (wing && flap_[z-1]!=0.) {
            combined += load(nr::Inner.query(z,{speed,alpha,0.,flap_[z-1]}));
        }
        const Wrench rateLoad=Eigen::Map<const Eigen::Matrix<double,6,3>>(nr::Rate.data()+18*z)*w;
        Wrench out=.5*Density*weight*(speed*speed*combined.cwiseProduct(
            Eigen::Map<const Wrench>(nr::Scale.data()+6*z))+speed*rateLoad);
        Wrench world;
        world.head<3>()=frdInFrame*out.head<3>();
        world.tail<3>()=frdInFrame*out.tail<3>();
        return world;
    }

    const Vec3 length(Span[z], Chord[z], Span[z]);
    // Continue applying actual dynamic pressure and rate loads. Only the
    // fitted speed dependence of the coefficients stops at the data boundary.
    const double coefficientSpeed = std::min(speed, SpeedsRange[1]);
    const Vec3 motion(a, b, (coefficientSpeed - Vref[z]) / Vref[z]);
    const MatMap<6, 8> derivatives(Motion.data() + 48 * z);
    Wrench coeff = Eigen::Map<const Wrench>(C0.data() + 6 * z) + derivatives.leftCols<3>() * motion +
        Eigen::Map<const Wrench>(Alpha2.data() + 6 * z) * (a * a) +
        Eigen::Map<const Wrench>(Beta2.data() + 6 * z) * (b * b) + deflection_.col(z);

    if (grid_) {
        const AeroCell cell = grid_->query(z, {speed, alpha, beta, flap_[z]});
        coeff = cell.stallScale * Eigen::Map<const Wrench>(cell.coefficient.data()) +
                slipstream_ * Eigen::Map<const Wrench>(cell.slipstream.data());
    }

    // Combine dynamic pressure with 1/V analytically before evaluating rate loads.
    const Wrench local = (.5 * Density * Area[z] * weight) * (speed * speed * coeff +
        (.5 * speed) * derivatives.middleCols<3>(3) * w.cwiseProduct(length));
    Wrench result;
    result.head<3>() = frdInFrame * local.head<3>();
    result.tail<3>() = frdInFrame * local.tail<3>().cwiseProduct(length);
    return result;
}

} // namespace xin0
