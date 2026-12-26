// [Chainwing Xin2] 核心控制律｜在保留的 xin1 命名空间内实现两种 Xin2 架构共用的控制计算。
#include "Xin1Control.hpp"
#include "data_profiles/RslsCommonConfig.hpp"

#include <cmath>

namespace rsls { namespace xin1 {
namespace {

using Mat3 = rsls::Array<Vec3, 3>;
constexpr double pi = 3.1415926535897932384626433832795;
constexpr double FastStepSec = static_cast<double>(rsls::profiles::FastStep);

inline constexpr DecoderGeometry DefaultGeometry{
{{1.,0.,0., 0.,1.,0., 0.,0.,1.,
  1.,0.,0., 0.,1.,0., 0.,0.,1.,
  1.,0.,0., 0.,1.,0., 0.,0.,1.,
  1.,0.,0., 0.,1.,0., 0.,0.,1.,
  1.,0.,0., 0.,1.,0., 0.,0.,1.}},
{{1.,0.,0., 0.,-1.,0., 0.,0.,-1.,
  1.,0.,0., 0.,-1.,0., 0.,0.,-1.,
  1.,0.,0., 0.,1.,0.,  0.,0.,1.,
  1.,0.,0., 0.,1.,0.,  0.,0.,1.}},
{{1.,0.,0., 0.,-1.,0., 0.,0.,-1.,
  1.,0.,0., 0.,-1.,0., 0.,0.,-1.,
  1.,0.,0., 0.,1.,0.,  0.,0.,1.,
  1.,0.,0., 0.,1.,0.,  0.,0.,1.}},
{{.5, .5, .5, .5}},
0.};

template<typename Coefficient>
inline double dot(const Coefficient *a, const double *b, std::size_t n) noexcept
{
	double answer = 0.;
	for (std::size_t j = 0; j < n; ++j) { answer += double(a[j]) * b[j]; }
	return answer;
}

Mat3 load(const double *ptr) noexcept
{
	Mat3 m{};
	for (auto &r : m) { for (double &v : r) { v = *ptr++; } }
	return m;
}

Mat3 transposed(const Mat3 &m) noexcept
{
	Mat3 result{};
	for (unsigned r = 0; r < 3; ++r) {
		for (unsigned c = 0; c < 3; ++c) { result[r][c] = m[c][r]; }
	}
	return result;
}

Vec3 mul(const Mat3 &m, const Vec3 &v) noexcept
{
	return {dot(m[0].data(), v.data(), 3), dot(m[1].data(), v.data(), 3), dot(m[2].data(), v.data(), 3)};
}

Mat3 mul(const Mat3 &m, const Mat3 &n) noexcept
{
	const Mat3 nt = transposed(n);
	Mat3 result{};
	for (unsigned r = 0; r < 3; ++r) {
		for (unsigned c = 0; c < 3; ++c) { result[r][c] = dot(m[r].data(), nt[c].data(), 3); }
	}
	return result;
}

Mat3 turnY(double a) noexcept
{
	const double c = std::cos(a), s = std::sin(a);
	return {{{c, 0., s}, {0., 1., 0.}, {-s, 0., c}}};
}

bool solve3(Mat3 m, Vec3 b, Vec3 &solution) noexcept
{
	for (unsigned j = 0; j < 3; ++j) {
		unsigned pivot = j;
		for (unsigned i = j + 1; i < 3; ++i) {
			if (::fabs(m[i][j]) > ::fabs(m[pivot][j])) { pivot = i; }
		}
		if (::fabs(m[pivot][j]) < 1.e-10) { return false; }
		rsls::swapValues(m[j], m[pivot]);
		rsls::swapValues(b[j], b[pivot]);
		for (unsigned i = j + 1; i < 3; ++i) {
			const double scale = m[i][j] / m[j][j];
			for (unsigned k = j + 1; k < 3; ++k) { m[i][k] -= scale * m[j][k]; }
			b[i] -= scale * b[j];
		}
	}
	for (int j = 2; j >= 0; --j) {
		for (int k = j + 1; k < 3; ++k) { b[j] -= m[j][k] * solution[k]; }
		solution[j] = b[j] / m[j][j];
	}
	return true;
}

bool relativeRate(double x, double y, double f, const Vec3 &rateParent,
                  const Vec3 &rateChild, Vec3 &rate) noexcept
{
    const Mat3 r1 = turnY(f*y), r2 = turnY((1.-f)*y);
    const double cx = std::cos(x), sx = std::sin(x);
    const Mat3 rX{{{1., 0., 0.}, {0., cx, -sx}, {0., sx, cx}}};
    const Mat3 rTranspose = transposed(mul(mul(r1, rX), r2));
	const double x2 = x * x;
	const double Cosc = ::fabs(x) <= .05 ? .5 + x2 * (-1. / 24. + x2 * (1. / 720. - x2 / 40320.))
			    : (1. - cx) / x2;
	const double Sincc = ::fabs(x) <= .05 ? 1. / 6. + x2 * (-1. / 120. + x2 * (1. / 5040. - x2 / 362880.))
			     : (x - sx) / (x2 * x);
	const Mat3 right{{{1., 0., 0.}, {0., 1. - Sincc * x2, Cosc * x}, {0., -Cosc * x, 1. - Sincc * x2}}};
	Mat3 jacobian = mul(transposed(r2), right);
	const Vec3 ey{0., 1., 0.};
	const Vec3 twist = mul(transposed(r2), mul(transposed(rX), ey));
	for (unsigned i = 0; i < 3; ++i) { jacobian[i][1] = f * twist[i] + (1. - f) * ey[i]; }
	const Vec3 pr = mul(rTranspose, rateParent);
	return solve3(jacobian, {rateChild[0] - pr[0], rateChild[1] - pr[1], rateChild[2] - pr[2]}, rate);
}

bool recover(const Vec3 &a, const Vec3 &b, double f, Vec3 &position,
	     const Vec3 &rateParent, const Vec3 &rateChild, Vec3 &rate) noexcept
{
	const double denominator = f * a[2] + (1. - f) * b[2];
	if (::fabs(denominator) <= 1.e-9) { return false; }
	double y = 2. * std::atan(.5 * (a[0] - b[0]) / denominator);
	for (unsigned k = 0; k < 3; ++k) {
		const Vec3 A = mul(turnY(-f * y), a);
		const Vec3 B = mul(turnY((1. - f) * y), b);
		const double value = A[0] - B[0];
		if (::fabs(value) < 2.e-14) { break; }
		const double slope = -f * A[2] - (1. - f) * B[2];
		if (::fabs(slope) <= 1.e-9) { return false; }
		y -= value / slope;
	}
	const Mat3 r1 = turnY(f * y), r2 = turnY((1. - f) * y);
	const Vec3 A = mul(transposed(r1), a), B = mul(r2, b);
	if (::hypot(A[1], A[2]) * ::hypot(B[1], B[2]) <= 1.e-12) { return false; }
	const double x = std::atan2(A[2] * B[1] - A[1] * B[2], A[1] * B[1] + A[2] * B[2]);
	const double cx = std::cos(x), sx = std::sin(x);
	const Mat3 rX{{{1., 0., 0.}, {0., cx, -sx}, {0., sx, cx}}};
	const Mat3 rTranspose = transposed(mul(mul(r1, rX), r2));
	const Vec3 test = mul(rTranspose, a);
	if (rsls::maxValue(rsls::maxValue(::fabs(test[0] - b[0]), ::fabs(test[1] - b[1])), ::fabs(test[2] - b[2])) >= 1.e-8) {
		return false;
	}
	position = {x, y, 0.};
	return relativeRate(x, y, f, rateParent, rateChild, rate);
}

bool finite3(const Vec3 &v) noexcept
{
	return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

} // namespace

bool YawFreeDecoder::update(const Boards &boards, const Vec3 &velocity,
                            PhysicalState &out, double &weight,
                            const DecoderGeometry *geometry) noexcept
{
    constexpr unsigned measurement[]{2, 1, 0, 3, 4};
    constexpr unsigned parent[]{0, 1, 0, 3};
    const auto &geom = geometry ? *geometry : DefaultGeometry;
    const double *mounts = geom.imu.data();
    const double *parents = geom.parent.data();
    const double *children = geom.child.data();
    const double *fraction = geom.fraction.data();
    rsls::Array<Vec3, 5> gravity{}, gyro{};
    if (!finite3(velocity)) { return false; }
    for (unsigned b = 0; b < 5; ++b) {
        const auto &input = boards[measurement[b]];
        if (!std::isfinite(input.roll) || !std::isfinite(input.pitch) || !finite3(input.gyro)) { return false; }
        const auto mount = load(mounts + 9*b);
        const double cp = std::cos(input.pitch);
        gravity[b] = mul(mount, Vec3{-std::sin(input.pitch), std::sin(input.roll)*cp, std::cos(input.roll)*cp});
        gyro[b] = mul(mount, input.gyro);
    }
    const auto &g = gravity[0];
    out[0] = std::atan2(g[1], g[2]);
    out[1] = std::atan2(-g[0], ::hypot(g[1], g[2]));
    out[2] = velocity[0];
    out[3] = geom.lateralTrim;
    out[4] = velocity[2];
    rsls::copyRange(gyro[0].begin(), gyro[0].end(), out.begin()+5);
    weight = 1.;
    for (unsigned j = 0; j < 4; ++j) {
        const auto p = parent[j], child = j+1;
        const auto up = transposed(load(parents + 9*j));
        const auto uc = transposed(load(children + 9*j));
        const auto a = mul(up, gravity[p]), b = mul(uc, gravity[child]);
        const auto wp = mul(up, gyro[p]), wc = mul(uc, gyro[child]);
        const double f = fraction[j];
        const double mg = ::fabs(f*a[2]+(1.-f)*b[2]);
        double wg = rsls::clampValue((mg-.15)/.35, 0., 1.);
        auto &x = position_[j];
        auto &dx = rate_[j];
        Vec3 rate{};
        if (relativeRate(x[0], x[1], f, wp, wc, rate) && finite3(rate)) {
            for (unsigned k=0; k<3; ++k) { dx[k] = rsls::clampValue(rate[k], -40., 40.); }
        }
        for (unsigned k=0; k<2; ++k) { x[k] = remainderValue(x[k] + FastStepSec*dx[k], 2.*pi); }
        Vec3 observed{}, observedRate{};
        if (mg > .15 && recover(a, b, f, observed, wp, wc, observedRate)) {
            for (unsigned k=0; k<2; ++k) {
                const double error = remainderValue(observed[k]-x[k], 2.*pi);
                x[k] += (initialized_ ? .08*wg : wg)*error;
            }
        } else {
            wg = 0.;
        }
        weight = rsls::minValue(weight, wg);
        rsls::copyRange(x.begin(), x.end(), out.begin()+8+3*j);
        rsls::copyRange(dx.begin(), dx.end(), out.begin()+20+3*j);
    }
    initialized_ = true;
    return true;
}

} } // namespace rsls::xin1
