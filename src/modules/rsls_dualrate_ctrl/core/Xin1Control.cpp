// [Chainwing Xin2] 核心控制律｜在保留的 xin1 命名空间内实现两种 Xin2 架构共用的控制计算。
#include "Xin1Control.hpp"
#include "data_profiles/RslsCommonConfig.hpp"

#include <cmath>

namespace rsls { namespace xin1 {
namespace {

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

// [Chainwing Xin2] 保留 double 的逐项累加顺序，禁止输入和输出矩阵别名。
void load(const double *ptr, Mat3 &m) noexcept
{
    for (auto &r : m) { for (double &v : r) { v = *ptr++; } }
}

void transpose(const Mat3 &m, Mat3 &out) noexcept
{
    for (unsigned r = 0; r < 3; ++r) {
        for (unsigned c = 0; c < 3; ++c) { out[r][c] = m[c][r]; }
    }
}

void mul(const Mat3 &m, const Vec3 &v, Vec3 &out) noexcept
{
    for (unsigned i = 0; i < 3; ++i) { out[i] = dot(m[i].data(), v.data(), 3); }
}

void mul(const Mat3 &m, const Mat3 &n, Mat3 &out) noexcept
{
    for (unsigned r = 0; r < 3; ++r) {
        for (unsigned c = 0; c < 3; ++c) {
            double v = 0.;
            for (unsigned i = 0; i < 3; ++i) { v += m[r][i] * n[i][c]; }
            out[r][c] = v;
        }
    }
}

void turnY(double a, Mat3 &out) noexcept
{
    const double c = std::cos(a), s = std::sin(a);
    out[0] = {c, 0., s};
    out[1] = {0., 1., 0.};
    out[2] = {-s, 0., c};
}

void rotationProduct(double cx, double sx, DecoderScratch &w) noexcept
{
    w.rx[0] = {1., 0., 0.};
    w.rx[1] = {0., cx, -sx};
    w.rx[2] = {0., sx, cx};
    mul(w.r1, w.rx, w.tmp);
    mul(w.tmp, w.r2, w.product);
    transpose(w.product, w.tr);
}

bool solve3(Mat3 &m, Vec3 &b, Vec3 &solution) noexcept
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

// [Chainwing Xin2] 就地消元只破坏本次雅可比矩阵和右端项，不破坏四铰历史。
bool relativeRate(double x, double y, double f, DecoderScratch &w) noexcept
{
    turnY(f*y, w.r1);
    turnY((1.-f)*y, w.r2);
    const double cx = std::cos(x), sx = std::sin(x);
    rotationProduct(cx, sx, w);
	const double x2 = x * x;
	const double Cosc = ::fabs(x) <= .05 ? .5 + x2 * (-1. / 24. + x2 * (1. / 720. - x2 / 40320.))
			    : (1. - cx) / x2;
	const double Sincc = ::fabs(x) <= .05 ? 1. / 6. + x2 * (-1. / 120. + x2 * (1. / 5040. - x2 / 362880.))
			     : (x - sx) / (x2 * x);
    w.right[0] = {1., 0., 0.};
    w.right[1] = {0., 1. - Sincc * x2, Cosc * x};
    w.right[2] = {0., -Cosc * x, 1. - Sincc * x2};
    transpose(w.r2, w.t2);
    mul(w.t2, w.right, w.jacobian);
    constexpr Vec3 ey{0., 1., 0.};
    transpose(w.rx, w.tmp);
    mul(w.tmp, ey, w.tmpVec);
    mul(w.t2, w.tmpVec, w.twist);
    mul(w.tr, w.wp, w.tmpVec);
    for (unsigned i = 0; i < 3; ++i) {
        w.jacobian[i][1] = f * w.twist[i] + (1. - f) * ey[i];
        w.rhs[i] = w.wc[i] - w.tmpVec[i];
    }
    return solve3(w.jacobian, w.rhs, w.rate);
}

// [Chainwing Xin2] 重力几何校核与速率可解性分开执行，避免两段函数帧叠加。
bool recover(double f, DecoderScratch &w) noexcept
{
    const auto &a = w.a, &b = w.b;
    const double denominator = f * a[2] + (1. - f) * b[2];
    if (::fabs(denominator) <= 1.e-9) { return false; }
    double y = 2. * std::atan(.5 * (a[0] - b[0]) / denominator);
    auto &A = w.va, &B = w.vb;
    for (unsigned k = 0; k < 3; ++k) {
        turnY(-f * y, w.r1);
        turnY((1. - f) * y, w.r2);
        mul(w.r1, a, A);
        mul(w.r2, b, B);
        const double value = A[0] - B[0];
        if (::fabs(value) < 2.e-14) { break; }
        const double slope = -f * A[2] - (1. - f) * B[2];
        if (::fabs(slope) <= 1.e-9) { return false; }
        y -= value / slope;
    }
    turnY(f * y, w.r1);
    turnY((1. - f) * y, w.r2);
    transpose(w.r1, w.tmp);
    mul(w.tmp, a, A);
    mul(w.r2, b, B);
    if (::hypot(A[1], A[2]) * ::hypot(B[1], B[2]) <= 1.e-12) { return false; }
    const double x = std::atan2(A[2] * B[1] - A[1] * B[2], A[1] * B[1] + A[2] * B[2]);
    rotationProduct(std::cos(x), std::sin(x), w);
    mul(w.tr, a, w.tmpVec);
    const auto &test = w.tmpVec;
    if (rsls::maxValue(rsls::maxValue(::fabs(test[0] - b[0]), ::fabs(test[1] - b[1])), ::fabs(test[2] - b[2])) >= 1.e-8) {
        return false;
    }
    w.observed = {x, y, 0.};
    return true;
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
    // [Chainwing Xin2] 每拍覆盖全部观测槽，位置与速率历史仍按铰链独立保存。
    auto &w = work_;
    auto &gravity = w.gravity, &gyro = w.gyro;
    if (!finite3(velocity)) { return false; }
    for (unsigned b = 0; b < 5; ++b) {
        const auto &input = boards[measurement[b]];
        if (!std::isfinite(input.roll) || !std::isfinite(input.pitch) || !finite3(input.gyro)) { return false; }
        load(mounts + 9*b, w.tmp);
        const double cp = std::cos(input.pitch);
        w.tmpVec = {-std::sin(input.pitch), std::sin(input.roll)*cp, std::cos(input.roll)*cp};
        mul(w.tmp, w.tmpVec, gravity[b]);
        mul(w.tmp, input.gyro, gyro[b]);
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
        load(parents + 9*j, w.tmp);
        transpose(w.tmp, w.tr);
        mul(w.tr, gravity[p], w.a);
        mul(w.tr, gyro[p], w.wp);
        load(children + 9*j, w.tmp);
        transpose(w.tmp, w.tr);
        mul(w.tr, gravity[child], w.b);
        mul(w.tr, gyro[child], w.wc);
        const double f = fraction[j];
        const double mg = ::fabs(f*w.a[2]+(1.-f)*w.b[2]);
        double wg = rsls::clampValue((mg-.15)/.35, 0., 1.);
        auto &x = position_[j];
        auto &dx = rate_[j];
        const auto &rate = w.rate;
        if (relativeRate(x[0], x[1], f, w) && finite3(rate)) {
            for (unsigned k=0; k<3; ++k) { dx[k] = rsls::clampValue(rate[k], -40., 40.); }
        }
        for (unsigned k=0; k<2; ++k) { x[k] = remainderValue(x[k] + FastStepSec*dx[k], 2.*pi); }
        const auto &observed = w.observed;
        if (mg > .15 && recover(f, w) && relativeRate(observed[0], observed[1], f, w)) {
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
