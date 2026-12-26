#include "AeroGrid.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace xin0 {
namespace {

using Cell = Eigen::Array<double, 13, 1>;

Cell unpack(const AeroCell &data)
{
    Cell v;
    v.head<6>() = Eigen::Map<const Eigen::Array<double, 6, 1>>(data.coefficient.data());
    v.segment<6>(6) = Eigen::Map<const Eigen::Array<double, 6, 1>>(data.slipstream.data());
    v[12] = data.stallScale;
    return v;
}

double shoulder(double x, double first, double last, double lowWidth, double highWidth)
{
    if (!std::isfinite(x)) { return first; }
    if (x <= first + lowWidth) {
        const double t = std::clamp((x - first) / lowWidth, 0., 1.);
        return first + lowWidth * t * t * (2. - t);
    }
    if (x >= last - highWidth) {
        const double t = std::clamp((last - x) / highWidth, 0., 1.);
        return last - highWidth * t * t * (2. - t);
    }
    return x;
}

double interior(double left, double right, double h1, double h2)
{
    if (left == 0. || right == 0. || std::signbit(left) != std::signbit(right)) { return 0.; }
    const double w1 = 2. * h2 + h1;
    const double w2 = h2 + 2. * h1;
    return (w1 + w2) / (w1 / left + w2 / right);
}

double endpoint(double first, double second, double h1, double h2)
{
    const double v = ((2. * h1 + h2) * first - h1 * second) / (h1 + h2);
    if (first == 0. || std::signbit(v) != std::signbit(first)) { return 0.; }
    if (std::signbit(first) != std::signbit(second) && std::abs(v) > 3. * std::abs(first)) { return 3. * first; }
    return v;
}

struct Segment {
    std::size_t left{};
    double t{}, h{}, previous{}, next{};
    bool hasPrevious{}, hasNext{};
};

Segment locate(AeroAxis axis, double x)
{
    const double *v = axis.knots;
    const std::size_t n = axis.size;
    x = shoulder(x, v[0], v[n-1], .10 * (v[1]-v[0]), .10 * (v[n-1]-v[n-2]));
    const auto index = std::upper_bound(v, v+n, x) - v;
    const std::size_t l = std::min(static_cast<std::size_t>(index) - 1, n-2);
    const double h = v[l+1] - v[l];
    return {l, (x-v[l])/h, h, l ? v[l]-v[l-1] : 0., l+2<n ? v[l+2]-v[l+1] : 0.,
            l != 0, l+2 < n};
}

Cell interpolate(const AeroGrid &grid, const std::array<Segment, 4> &segment,
                 const std::array<std::size_t, 4> &stride, std::size_t axis, std::size_t base)
{
    if (axis == segment.size()) { return unpack(grid.cells[base]); }
    const Segment &g = segment[axis];
    const std::size_t p = base + g.left * stride[axis];
    if (g.t==0.) { return interpolate(grid,segment,stride,axis+1,p); }
    if (g.t==1.) { return interpolate(grid,segment,stride,axis+1,p+stride[axis]); }
    const Cell a = interpolate(grid, segment, stride, axis + 1, p);
    const Cell b = interpolate(grid, segment, stride, axis + 1, p + stride[axis]);
    if (!g.hasPrevious && !g.hasNext) { return a + g.t * (b - a); }
    const Cell d = (b - a) / g.h;
    Cell leftSlope, rightSlope, previous = Cell::Zero(), next = Cell::Zero();
    if (g.hasPrevious) { previous = (a - interpolate(grid, segment, stride, axis + 1, p-stride[axis])) / g.previous; }
    if (g.hasNext) { next = (interpolate(grid, segment, stride, axis + 1, p+2*stride[axis]) - b) / g.next; }
    for (Eigen::Index i = 0; i < d.size(); ++i) {
        leftSlope[i] = g.hasPrevious ? interior(previous[i], d[i], g.previous, g.h) : endpoint(d[i], next[i], g.h, g.next);
        rightSlope[i] = g.hasNext ? interior(d[i], next[i], g.h, g.next) : endpoint(d[i], previous[i], g.h, g.previous);
    }
    const double t = g.t, t2 = t*t, t3 = t2*t;
    return (2.*t3-3.*t2+1.)*a + (t3-2.*t2+t)*g.h*leftSlope +
           (-2.*t3+3.*t2)*b + (t3-t2)*g.h*rightSlope;
}

} // namespace

bool AeroGrid::valid() const noexcept
{
    std::size_t total = Zones;
    for (auto axis : axes) {
        if (!axis.knots || axis.size < 2 || axis.size > 64 || !std::isfinite(axis.knots[0])) { return false; }
        for (std::size_t i = 1; i < axis.size; ++i) {
            if (!std::isfinite(axis.knots[i]) || axis.knots[i] <= axis.knots[i-1]) { return false; }
        }
        total *= axis.size;
    }
    if (!cells || total != count) { return false; }
    for (std::size_t i = 0; i < count; ++i) {
        if (!unpack(cells[i]).allFinite() || cells[i].stallScale < 0. || cells[i].stallScale > 1.) { return false; }
    }
    return true;
}

AeroCell AeroGrid::query(std::size_t zone, const std::array<double, 4> &point) const
{
    if (zone >= Zones || !cells) { throw std::out_of_range("CFD zone or table"); }
    std::size_t required = Zones;
    for (const auto &axis : axes) {
        if (!axis.knots || axis.size < 2 || axis.size > 64) { throw std::invalid_argument("invalid CFD axis"); }
        required *= axis.size;
    }
    if (required != count) { throw std::invalid_argument("CFD data length"); }
    const std::array<std::size_t, 4> stride{axes[1].size*axes[2].size*axes[3].size,
                                           axes[2].size*axes[3].size, axes[3].size, 1};
    const std::array<Segment, 4> segment{locate(axes[0], point[0]), locate(axes[1], point[1]),
                                         locate(axes[2], point[2]), locate(axes[3], point[3])};
    const Cell values = interpolate(*this, segment, stride, 0, zone * axes[0].size * stride[0]);
    AeroCell result;
    Eigen::Map<Eigen::Array<double, 6, 1>>(result.coefficient.data()) = values.head<6>();
    Eigen::Map<Eigen::Array<double, 6, 1>>(result.slipstream.data()) = values.segment<6>(6);
    result.stallScale = std::clamp(values[12], 0., 1.);
    return result;
}

} // namespace xin0
