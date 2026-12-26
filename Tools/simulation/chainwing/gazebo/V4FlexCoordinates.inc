// Imported from the frozen Xin0 v4 source.
// Invert Exp(y*tau/2) Exp(bend) Exp(y*tau/2), the source material convention.
Vec3 materialAngles(const Mat3 &relative)
{
    Eigen::Quaterniond q(relative);
    if (q.w() < 0.) {
        q.coeffs() *= -1.;
    }
    const double s = std::hypot(q.x(), q.z());
    const double bend = s > 1.e-15 ? 2. * std::atan2(s, std::hypot(q.w(), q.y())) / s : 2.;
    return {bend * q.x(), 2. * std::atan2(q.y(), q.w()), bend * q.z()};
}

Vec3 materialRates(const Vec3 &angle, const Vec3 &omegaParent)
{
    const Vec3 bend(angle.x(), 0., angle.z());
    const Mat3 B = skew(bend);
    const Mat3 c = coefficient(bend.norm());
    const Mat3 ty = Eigen::AngleAxisd(.5 * angle.y(), Vec3::UnitY()).toRotationMatrix();
    const Mat3 rotB = Mat3::Identity() + c(0, 0) * B + c(1, 0) * B * B;
    Mat3 J = ty * (Mat3::Identity() + c(1, 0) * B + c(2, 0) * B * B);
    J.col(1) = .5 * (Vec3::UnitY() + ty * rotB * Vec3::UnitY());
    return J.colPivHouseholderQr().solve(omegaParent);
}
