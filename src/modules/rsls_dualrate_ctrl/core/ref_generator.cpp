// [Chainwing Xin2] 核心控制律｜按速度与加速度约束整形参考量，向控制环提供连续指令。
#include "rsls_core.hpp"

namespace rsls {
namespace {

void shape(Real target, Real &position, Real &rate, Real speed, Real accel, Real dt) noexcept
{
    const Real error = target - position;
    const Real wanted = clampValue(Real(8) * error, -speed, speed);
    rate += clampValue(wanted - rate, -accel * dt, accel * dt);
    const Real increment = rate * dt;
    if (error * increment > 0 && std::fabs(increment) >= std::fabs(error)) {
        position = target;
        rate = 0;
    } else {
        position += increment;
    }
}

} // namespace

Reference RefGenerator::update(const Pilot &p, const Sensor &s, const FlightTuning &cfg) noexcept
{
    Reference r{};
    const auto angles = euler(s.attitude);
    r.mode = p.mode;
    r.takeoffPhase = p.takeoffPhase;
    if (!initialized_ || !p.armed || p.mode != previous_) {
        roll_ = angles[0];
        pitch_ = angles[1];
        rollRate_ = pitchRate_ = 0;
        initialized_ = true;
    }
    previous_ = p.mode;

    if (p.mode == Mode::Manual) {
        r.attitude = s.attitude;
    } else if (p.mode == Mode::Acro) {
        r.attitude = s.attitude;
        r.gyro = {radians(90.f)*p.roll, radians(60.f)*p.pitch, radians(45.f)*p.yaw};
    } else {
        const Real phase = p.ground || p.takeoffPhase == TakeoffPhase::RotateClimb ? 1 : p.runwayWeight;
        // [Chainwing Xin2] 小杆量延续旧标度，旋转、释放和切模式初值均不得跨越故障裕度。
        const Real bankLimit = radians(Real(cfg.maxBankDeg) + phase *
            (minValue(Real(cfg.bankGuardDeg), Real(cfg.maxBankDeg))-Real(cfg.maxBankDeg)));
        const Real yaw = p.ground ? Real(0) : p.yaw;
        const Real bank = p.ground ? Real(0) :
            clampValue(radians(profiles::MaxBankDeg)*p.roll + radians(cfg.yawRollMixDeg)*yaw, -bankLimit, bankLimit);
        const Real flightPitch = trimPitch();
        const Real baseline = flightPitch + phase*(p.runwayPitch-flightPitch);
        // Keep pre-rotation stick input out of the shaper on the Xin2 airframe.
        // Otherwise a masked ground rate can reappear at its limit on the first air tick.
        const Real pitchStick = p.ground ? Real(0) : p.pitch;
        const Real pitchTarget = baseline + radians(12.f)*pitchStick;
        shape(bank, roll_, rollRate_, radians(26.f), radians(240.f), profiles::slowStep(cfg.mode));
        if (std::fabs(roll_) > bankLimit) {
            roll_ = clampValue(roll_, -bankLimit, bankLimit);
            if (rollRate_*roll_ >= 0) { rollRate_ = 0; }
        }
        shape(pitchTarget, pitch_, pitchRate_, radians(10.f), radians(120.f), profiles::slowStep(cfg.mode));
        const Real coordinated = p.ground ? Real(0) :
            clampValue(Real(profiles::Gravity)*std::tan(roll_)*std::cos(pitch_) /
                       clampValue(p.speed, Real(10), Real(25)), -radians(35.f), radians(35.f));
        r.attitude = rotation(roll_, pitch_, angles[2]);
        r.gyro = bodyRates(roll_, pitch_, {rollRate_, pitchRate_, coordinated});
        r.gyro[2] += radians(cfg.yawLimitDeg)*yaw;
    }
    // Keep the runway reference stationary even while pitch
    // shaping or an earlier flight-mode request is still settling.
    if (p.ground) { r.gyro = {}; }
    r.velocity = {Real(cfg.nominal)*std::cos(pitch_), 0, Real(cfg.nominal)*std::sin(pitch_)};
    return r;
}

} // namespace rsls
