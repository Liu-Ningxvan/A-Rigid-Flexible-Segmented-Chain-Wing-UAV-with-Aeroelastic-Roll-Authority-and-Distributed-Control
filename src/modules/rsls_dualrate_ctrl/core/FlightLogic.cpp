// [Chainwing Xin2] 核心控制律｜处理空速滤波、地面转向与电机混控，将飞行需求转换为输出。
#include "FlightLogic.hpp"

#include <cmath>

namespace rsls {
namespace {

constexpr float Dt = profiles::FastStep;

float sane(float x, float fallback = 0.f)
{
    return std::isfinite(x) ? x : fallback;
}

float slew(float x, float target, float step)
{
    return x + rsls::clampValue(target - x, -step, step);
}

float alpha(float frequency)
{
    return -expMinusOne(-2.f * static_cast<float>(pi) * frequency * Dt);
}

bool owned(unsigned board, unsigned actuator)
{
    const auto &servo = profiles::BoardServo[board];
    constexpr rsls::Array<unsigned, 5> motor{2, 6, 9, 12, 15};
    return actuator == servo[0] || actuator == servo[1] || actuator == motor[board] || (board == 0 && actuator == 3);
}

float interp(const profiles::NewProfile &profile, float kappa,
             const rsls::Array<float, 5> &value)
{
    const auto &knots = profile.feedforward;
    unsigned j = 0;
    while (j < 3 && kappa > knots[j+1].kappa) { ++j; }
    const auto h = [&knots](unsigned i) { return knots[i+1].kappa - knots[i].kappa; };
    const auto d = [&value, &h](unsigned i) { return (value[i+1] - value[i]) / h(i); };
    const auto slope = [&d, &h](unsigned i) {
        if (i == 0 || i == 4) {
            const unsigned first = i == 0 ? 0 : 3, second = i == 0 ? 1 : 2;
            const auto a = d(first), b = d(second);
            const float raw = ((2.f*h(first)+h(second))*a - h(first)*b)/(h(first)+h(second));
            if (a*raw <= 0.f) { return 0.f; }
            return a*b < 0.f && std::fabs(raw) > 3.f*std::fabs(a) ? 3.f*a : raw;
        }
        const auto a = d(i-1), b = d(i);
        if (a*b <= 0.f) { return 0.f; }
        const float w1 = 2.f*h(i) + h(i-1), w2 = h(i) + 2.f*h(i-1);
        return (w1+w2)/(w1/a+w2/b);
    };
    const float t = rsls::clampValue((kappa-knots[j].kappa)/h(j), 0.f, 1.f);
    const float t2 = t*t, t3 = t2*t;
    return (2.f*t3-3.f*t2+1.f)*value[j] + (t3-2.f*t2+t)*h(j)*slope(j) +
           (-2.f*t3+3.f*t2)*value[j+1] + (t3-t2)*h(j)*slope(j+1);
}

} // namespace

void AirDataFilter::reset(float nominal) noexcept
{
    *this = {};
    data_.fast = data_.slow = nominal;
    data_.qSlow = .5f * profiles::AirDensity * nominal * nominal;
    data_.invQSlow = 1.f / data_.qSlow;
}

const AirData &AirDataFilter::update(float pitot, bool valid, bool airborne, float fy, const FlightTuning &cfg) noexcept
{
    valid = valid && std::isfinite(pitot) && pitot >= 0.f && pitot <= 35.f;
    if (valid) {
        sameSeconds_ = airborne && std::isfinite(previous_) && std::fabs(pitot - previous_) < .001f ?
            rsls::minValue(2.f, sameSeconds_ + Dt) : 0.f;
        if (!std::isfinite(previous_) || std::fabs(pitot - previous_) >= .001f) { previous_ = pitot; }
    } else {
        previous_ = NAN;
        sameSeconds_ = 0.f;
    }
    data_.fallback = !valid || sameSeconds_ >= 1.5f;
    const float target = data_.fallback ? cfg.nominal : pitot;
    const float fastTarget = data_.fast + alpha(cfg.fastHz) * (target - data_.fast);
    data_.fast = slew(data_.fast, fastTarget, (data_.fallback ? 12.f : 130.f) * Dt);
    const float slowTarget = data_.slow + alpha(cfg.slowHz) * (target - data_.slow);
    data_.slow = slew(data_.slow, slowTarget, cfg.slowSlew * Dt);
    const float ratio = cfg.nominal / rsls::maxValue(data_.fast, 1.f);
    data_.qScale = rsls::clampValue(ratio*ratio, cfg.qMin, cfg.qMax);
    data_.qSlow = .5f * profiles::AirDensity * data_.slow * data_.slow;
    data_.invQSlow = 1.f / rsls::maxValue(15.f, data_.qSlow);
    fy_ += alpha(2.f) * (sane(fy) - fy_);
    data_.fyNorm = fy_ / rsls::maxValue(15.f, .5f*profiles::AirDensity*data_.fast*data_.fast);
    return data_;
}

float voltageScale(float voltage, bool enabled) noexcept
{
    return enabled && std::isfinite(voltage) && voltage > 0.f ?
           22.2f / rsls::clampValue(voltage, 19.2f, 25.5f) : 1.f;
}

void GroundYawHistory::push(uint64_t time, float rate) noexcept
{
    if (!time || !std::isfinite(rate)) { return; }
    if (count_ && time <= times_[(next_+Capacity-1)%Capacity]) { return; }
    times_[next_] = time;
    rates_[next_] = rate;
    next_ = (next_+1)%Capacity;
    if (count_ < Capacity) { ++count_; }
}

bool GroundYawHistory::at(uint64_t time, float &rate) const noexcept
{
    if (!count_) { return false; }
    unsigned after = (next_+Capacity-1)%Capacity;
    if (time > times_[after]) { return false; }
    for (unsigned n=0; n<count_; ++n) {
        const unsigned before = (after+Capacity-1)%Capacity;
        if (time == times_[after]) { rate = rates_[after]; return true; }
        if (n+1 == count_) { break; }
        if (time >= times_[before]) {
            const auto gap = times_[after]-times_[before];
            if (gap > 9000u) { return false; }
            const float fraction = float(time-times_[before])/float(gap);
            rate = rates_[before]+fraction*(rates_[after]-rates_[before]);
            return true;
        }
        after = before;
    }
    return false;
}

void MotorMixer::reset() noexcept
{
    *this = {};
}

MotorResult MotorMixer::step(const MotorDemand &in, const FlightTuning &cfg) noexcept
{
    MotorResult result{};
    if (!in.armed) { reset(); return result; }
    const float c = rsls::clampValue(sane(in.collective), 0.f, 1.f);
    if (in.ground) {
        // [Chainwing Xin2] 立即清残余转向和前摆状态，防止零油门误起转。
        if (c == 0.f && !in.pivotAllowed) { reset(); return result; }
        const float yaw = rsls::clampValue(sane(in.yaw), -1.f, 1.f);
        const float target = copySign(rsls::maxValue(0.f, std::fabs(yaw)-cfg.groundDeadzone) /
                                          (1.f-cfg.groundDeadzone), yaw);
        // [Chainwing Xin2] 有限速率指令。中立仅在刚结束的转向窗口内允许制动，撤销许可立即清零。
        if (target != 0.f) { brakeTime_ = 1.2f; }
        else { brakeTime_ = maxValue(0.f, brakeTime_ - Dt); }
        const float centerRate = sane(in.yawRate);
        const float limit = cfg.groundRateDeg * .01745329252f;
        const float error = target*limit - centerRate;
        const bool brake = target == 0.f && brakeTime_ > 0.f && std::fabs(centerRate) > .025f;
        const float wantedYaw = target != 0.f || brake ? clampValue(error / .115f, -1.f, 1.f) : 0.f;
        // [Chainwing Xin2] 加推限斜率，过速先卸载旧侧，再逐步建立反向力矩。
        const bool reversing = wantedYaw*groundYaw_ < 0.f;
        const bool unloading = reversing || std::fabs(wantedYaw) < std::fabs(groundYaw_);
        groundYaw_ = wantedYaw == 0.f ? 0.f : slew(groundYaw_, reversing ? 0.f : wantedYaw,
                                                   Dt / (unloading ? .08f : .38f));
        const int direction = (groundYaw_ > 0.f) - (groundYaw_ < 0.f);
        if (!direction) {
            flexIntegral_.fill(0.f);
            flexScale_.fill(1.f);
        }
        const unsigned left = 0, right = 3;
        const unsigned side = direction > 0 ? left : right;
        groundCollective_ = direction && c > groundCollective_ ?
            minValue(c, groundCollective_ + Dt*c/.35f) : c;
        result.output.fill(groundCollective_);
        if (direction != 0) {
            constexpr rsls::Array<unsigned, 6> owner{0,1,2,0,3,4};
            const float a = std::fabs(groundYaw_);
            // [Chainwing Xin2] 高油门只减内侧。低油门把推力移向长力臂外桨，避免 C0 只加速不转向。
            // 无原地许可时，增推权重从零光滑建立；未确认接地、缺本翼反馈时不增推。
            const float ramp = clampValue(c/.04f, 0.f, 1.f);
            const float taper = clampValue((.19f-c)/.10f, 0.f, 1.f);
            const float consent = in.pivotAllowed ? 1.f : (in.taxiAllowed ? ramp*ramp*(3.f-2.f*ramp) : 0.f);
            const float boost = in.wingRateMask == 0x0f ? consent*taper*taper*(3.f-2.f*taper) : 0.f;
            constexpr rsls::Array<float,3> arm{.06f,.32f,2.2f};
            for (unsigned k = 0; k < 3; ++k) {
                const float fraction = minValue(1.f, arm[k]*cfg.groundWeights[k]);
                const float ceiling = minValue(.24f, cfg.groundMax)*fraction;
                result.output[side+k] += boost*a*maxValue(0.f, ceiling-groundCollective_);
                result.output[right-side+k] *= 1.f-a*cfg.groundWeights[k];
            }
            for (unsigned i = 0; i < result.output.size(); ++i) {
                const unsigned board = owner[i];
                if (!board) { continue; }
                // During powered turns the uncut side pushes the first hinge forward.
                // Monitor that side as well as the reduced side, using each panel's gyro.
                const float forwardSign = i < right ? 1.f : -1.f;
                const unsigned index = board-1;
                const bool valid = in.wingRateMask & (1u<<index);
                const float rate = valid ? forwardSign*sane(in.relativeYawRates[index]) : 0.f;
                float &angle = flexIntegral_[index];
                angle = valid ? rsls::clampValue(angle + rate*Dt, -.6f, .6f) : 0.f;
                const float wanted = rsls::clampValue(1.f - cfg.flexRateGain*rsls::maxValue(0.f, rate-cfg.flexRateDeadzone) -
                    cfg.flexAngleGain*rsls::maxValue(0.f, angle + .075f*rsls::maxValue(0.f,rate)-cfg.flexAngleDeadzone), 0.f, 1.f);
                // Restore over the rotor unloading interval. Immediate restoration was
                // exciting alternate thrust cuts in the recorded hinge oscillation.
                float &scale = flexScale_[index];
                scale = wanted < scale ? wanted : scale+Dt/(.156f+Dt)*(wanted-scale);
                result.output[i] *= scale;
#ifdef RSLS_XIN1_SITL
                result.groundDiagValid = in.wingRateMask == 0x0f;
                result.forwardRate[board-1] = rate;
                result.forwardAngle[board-1] = angle;
                result.groundScale[board-1] = scale;
#endif
            }
        }
    } else {
        reset();
        const float throttle = rsls::maxValue(c, cfg.idle);
        result.idleActive = c <= cfg.idle;
        rsls::Array<float, 6> delta{};
        for (unsigned i = 0; i < delta.size(); ++i) {
            delta[i] = rsls::clampValue(sane(in.difference[i]), -cfg.differenceLimit, cfg.differenceLimit);
        }
        float minimum = 0.f, maximum = 0.f;
        for (float u : delta) { minimum = rsls::minValue(minimum, u); maximum = rsls::maxValue(maximum, u); }
        const float highSpeedFactor = rsls::clampValue((cfg.liftHighSpeed-in.slowSpeed) /
                                               rsls::maxValue(1.f, cfg.liftHighSpeed-cfg.liftLowSpeed), 0.f, 1.f);
        // [Chainwing Xin2] 低占空比、大前进比时，增大转速会先增加阻力。将差动两端移到正斜率区。
        // 仅用已有空中抬升预算，预算不足优先等比缩差动，绝不把负增益当阻尼。
        const float budget = cfg.lift*highSpeedFactor;
        float floor = cfg.idle;
        float reserve = 0.f;
        const bool guard = in.coordinated && cfg.dutyPerSpeed > 0.f;
        if (guard) {
            floor = maxValue(floor, cfg.dutyPerSpeed*clampValue(sane(in.slowSpeed), 0.f, 30.f));
            reserve = minValue(.025f, cfg.differenceLimit);
        }
        const float permission = guard ? clampValue(c/.07f, 0.f, 1.f) : 1.f;
        result.lift = minValue(maxValue(0.f, floor-throttle+maxValue(reserve, -minimum)), budget*permission);
        const float base = minValue(1.f, throttle + result.lift);
        if (maximum > 1.f-base) { result.differentialScale = (1.f-base) / maximum; }
        if (guard && minimum < 0.f) {
            result.differentialScale = minValue(result.differentialScale, maxValue(0.f, base-floor)/(-minimum));
        }
        for (unsigned i = 0; i < delta.size(); ++i) {
            result.output[i] = rsls::clampValue(base + result.differentialScale*delta[i], cfg.idle, 1.f);
        }
    }
    const float k = voltageScale(in.voltage, cfg.voltageCompensation);
    for (float &u : result.output) {
        // [Chainwing Xin2] 含原地转向在内，地面不允许电压补偿突破差动上界。
        const float upper = in.ground ? u : 1.f;
        u = rsls::clampValue(k*u, 0.f, upper);
    }
    return result;
}

void OuterPI::update(const profiles::NewProfile &p, const rsls::Array<float, 2> &error,
                     const rsls::Array<float, 2> &gap, bool hold, float step) noexcept
{
    if (hold) { return; }
    eta[0] = rsls::clampValue(eta[0] + step*(p.rollKi*error[0] - p.rollKaw*gap[0]), -p.rollEtaMax, p.rollEtaMax);
    // [Chainwing Xin2] 同一慢拍限制积分增量，避免参考已饱和时经总线再次跨过坡度上界。
    eta[0] = clampValue(eta[0], rollMin, rollMax);
    eta[1] = rsls::clampValue(eta[1] + step*(p.pitchKi*error[1] - p.pitchKaw*gap[1]), -p.pitchEtaMax, p.pitchEtaMax);
}

// [Chainwing Xin2] 主循环直接写实例前馈槽，数值对拍接口沿用原签名。
static void fillTrim(const profiles::NewProfile &p, float q, float bank, Feedforward &ff) noexcept
{
    const float load = rsls::clampValue(1.f / rsls::maxValue(std::cos(bank), .5f), .7f, 1.6f);
    const float kappa = load / rsls::maxValue(15.f, q);
    const auto eval = [&p, kappa](auto select) {
        rsls::Array<float, 5> values{};
        for (unsigned i = 0; i < values.size(); ++i) { values[i] = select(p.feedforward[i]); }
        return interp(p, kappa, values);
    };
    ff.alpha = eval([](const auto &k) { return k.alpha; });
    ff.w = eval([](const auto &k) { return k.w; });
    for (unsigned i = 0; i < 4; ++i) {
        ff.x[i] = eval([i](const auto &k) { return k.x[i]; });
        ff.y[i] = eval([i](const auto &k) { return k.y[i]; });
    }
    for (unsigned i = 0; i < ff.actuators.size(); ++i) {
        ff.actuators[i] = eval([i](const auto &k) { return k.actuators[i]; });
    }
}

Feedforward trimFeedforward(const profiles::NewProfile &p, float q, float bank) noexcept
{
    Feedforward ff{};
    fillTrim(p, q, bank, ff);
    return ff;
}

bool profiles::NewProfile::valid(Architecture mode) const noexcept
{
    if (mode != Architecture::Central && mode != Architecture::Distributed) { return false; }
    if (mode == Architecture::Central && (!stateResponse || !inputResponse || stateTaps == 0 ||
        inputTaps == 0 || stateTaps > MaxNewTaps || inputTaps > MaxNewTaps)) { return false; }
    if (mode == Architecture::Distributed && (!distributedResponse || distributedTaps == 0 ||
        distributedTaps > DistributedTaps)) { return false; }
    if (geometry) {
        if (!std::isfinite(geometry->lateralTrim)) { return false; }
        for (const double f : geometry->fraction) { if (!(f > 0. && f < 1.)) { return false; } }
    }
    for (const auto i : observationIndex) { if (i >= 32) { return false; } }
    for (const float x : stateScale) { if (!std::isfinite(x) || x <= 0.f) { return false; } }
    for (const float u : actuatorScale) { if (!std::isfinite(u) || u <= 0.f) { return false; } }
    if (!(rollEtaMax >= 0.f && pitchEtaMax >= 0.f)) { return false; }
    for (unsigned i = 1; i < feedforward.size(); ++i) {
        if (!(feedforward[i].kappa > feedforward[i-1].kappa)) { return false; }
    }
    return std::isfinite(feedforward.back().kappa) && std::isfinite(feedforward.front().kappa);
}

void NewSls::reset() noexcept
{
    haveSequence_ = false;
    available_ = 0;
    cursor_ = 0;
    held_ = profiles::RearWing.trim;
    actual_ = held_;
    gap_ = {};
    decoder_.reset();
}

// [Chainwing Xin2] 解码状态副本和观测向量复用实例内存，禁止修改诊断原始值。
void NewSls::observe(const xin1::Input &in, const AirData &air, const OuterPI &outer,
        const xin1::Result &r, const Feedforward &ff) noexcept
{
    const auto &profile = profiles::RearWing;
    auto &state = work_.state;
    state = r.decoded;
    state[0] -= in.rollReference + outer.eta[0];
    state[1] -= in.pitchReference + outer.eta[1];
    state[4] -= ff.w;
    // The decoder has already mapped C0 to body FRD. Do not reproject
    // or subtract a rigid-body rate from any relative joint-rate channel.
    for (unsigned j = 0; j < 3; ++j) {
        state[5+j] -= in.desiredRatesFrd[j];
    }
    for (unsigned j=0; j<4; ++j) {
        state[8+3*j] -= ff.x[j];
        state[9+3*j] -= ff.y[j];
    }
    auto &observed = work_.observation;
    for (unsigned i=0; i<profile.observationIndex.size(); ++i) {
        observed[i] = float(state[profile.observationIndex[i]]);
    }
    observed.back() = air.fyNorm;
}

void NewSls::holdTarget(const profiles::PortValues &target, const Feedforward &ff, float scale, unsigned board) noexcept
{
    const auto selected = [board](unsigned i) { return board == profiles::BoardCount || owned(board, i); };
    for (auto i : profiles::Servo) {
        if (!selected(i)) { continue; }
        const float delta = target[i] - ff.actuators[i];
        const float min = (-profiles::ServoLimit-ff.actuators[i])/scale;
        const float max = (profiles::ServoLimit-ff.actuators[i])/scale;
        held_[i] = slew(held_[i], ff.actuators[i] + rsls::clampValue(delta, min, max),
                        200.f * profiles::slowStep(board == profiles::BoardCount ? profiles::Architecture::Central : profiles::Architecture::Distributed));
    }
    for (auto i : profiles::Motor) { if (selected(i)) { held_[i] = target[i]; } }
}

void NewSls::actuators(const xin1::Input &in, float scale, unsigned board, const Feedforward &ff,
                        xin1::Result &r) noexcept
{
    const auto &profile = profiles::RearWing;
    r.integralHoldMask = in.holdEta ? 3 : 0;
    gap_ = {};
    for (unsigned b=0; b<profiles::BoardCount; ++b) {
        if (board != profiles::BoardCount && b != board) { continue; }
        const unsigned wire = profiles::WireToMeasurement[b];
        for (auto i : profiles::BoardServo[b]) {
            float fast = 0.f;
            for (unsigned j=0; j<3; ++j) {
                float error = in.boards[wire].gyro[j];
                for (unsigned k=0; k<3; ++k) {
                    error -= profile.trimOffset[9*wire+3*k+j] * in.desiredRatesFrd[k];
                }
                fast -= profile.fastGain[15*i+3*wire+j] * error * profile.actuatorScale[i];
            }
            r.servoBase[i] = ff.actuators[i] + scale*(held_[i]-ff.actuators[i]);
            const float raw = r.servoBase[i] + scale*fast;
            const float cmd = rsls::clampValue(raw, -profiles::ServoLimit, profiles::ServoLimit);
            const double gap = raw - cmd;
            gap_[0] -= profiles::ServoSign[i][0]*gap / 10.f;
            gap_[1] -= profiles::ServoSign[i][1]*gap / 10.f;
            actual_[i] = slew(actual_[i], cmd, profiles::ServoStep);
            r.command[i] = actual_[i];
        }
    }
}

// Reject invalid inputs before touching decoder state, PI or FIR history.
static bool validControlInputs(const xin1::Input &in, const AirData &air) noexcept
{
    if (!std::isfinite(in.rollReference) || !std::isfinite(in.pitchReference) ||
        !(air.qScale > 0.f) || !std::isfinite(air.qScale) ||
        !(air.qSlow > 0.f) || !std::isfinite(air.qSlow) || !std::isfinite(air.fyNorm)) { return false; }
    for (double rate : in.desiredRatesFrd) { if (!std::isfinite(rate)) { return false; } }
    return true;
}

bool NewSls::update(const xin1::Input &in, bool slow, const AirData &air, const FlightTuning &cfg,
                    OuterPI &outer, xin1::Result &r) noexcept
{
    const auto &profile = profiles::RearWing;
    if (cfg.mode != profiles::Architecture::Central || !centralOk_ || !validControlInputs(in, air) ||
        !decoder_.update(in.boards, in.velocityFrd, r.decoded, r.decoderWeight, profile.geometry)) { return false; }
    // [Chainwing Xin2] 仅动态量在热路径重算。
    auto &ff = work_.ff;
    fillTrim(profile, air.qSlow, in.rollReference, ff);
    if (slow) {
        outer.update(profile, {float(in.rollReference-r.decoded[0]), float(in.pitchReference-r.decoded[1])}, gap_, in.holdEta);
        observe(in, air, outer, r, ff);
        holdTarget(centralized(profile, work_.observation, ff), ff, air.qScale, profiles::BoardCount);
    }
    r.eta = {outer.eta[0], outer.eta[1]};
    actuators(in, air.qScale, profiles::BoardCount, ff, r);
    float mean = 0.f;
    for (auto i : profiles::Motor) { mean += held_[i] / 6.f; }
    for (auto i : profiles::Motor) { r.motorDifference[i] = held_[i] - mean; }
    return true;
}

bool NewSls::updateDistributed(const xin1::Input &in, bool slow, const AirData &air, unsigned board,
        uint16_t slot, const profiles::NewObservation &previous, uint8_t mask, OuterPI &outer,
        xin1::Result &r, rsls::Array<float,7> &local) noexcept
{
    const auto &profile = profiles::RearWing;
    if (board >= profiles::BoardCount || !validControlInputs(in, air)) { return false; }
    if (slow && mask == 31) {
        for (float v : previous) { if (!std::isfinite(v)) { return false; } }
    }
    if (!distributedOk_ ||
        !decoder_.update(in.boards, in.velocityFrd, r.decoded, r.decoderWeight, profile.geometry)) { return false; }
    // [Chainwing Xin2] 仅动态量在热路径重算。
    auto &ff = work_.ff;
    fillTrim(profile, air.qSlow, in.rollReference, ff);
    if (slow) {
        if (board == 0) {
            outer.update(profile, {float(in.rollReference-r.decoded[0]), float(in.pitchReference-r.decoded[1])}, gap_, in.holdEta, profiles::slowStep(profiles::Architecture::Distributed));
        }
        if (mask == 31) { pushCohort(uint16_t(slot-1), previous, mask); }
        else { haveSequence_ = false; available_ = 0; }
        observe(in, air, outer, r, ff);
        auto &observed = work_.observation;
        for (unsigned i=0; i<profiles::StateCount[board]; ++i) {
            const unsigned col = profiles::observationColumn(board,i);
            local[i] = observed[col] /= profile.stateScale[col];
        }
        holdTarget(distributed(profile, board, observed, ff), ff, air.qScale, board);
        for (auto i : profiles::Motor) { if (owned(board,i)) { r.motorDifference[i] = held_[i]; } }
    }
    r.eta = {outer.eta[0], outer.eta[1]};
    actuators(in, air.qScale, board, ff, r);
    return true;
}

void NewSls::pushCohort(uint16_t seq, const profiles::NewObservation &data, uint8_t mask) noexcept
{
    if (mask != 31 || (haveSequence_ && static_cast<int16_t>(seq-sequence_) <= 0)) { return; }
    if (haveSequence_ && static_cast<uint16_t>(seq-sequence_) != 1) { available_ = 0; }
    sequence_ = seq;
    haveSequence_ = true;
    cursor_ = (cursor_ + history_.size() - 1) % history_.size();
    history_[cursor_] = data;
    available_ = rsls::minValue<unsigned>(available_ + 1, history_.size());
}

profiles::PortValues NewSls::centralized(const profiles::NewProfile &p,
        const profiles::NewObservation &observation, const Feedforward &ff) noexcept
{
    constexpr unsigned n = profiles::NewStates, m = profiles::ActuatorCount;
    auto &innovation = work_.innovation;
    for (unsigned i=0; i<n; ++i) {
        double residual = observation[i] / p.stateScale[i];
        for (unsigned lag=1; lag<p.stateTaps && lag<=available_; ++lag) {
            const auto &h = history_[(cursor_+lag-1)%history_.size()];
            for (unsigned j=0; j<n; ++j) { residual -= static_cast<double>(p.stateResponse[(lag*n+i)*n+j]) * h[j]; }
        }
        innovation[i] = static_cast<float>(residual);
    }
    pushCohort(uint16_t(sequence_+1), innovation, 31);
    auto output = ff.actuators;
    for (unsigned i=0; i<m; ++i) {
        double u = 0.;
        for (unsigned lag=0; lag<p.inputTaps && lag<available_; ++lag) {
            const auto &h = history_[(cursor_+lag)%history_.size()];
            for (unsigned j=0; j<n; ++j) { u += static_cast<double>(p.inputResponse[(lag*m+i)*n+j]) * h[j]; }
        }
        output[i] += p.actuatorScale[i]*static_cast<float>(u);
    }
    return output;
}

profiles::PortValues NewSls::distributed(const profiles::NewProfile &p, unsigned board,
        const profiles::NewObservation &local, const Feedforward &ff) const noexcept
{
    constexpr unsigned n = profiles::NewStates, m = profiles::ActuatorCount;
    profiles::PortValues output{};
    if (board >= profiles::BoardCount) { return output; }
    for (unsigned i=0; i<m; ++i) {
        if (!owned(board, i)) { continue; }
        float u = 0.f;
        for (unsigned j=0; j<profiles::StateCount[board]; ++j) {
            const unsigned col = profiles::observationColumn(board, j);
            u += p.distributedResponse[i*n+col] * local[col];
        }
        for (unsigned lag=1; lag<p.distributedTaps && lag<=available_; ++lag) {
            const auto &h = history_[(cursor_+lag-1)%history_.size()];
            for (unsigned j=0; j<n; ++j) { u += p.distributedResponse[(lag*m+i)*n+j] * h[j]; }
        }
        output[i] = ff.actuators[i] + p.actuatorScale[i]*u;
    }
    return output;
}

} // namespace rsls
