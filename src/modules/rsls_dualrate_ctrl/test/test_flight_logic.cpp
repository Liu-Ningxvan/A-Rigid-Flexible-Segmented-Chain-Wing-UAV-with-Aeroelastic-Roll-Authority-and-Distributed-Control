// [Chainwing Xin2] 主机测试｜用飞行工况检查空速处理和混控输出，约束飞行逻辑的回归行为。
#include "FlightLogic.hpp"
#include "rsls_core.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

void check(bool condition, const char *message)
{
    if (!condition) { throw std::runtime_error(message); }
}

void motors()
{
    rsls::GroundYawHistory history;
    float aligned{};
    for (unsigned k=1; k<=40; ++k) { history.push(k*3000u,k*.03f); }
    check(history.at(115500u,aligned) && std::fabs(aligned-1.155f)<1.e-5f,
          "held wing and center rate match during rigid acceleration");
    check(!history.at(3000u,aligned) && !history.at(120001u,aligned), "expired and future samples rejected");
    rsls::FlightTuning cfg{};
    rsls::MotorMixer mix;
    rsls::MotorDemand d{};
    d.armed = true;
    d.ground = true;
    d.yaw = .18f;
    check(mix.step(d,cfg).output == rsls::Array<float,6>{}, "ground yaw deadzone");
    d.yaw = 1.f;
    // [Chainwing Xin2] 上锁许可缺失时满偏航也必须静止，显式许可后仍检验旧滑跑曲线。
    check(mix.step(d,cfg).output == rsls::Array<float,6>{}, "no default pivot");
    d.pivotAllowed = true;
    for (int i=0; i<160; ++i) { mix.step(d,cfg); }
    const auto right = mix.step(d,cfg).output;
    check(std::abs(right[0]-cfg.groundMax)<1.e-6f && right[0] > right[1] && right[1] > right[2] &&
        right[3] == 0.f && right[4] == 0.f && right[5] == 0.f, "ground three-motor direction");
    d.relativeYawRates[0] = 2.f;
    const auto limited = mix.step(d,cfg).output;
    check(limited[1] < right[1] && limited[0] == right[0], "only decrease ground flex protection");
    d.pivotAllowed = false;
    check(mix.step(d,cfg).output == rsls::Array<float,6>{}, "pivot permission revoked");
    d.collective = .28f;
    for (int i=0;i<150;++i) { mix.step(d,cfg); }
    const auto pushed = mix.step(d,cfg).output;
    check(pushed[1] < d.collective && pushed[0] == d.collective &&
        *std::max_element(pushed.begin(),pushed.end()) <= d.collective, "pushing side may only decrease");
    d.voltage = 19.2f;
    check(*std::max_element(pushed.begin(),pushed.end()) <= d.collective, "powered nominal ceiling");
    const auto lowVoltage = mix.step(d,cfg).output;
    check(*std::max_element(lowVoltage.begin(),lowVoltage.end()) <= d.collective, "powered voltage ceiling");
    d.voltage = 22.2f;
    d.wingRateMask = 0;
    d.relativeYawRates[0] = -2.f;
    mix.reset();
    for (int i=0;i<150;++i) { mix.step(d,cfg); }
    check(std::abs(mix.step(d,cfg).output[1]-d.collective) < 1.e-6f, "missing peer is not a forward bend");
    d.collective = 0.f;
    d.yaw = 0.f;
    check(mix.step(d,cfg).output == rsls::Array<float,6>{}, "immediate idle at ground neutral");
    d.ground = false;
    d.difference[0] = -.22f;
    d.difference[1] = .22f;
    d.slowSpeed = 15.f;
    const auto low = mix.step(d,cfg);
    check(low.lift > 0.f && low.idleActive && low.output[0] >= cfg.idle, "low speed Airmode");
    d.slowSpeed = cfg.liftHighSpeed;
    check(mix.step(d,cfg).lift == 0.f, "high speed Airmode ceiling");
    // Under a fixed differential demand the Xin2 ceiling must fade with no step at 24.5 m/s.
    for (const auto mode : {rsls::profiles::Architecture::Central, rsls::profiles::Architecture::Distributed}) {
        auto wing = cfg;
        wing.mode = mode;
        wing.liftHighSpeed = 24.5f;
        float previous = wing.lift;
        for (unsigned j = 0; j <= 1000; ++j) {
            d.slowSpeed = 15.f + .01f * float(j);
            const auto out = mix.step(d, wing);
            const float expected = j < 950 ? .22f * (950.f - float(j)) / 950.f : 0.f;
            check(out.idleActive && std::abs(out.lift - expected) < 1.e-6f, "Xin2 Airmode linear fade");
            check(out.lift <= previous && previous - out.lift < .000232f, "Xin2 Airmode step");
            if (j >= 950) { check(out.lift == 0.f, "Xin2 Airmode zero above 24.5"); }
            previous = out.lift;
        }
    }
    d.armed = false;
    check(mix.step(d,cfg).output == rsls::Array<float,6>{}, "disarm motor outputs");
}

void airAndDecoder()
{
    rsls::AirDataFilter filter{};
    rsls::FlightTuning config{};
    filter.reset(15.f);
    for (int i=0; i<400; ++i) { filter.update(25.f+float(i%5)*.1f,true,true,0.f,config); }
    check(filter.data().qScale >= .35f && filter.data().qScale < .6f, "fast dynamic pressure filter");
    for (int i=0; i<1900; ++i) { filter.update(35.f,true,true,1.f,config); }
    check(filter.data().fallback && std::abs(filter.data().qScale-1.f)<.003f, "constant pitot fallback");
    rsls::xin1::YawFreeDecoder decoder{};
    rsls::xin1::Boards boards{};
    rsls::xin1::PhysicalState state{};
    for (auto &b : boards) { b.roll = rsls::radians(85.f); }
    boards[0].gyro[2] = .3;
    double w = 1.;
    for (int i=0; i<50; ++i) {
        check(decoder.update(boards,{15.,0.,0.},state,w), "85 degree yaw-free continuation");
    }
    check(w < .35 && std::all_of(state.begin(), state.end(), [](double v) { return std::isfinite(v); }),
          "sparse gravity observation");
}

void outerAndTransportDelay()
{
    using namespace rsls;
    constexpr unsigned n = profiles::NewStates, m = profiles::ActuatorCount;
    rsls::Array<float, n*n> x{};
    rsls::Array<float, 2*m*n> u{}, dist{};
    profiles::NewProfile p{};
    p.stateResponse = x.data(); p.stateTaps = 1;
    p.inputResponse = u.data(); p.inputTaps = 2;
    p.distributedResponse = dist.data(); p.distributedTaps = 2;
    p.stateScale.fill(1.f);
    p.actuatorScale.fill(1.f);
    p.rollEtaMax = p.pitchEtaMax = .10f;
    p.rollKi = p.pitchKi = .5f;
    p.rollKaw = p.pitchKaw = 1.f;
    for (unsigned i=0; i<5; ++i) {
        p.feedforward[i].kappa = .001f * float(i+1);
        p.feedforward[i].actuators.fill(float(i));
    }
    const profiles::NewProfile empty{};
    check(!empty.valid(profiles::Architecture::Central)
          && !empty.valid(profiles::Architecture::Distributed), "unavailable data profile gate");
    check(profiles::RearWing.valid(profiles::Architecture::Central)
          && profiles::RearWing.valid(profiles::Architecture::Distributed), "loaded Xin2 profiles");
    check(p.valid(profiles::Architecture::Central) && p.valid(profiles::Architecture::Distributed),
        "present synthetic mode profiles");
    OuterPI pi{};
    pi.update(p, {1.f,1.f}, {1.f,0.f}, false);
    check(pi.eta[0] < 0.f && pi.eta[1] > 0.f, "physical anti-windup sign");
    const auto previous = pi.eta;
    pi.update(p, {1.f,1.f}, {}, true);
    check(pi.eta == previous, "airborne integrator hold");

    dist[0] = 2.f;
    dist[7] = 99.f;
    dist[m*n+7] = 3.f;
    NewSls kernel;
    profiles::NewObservation current{}, last{};
    current[0] = 2.f; current[7] = 10.f; last[7] = 1.f;
    check(kernel.distributed(p,0,current,{})[0] == 4.f, "no current remote contribution");
    kernel.pushCohort(5,last,15);
    check(kernel.distributed(p,0,current,{})[0] == 4.f, "reject incomplete remote cohort");
    kernel.pushCohort(5,last,31);
    check(kernel.distributed(p,0,current,{})[0] == 7.f, "one slot remote term");
    last[7] = 9.f;
    kernel.pushCohort(5,last,31);
    check(kernel.distributed(p,0,current,{})[0] == 7.f, "duplicate remote cohort");
    u[0] = 2.f;
    kernel.reset();
    check(kernel.centralized(p,current,{})[0] == 4.f, "centralized response");
}

void coordinatedNewWing()
{
    using namespace rsls;
    const auto &profile = profiles::RearWing;
    FlightTuning cfg{};
    cfg.mode = profiles::Architecture::Central;
    cfg.nominal = 15.f;
    Pilot pilot{};
    pilot.armed = true;
    pilot.mode = Mode::Stabilized;
    pilot.ground = true;
    pilot.speed = 15.f;
    pilot.roll = 1.f;
    pilot.pitch = .25f;
    pilot.yaw = 1.f;
    Sensor sensor{};
    RefGenerator generator;
    for (unsigned i=0; i<40; ++i) {
        auto g = generator.update(pilot, sensor, cfg);
        for (auto val : g.gyro) { check(val == 0, "zero new-wing ground gyro reference"); }
    }
    for (const auto mode : {profiles::Architecture::Central, profiles::Architecture::Distributed}) {
        FlightTuning tc = cfg;
        tc.mode = mode;
        RefGenerator rotation;
        Pilot pull = pilot;
        pull.roll = pull.yaw = 0.f;
        pull.pitch = .85f;
        for (unsigned i=0; i<30; ++i) {
            const auto ref0 = rotation.update(pull,sensor,tc);
            check(std::abs(euler(ref0.attitude)[1])<1.e-6f && ref0.gyro[1]==0, "no accumulated pull on runway");
        }
        pull.ground = false;
        pull.takeoffPhase = TakeoffPhase::RotateClimb;
        const auto ref1 = rotation.update(pull,sensor,tc);
        check(std::abs(ref1.gyro[1]-radians(tc.mode==profiles::Architecture::Distributed ? .72f : 1.8f))<1.e-5f, "first rotation step at 120 deg/s^2");
    }
    pilot.ground = false;
    pilot.takeoffPhase = TakeoffPhase::RotateClimb;
    pilot.pitch = pilot.yaw = 0.f;
    for (unsigned i=0; i<120; ++i) {
        auto ref = generator.update(pilot, sensor, cfg);
        check(std::abs(euler(ref.attitude)[0]) <= radians(cfg.bankGuardDeg)+1.e-5f, "rotation bank guard");
    }
    pilot.takeoffPhase = TakeoffPhase::Active;
    pilot.runwayWeight = 0;
    pilot.roll = 3.f/profiles::MaxBankDeg;
    for (unsigned i=0; i<220; ++i) { generator.update(pilot,sensor,cfg); }
    const auto ref = generator.update(pilot,sensor,cfg);
    const auto angles = euler(ref.attitude);
    check(std::abs(angles[0]-radians(3.f))<1.e-5f, "3 deg coordinated bank");
    const auto target = bodyRates(angles[0],angles[1],{0,0,profiles::Gravity*std::tan(angles[0])*std::cos(angles[1])/15});
    xin1::Input input{};
    for (unsigned k=0;k<3;++k) {
        check(std::abs(ref.gyro[k]-target[k])<1.e-5,"FRD coordinated target");
        input.desiredRatesFrd[k] = ref.gyro[k];
    }
    input.velocityFrd={15.,0.,.69};
    input.rollReference=angles[0]; input.pitchReference=angles[1];
    for (unsigned wire=0; wire<5; ++wire) {
        auto &b=input.boards[wire];
        b.roll=angles[0]; b.pitch=angles[1];
        for (unsigned j=0; j<3; ++j) {
            for (unsigned k=0;k<3;++k) { b.gyro[j]+=profile.trimOffset[9*wire+3*k+j]*ref.gyro[k]; }
        }
    }
    AirData air{}; air.qScale=1; air.qSlow=1.f/profile.feedforward[2].kappa;
    OuterPI pi{}; NewSls central; central.reset(); xin1::Result out{};
    check(central.update(input,true,air,cfg,pi,out),"central coordinated update");
    // Allow the existing .6 deg/fast tick slew limiter to settle the one slow update.
    for (unsigned k=1; k<6; ++k) {
        check(central.update(input,false,air,cfg,pi,out),"fast-only tick");
    }
    for (auto i : profiles::Servo) {
        check(std::abs(out.command[i]-out.servoBase[i])<1.e-5,"fast residual at matched rates");
    }
    for (unsigned b=0;b<5;++b) {
        NewSls unit; unit.reset(); OuterPI outer{};
        profiles::NewObservation prev{}; Array<float,7> local{};
        check(unit.updateDistributed(input,true,air,b,1,prev,0,outer,out,local),"distributed update");
        if (b==0) {
            for (unsigned j=0;j<3;++j) {
                const double want=out.decoded[5+j]-input.desiredRatesFrd[j];
                check(std::abs(local[3+j]*profile.stateScale[3+j]-want)<1.e-7,"FRD innovation mismatch");
                check(std::abs(want)<1.e-5,"C0 matched body rates");
            }
        }
    }
    for (auto frozen : {0.f,35.f}) {
        AirDataFilter test; test.reset(15.f);
        for (int k=0;k<2000;++k) {test.update(frozen,true,true,0.f,cfg);}
        check(test.data().fallback && std::abs(test.data().slow-15.f)<.005f,"new nominal fallback");
    }
}

void referenceAndWatchdog()
{
    rsls::RefGenerator reference;
    rsls::Pilot p{};
    rsls::Sensor sensor{};
    rsls::FlightTuning cfg{};
    p.armed = true;
    p.mode = rsls::Mode::Stabilized;
    p.ground = true;
    p.roll = 1.;
    auto demand = reference.update(p,sensor,cfg);
    check(std::abs(rsls::euler(demand.attitude)[0]) < 1.e-6f, "GroundRoll roll reference");
    rsls::WatchdogV3b wd;
    for (unsigned i=0; i<4; ++i) { wd.update(false,false); }
    check(wd.state() == rsls::WatchdogState::Failsafe, "watchdog four missed slow slots");
    for (unsigned i=0; i<5; ++i) { wd.update(false,false); }
    check(wd.alpha() == 0.f, "75 ms watchdog fade");
    for (unsigned i=0; i<200; ++i) { wd.update(true,false); }
    check(wd.state() == rsls::WatchdogState::Recovery, "three-second healthy recovery");
}

} // namespace

int main()
{
    try { motors(); airAndDecoder(); outerAndTransportDelay(); coordinatedNewWing(); referenceAndWatchdog(); }
    catch (const std::exception &err) { std::cerr << err.what() << '\n'; return 1; }
    std::cout << "Aircraft control scenarios passed\n";
    return 0;
}
