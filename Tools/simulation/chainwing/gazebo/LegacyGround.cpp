#include "Xin1SitlBus.hpp"
#include "Actuators.hpp"
#include "ExactPlant.hpp"
#include "NominalPlantData.hpp"
#include "Protocol.hpp"

#include <Eigen/QR>
#include <gz/common/Console.hh>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <string>

// Preserve the plugin namespace used by the SDF and Gazebo loader.
namespace xin0 {
namespace {

const Mat3 FluToFrd = Vec3(1., -1., -1.).asDiagonal();
const Mat3 EnuToNed = (Mat3() << 0., 1., 0., 1., 0., 0., 0., 0., -1.).finished();
constexpr std::array<const char *, 9> GroundLinks{
    "chainwing_c0","LF1","chainwing_f1","LF2","chainwing_f2","RF1","chainwing_r1","RF2","chainwing_r2"};

template<std::size_t N>
Vec3 vectorAt(const std::array<double, N> &values, int i)
{
    return Eigen::Map<const Vec3>(values.data() + 3 * i);
}

Vec3 vector(const gz::math::Vector3d &v) { return {v.X(), v.Y(), v.Z()}; }
gz::math::Vector3d gzVector(const Vec3 &v) { return {v.x(), v.y(), v.z()}; }
Mat3 rotation(const gz::math::Quaterniond &q)
{
    return Eigen::Quaterniond(q.W(), q.X(), q.Y(), q.Z()).toRotationMatrix();
}

Vec3 euler(const Mat3 &r)
{
    return {std::atan2(r(2,1),r(2,2)),std::atan2(-r(2,0),std::hypot(r(2,1),r(2,2))),
            std::atan2(r(1,0),r(0,0))};
}

#include "V4FlexCoordinates.inc"

struct Body {
    Vec3 r = Vec3::Zero();
    Mat3 R = Mat3::Identity();
    Vec3 v = Vec3::Zero(), w = Vec3::Zero();
};

struct BoardCommand {
    double time{};
    std::array<double,4> values{};
};

} // namespace

class LegacyGround final : public gz::sim::System, public gz::sim::ISystemConfigure,
                           public gz::sim::ISystemPreUpdate {
public:
    void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &,
                   gz::sim::EntityComponentManager &, gz::sim::EventManager &) override;
    void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override;
private:
    bool getBodies(const gz::sim::EntityComponentManager &);
    void resetFlaps(gz::sim::EntityComponentManager &);
    void senseFlexible();
    void applyElastic(gz::sim::EntityComponentManager &) const;
    void applyLoads(const Vec3 &, gz::sim::EntityComponentManager &, AeroDomain &);
    void publish(double, double, const Vec3 &, const AeroDomain &);
    std::array<gz::sim::Link,9> links_;
    std::array<gz::sim::Joint,10> servos_;
    std::array<Body,9> body_;
    std::array<Vec3,10> aeroOffset_;
    std::array<Vec3,6> motorArm_;
    std::array<Vec3,8> halfRotation_, halfRate_;
    Shape shape_ = Shape::Zero(), shapeRate_ = Shape::Zero();
    Zones nativeWrenches_ = Zones::Zero();
    Actuators actuators_;
    Propulsion propulsion_;
    const AeroGrid *aeroGrid_{};
    bool useAirTruth_{true};
    std::mutex inputMutex_;
    std::array<BoardCommand,5> commands_;
    Vec3 wind_ = Vec3::Zero();
    rsls::xin1::SitlBus airSensor_{};
    double lastServoRate_{};
    double peakServoRate_{};
    gz::transport::Node node_;
    gz::transport::Node::Publisher envelope_;
    std::ofstream trace_;
    bool acceptanceTrace_{};
    double nextTrace_{};
    double nextActuator_{}, nextStatus_{};
    unsigned inputMask_{};
    gz::sim::Model model_{gz::sim::kNullEntity};
    gz::math::Vector3d airVelocity_{};
    double airHeight_{};
    double airPitch_{};
    double boostRemaining_{};
    bool seeded_{};
    std::atomic_bool airRequest_{false};
    bool ready_{};
};

void LegacyGround::Configure(const gz::sim::Entity &entity,
        const std::shared_ptr<const sdf::Element> &spec, gz::sim::EntityComponentManager &ecm,
        gz::sim::EventManager &)
{
    const int p = spec->Get<int>("payload_kg");
    if (p != 2) { gzerr << "This Xin2 world requires the 2 kg payload\n"; return; }
    model_ = gz::sim::Model(entity);
    try {
        propulsion_ = Propulsion(PropulsionConfig::fromJson(std::getenv("RSLS_PROPULSION_CONFIG")));
        aeroGrid_ = selectAeroGrid(std::getenv("RSLS_AERO_PROFILE"));
    } catch (const std::exception &error) {
        gzerr << error.what() << '\n';
        return;
    }
    if (const char *truth = std::getenv("RSLS_SIM_AIR_TRUTH")) { useAirTruth_ = std::string(truth) != "0"; }
    // A standalone model can run without PX4. A configured sample bus,
    // however, must be accessible before its readings can be trusted.
    if (std::getenv("RSLS_XIN1_BUS") && !airSensor_.open()) {
        gzerr << "Cannot map the configured Xin2 SITL sample bus\n";
        return;
    }
    const auto &model = model_;
    airHeight_ = spec->Get<double>("air_height", 35.).first;
    airPitch_ = spec->Get<double>("air_pitch", 0.).first;
    const double seedSpeed = spec->Get<double>("air_speed", 15.).first;
    if (!std::isfinite(airPitch_) || !std::isfinite(airHeight_) || !std::isfinite(seedSpeed) ||
        airHeight_ <= 0. || seedSpeed <= 0.) {
        gzerr << "Invalid Xin2 air-start height, speed or pitch\n";
        return;
    }
    airVelocity_.Set(0., seedSpeed, 0.);
    if (const char *air = std::getenv("CHAINWING_AIR_SPAWN"); air && std::string(air) == "deferred") {
        const std::function<void(const gz::msgs::Boolean &)> start = [this](const auto &msg) {
            if (msg.data()) { airRequest_.store(true); }
        };
        if (!node_.Subscribe("/chainwing/air_spawn", start)) {
            gzerr << "Xin2 failed to subscribe to the simulated air start\n";
            return;
        }
    }
    for (unsigned i=0;i<links_.size();++i) {
        links_[i] = gz::sim::Link(model.LinkByName(ecm,GroundLinks[i]));
        if (!links_[i].Valid(ecm)) { gzerr << "Missing Xin2 link " << GroundLinks[i] << '\n'; return; }
        links_[i].EnableVelocityChecks(ecm);
    }
    for (unsigned i=0;i<servos_.size();++i) {
        servos_[i] = gz::sim::Joint(model.JointByName(ecm,std::string("servo_")+FlapNames[i]));
        if (!servos_[i].Valid(ecm)) { gzerr << "Missing Xin2 servo " << FlapNames[i] << '\n'; return; }
        servos_[i].EnablePositionCheck(ecm);
    }
    for (unsigned i=0;i<aeroOffset_.size();++i) { aeroOffset_[i]=vectorAt(frozen::ZoneOffset,i); }
    for (unsigned i=0;i<motorArm_.size();++i) { motorArm_[i]=vectorAt(frozen::MotorArm,i); }
    actuators_.initialize(Input::Zero());
    for (unsigned b=0;b<commands_.size();++b) {
        const std::function<void(const gz::msgs::Double_V &)> callback =
            [this,b](const gz::msgs::Double_V &msg) {
                if (msg.data_size()!=BoardPacketSize) { return; }
                for (double v:msg.data()) { if (!std::isfinite(v)) { return; } }
                std::lock_guard<std::mutex> guard(inputMutex_);
                commands_[b].time=msg.data(0);
                for (unsigned j=0;j<4;++j) { commands_[b].values[j]=msg.data(j+1); }
            };
        if (!node_.Subscribe(std::string("/model/chainwing_")+BoardNames[b]+"/rsls_actuators",callback)) {
            gzerr << "Could not subscribe to Xin2 board " << b << '\n'; return;
        }
    }
    const std::function<void(const gz::msgs::Vector3d &)> onWind = [this](const auto &msg) {
        const Vec3 value(msg.x(),msg.y(),msg.z());
        if (value.allFinite()) { std::lock_guard<std::mutex> guard(inputMutex_); wind_=value; }
    };
    if (!node_.Subscribe("/chainwing/wind_cmd",onWind)) { gzerr << "Could not subscribe to wind\n"; return; }
    envelope_=node_.Advertise<gz::msgs::Double_V>("/chainwing/envelope_status");
    if (const auto path=std::getenv("XIN0_GROUND_TRUTH")) {
        acceptanceTrace_ = std::getenv("XIN2_ACCEPT_TRACE") != nullptr;
        trace_.open(path);
        if (!trace_) { gzerr << "Could not open Xin2 ground truth log\n"; return; }
        trace_ << "time_s,east_m,north_m,altitude_m,tas_m_s,groundspeed_m_s,input_mask,cfdspeed,cfdaoa,cfdbeta,cfdflap,prop_arm_clearance_est_m";
        for (const auto name:BoardNames) {
            for (const auto axis:{"roll","pitch","yaw"}) { trace_ << ',' << name << '_' << axis << "_deg"; }
        }
        for (const auto name:{"lf1","lf2","rf1","rf2"}) {
            for (const char axis:{'x','y','z'}) { trace_ << ',' << name << '_' << axis << "_deg"; }
        }
        for (int j=0;j<16;++j) { trace_ << ",applied_" << j; }

        for (const auto name : GroundLinks) {
            trace_ << ",link_" << name << "_roll_deg,link_" << name << "_pitch_deg";
        }
        trace_ << ",servo_rate_3ms_max_deg_s,model_step_us,propulsion_bus_a";
        for (auto name : MotorNames) {
            trace_ << ',' << name << "_phase_a," << name << "_rpm," << name << "_thrust_n," << name << "_torque_nm";
        }
        if (acceptanceTrace_) { trace_ << ",beta_true_deg,alpha_true_deg,wind_e,wind_n,wind_u"; }
        trace_ << '\n' << std::setprecision(12);
    }
    ready_=bool(envelope_);
    gzmsg << "Xin2 ground " << p << " kg, 18-DOF plant, five actuator topics\n";
}

#include "V4BodiesAndElastic.inc"
#include "V4AeroLoads.inc"

void LegacyGround::PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &ecm)
{
    if (!ready_ || info.paused || info.dt.count()<=0 || !getBodies(ecm)) { return; }
    constexpr double airStartSeconds = .35;
    if (!seeded_ && airRequest_.exchange(false)) {
        model_.SetWorldPoseCmd(ecm, gz::math::Pose3d(0., 0., airHeight_, 0., -airPitch_, 1.5707963267948966));
        boostRemaining_ = airStartSeconds;
        seeded_ = true;
        return;
    }
    if (boostRemaining_ > 0) {
        // DART accepts this distributed initial-condition impulse through link wrenches.
        const double dt = std::chrono::duration<double>(info.dt).count();
        const double active = std::min(dt, boostRemaining_);
        for (const auto &link : links_) {
            const auto pose = link.WorldPose(ecm);
            const auto center = link.WorldInertialPose(ecm);
            const auto inertia = link.WorldInertial(ecm);
            if (pose && center && inertia) {
                const auto offset = pose->Rot().RotateVectorReverse(center->Pos() - pose->Pos());
                const double ratio = inertia->MassMatrix().Mass() * active / (dt * airStartSeconds);
                link.AddWorldWrench(ecm, ratio * airVelocity_, {}, offset);
            }
        }
        boostRemaining_ -= active;
    }
    const auto started=std::chrono::steady_clock::now();
    const double now=std::chrono::duration<double>(info.simTime).count();
    Vec3 wind;
    {
        std::lock_guard<std::mutex> guard(inputMutex_);
        wind=wind_;
        if (now+1.e-9>=nextActuator_) {
            Input target=Input::Zero();
            inputMask_=0;
            for (unsigned b=0;b<commands_.size();++b) {
                const auto &command=commands_[b];
                if (command.time<=0 || std::abs(command.time-now)>.1) { continue; }
                inputMask_|=1u<<b;
                for (unsigned j=0;j<4;++j) {
                    if (const int channel=BoardPorts[b][j];channel>=0) {
                        target[channel]=j<2 ? 20.*command.values[j] : command.values[j];
                    }
                }
            }
            const Input previous = actuators_.applied;
            actuators_.step(target);
            lastServoRate_ = 0.;
            for (const auto index : frozen::Servo) {
                lastServoRate_ = std::max(lastServoRate_, std::abs(actuators_.applied[index-1]-previous[index-1])/.003);
            }
            peakServoRate_ = std::max(peakServoRate_,lastServoRate_);
            resetFlaps(ecm);
            nextActuator_=now+.003;
        }
    }
    if (useAirTruth_) {
        const Vec3 sensedAir = body_[0].R.transpose() * (body_[0].v - wind);
        airSensor_.publishAirspeed(static_cast<std::uint64_t>(info.simTime.count()/3000000),
                                  sensedAir.z(), sensedAir.norm());
    }
    senseFlexible();
    AeroDomain domain;
    applyLoads(wind,ecm,domain);
    airSensor_.publishPower(static_cast<std::uint64_t>(info.simTime.count()/3000000),
                            propulsion_.config().batteryVoltage, propulsion_.loads().busCurrent);
    applyElastic(ecm);
    if (acceptanceTrace_ ? now+1.e-9 >= nextTrace_ : now+1.e-9 >= nextStatus_) {
        nextTrace_=now+.003;
        publish(now,std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-started).count(),wind,domain);
    }
}

void LegacyGround::publish(double now,double us,const Vec3 &wind,const AeroDomain &domain)
{
    const auto &c0=body_[0];
    const Vec3 angles=euler(EnuToNed*c0.R)/Rad;
    const Vec3 air=c0.R.transpose()*(c0.v-wind);
    const double beta=std::atan2(air.y(),std::hypot(air.x(),air.z()))/Rad;
    const Eigen::Map<const Eigen::Matrix<double,12,12>> K(frozen::Ka.data()),D(frozen::Da.data());
    const Shape moment=K*shape_+D*shapeRate_;
    std::array<double,16> occupancy{};
    constexpr double bounds[]{25.,15.,15.}; // V3 trim search bounds, diagnostic only.
    for (unsigned j=0;j<12;++j) { occupancy[j]=std::abs(shape_[j])/(Rad*bounds[j%3]); }
    for (unsigned j=0;j<4;++j) {
        occupancy[12+j]=std::max({occupancy[3*j],occupancy[3*j+1],occupancy[3*j+2]});
    }
    const double peak=*std::max_element(occupancy.begin(),occupancy.end());
    double bending=0.,twist=0.;
    for (unsigned j=0;j<4;++j) {
        bending=std::max(bending,std::hypot(moment[3*j],moment[3*j+2]));
        twist=std::max(twist,std::abs(moment[3*j+1]));
    }
    gz::msgs::Double_V message;
    for (double v:{now,peak,bending,double(peak>=1.)}) { message.add_data(v); }
    for (double v:occupancy) { message.add_data(v); }
    for (double v:{twist,shape_.cwiseAbs().maxCoeff(),c0.r.z(),c0.v.head<2>().norm(),
                   angles.x(),angles.y(),angles.z(),beta,us}) { message.add_data(v); }
    for (double v:actuators_.applied) { message.add_data(v); }
    if (now+1.e-9>=nextStatus_) {
        nextStatus_=now+.010;
        envelope_.Publish(message);
    }
    if (!trace_) { return; }
    double sweep=1.e9;
    for (unsigned i=0;i<6;++i) {
        const auto &link=body_[RigidLink[frozen::MotorBody[i]-1]];
        const Vec3 axis=link.R*vectorAt(frozen::MotorAxis,i);
        sweep=std::min(sweep,(link.r+link.R*motorArm_[i]).z()-.5*propulsion_.config().diameter*std::hypot(axis.x(),axis.y()));
    }
    trace_ << now << ',' << c0.r.x() << ',' << c0.r.y() << ',' << c0.r.z() << ','
        << air.norm() << ',' << c0.v.head<2>().norm() << ',' << inputMask_ << ',' << domain.speed
        << ',' << domain.alpha << ',' << domain.beta << ',' << domain.flap << ',' << sweep;
    for (int i:RigidLink) {
        const Vec3 a=euler(EnuToNed*body_[i].R)/Rad;
        trace_ << ',' << a.x() << ',' << a.y() << ',' << a.z();
    }
    for (double v:shape_) { trace_ << ',' << v/Rad; }
    for (double v:actuators_.applied) { trace_ << ',' << v; }

    for (const auto &body : body_) {
        const Vec3 attitude = euler(EnuToNed*body.R)/Rad;
        trace_ << ',' << attitude.x() << ',' << attitude.y();
    }
    const auto &motors = propulsion_.loads();
    trace_ << ',' << peakServoRate_ << ',' << us << ',' << motors.busCurrent;
    for (std::size_t i = 0; i < MotorCount; ++i) {
        trace_ << ',' << motors.phaseCurrent[i] << ',' << motors.omega[i] * (30. / Pi)
               << ',' << motors.thrust[i] << ',' << motors.torque[i];
    }
    if (acceptanceTrace_) {
        trace_ << ',' << beta << ',' << std::atan2(air.z(),air.x())/Rad
               << ',' << wind.x() << ',' << wind.y() << ',' << wind.z();
    }
    trace_ << '\n';
    peakServoRate_ = 0.;
}

} // namespace xin0

GZ_ADD_PLUGIN(xin0::LegacyGround,gz::sim::System,gz::sim::ISystemConfigure,gz::sim::ISystemPreUpdate)
