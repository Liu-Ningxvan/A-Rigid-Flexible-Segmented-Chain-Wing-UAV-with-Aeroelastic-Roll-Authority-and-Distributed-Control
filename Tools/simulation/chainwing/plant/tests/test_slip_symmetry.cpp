// Equal current on both sides must reproduce shared-bus Xin2 loads bit for bit.
// Exercise the split-current candidate offline, without changing the aircraft.
#include "Aero.hpp"
#include "Propulsion.hpp"
#include <Eigen/Geometry>
#include <array>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace xin0;
double current(double rpm) {
    const PropulsionConfig cfg{};
    const double n=rpm/60.,D=cfg.diameter,J=std::min(1.2,15./(n*D)),k=30./Pi/cfg.kvRpmPerVolt;
    const double amp=cfg.noLoadCurrent+cfg.density*std::pow(D,5)*n*n*std::max(.004,.047+.014*J-.064*J*J)/(2*Pi*k);
    const double duty=(cfg.resistance*amp+k*2*Pi*n)/cfg.batteryVoltage;
    return duty*amp/cfg.busEfficiency;
}
struct WallAudit { double armX{}, armZ{}, localX{}, localZ{}; };
// Motor order C0L,F1,F2,C0R,R1,R2. Use measured total for the balanced case.
std::array<double,2> candidate(const MotorVector &i,double measured) {
    const double left=i[0]+i[1]+i[2],right=i[3]+i[4]+i[5];
    if(left==right)return {measured,measured};
    return {2*left,2*right};
}
Wrench wall(double l,double r,int split,double speed=15,double alpha=4,double def=0,WallAudit *audit=nullptr) {
    const auto grid=selectAeroGrid("new-rear-wing");
    const double sum=l+l+l+r+r+r;
    const auto buses=candidate(MotorVector{l,l,l,r,r,r},sum);
    const double left=split ? buses[0] : sum;
    const double right=split ? buses[1] : sum;
    const Flaps d=Flaps::Constant(def*Rad);
    const Aero a(d,grid,left/80.), b(d,grid,right/80.);
    const Vec3 v{speed*cos(alpha*Rad),0.,speed*sin(alpha*Rad)};
    constexpr double y[]={0,-.84,-1.31,-1.78,-2.25,0,.84,1.31,1.78,2.25};
    Wrench total=Wrench::Zero();
    for(int z=0;z<10;++z)for(int j=0;j<3;++j) {
        const Wrench w=(z<5 ? a:b).station(z,j,v,Vec3::Zero(),Mat3::Identity());
        if(audit) {
            audit->armX+=y[z]*w(2);audit->armZ-=y[z]*w(0);
            audit->localX+=w(3);audit->localZ+=w(5);
        }
        total+=w;
        total.tail<3>()+=Vec3{0,y[z],0}.cross(w.head<3>());
    }
    return total;
}
int main(){
    unsigned same=0;
    for(double i:{0.,.75,1.1,5.37,13.3333,18.})for(double v:{10.,12.5,15.,20.,25.})
    for(double a:{-4.,0.,4.,9.,12.})for(double u:{-20.,-7.,0.,10.,20.}) {
        auto old=wall(i,i,0,v,a,u),candidate=wall(i,i,1,v,a,u);
        if(!old.allFinite() || !candidate.allFinite() || std::memcmp(old.data(),candidate.data(),sizeof(double)*6))throw std::runtime_error("symmetric mismatch");
        ++same;
    }
    const double l=current(6019),r=current(951);
    std::cout<<std::setprecision(16)<<"symmetric="<<same<<" mismatches=0\n";
    std::cout<<"I_left="<<6*l<<" I_right="<<6*r<<" total="<<3*(l+r)<<"\n";
    for(int split:{0,1}) {
        WallAudit a{};
        const Wrench w=wall(l,r,split,15.,4.,0.,&a);
        if(!w.allFinite())throw std::runtime_error("non-finite asymmetric loads");
        std::cout<<"armX="<<a.armX<<" armZ="<<a.armZ<<" localX="<<a.localX<<" localZ="<<a.localZ<<"\n";
        std::cout<<"split="<<split<<" Mx="<<w(3)<<" Mz="<<w(5)<<"\n";
    }
}
