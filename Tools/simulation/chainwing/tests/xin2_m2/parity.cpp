#include "FlightLogic.hpp"
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace rsls;
namespace fp=rsls::profiles;
using PV=fp::PortValues;
using OB=fp::NewObservation;
template<typename T> void emit(std::ostream &o,const T* v,std::uint32_t n)
{
    o.write((const char*)&n,4);
    for(unsigned j=0;j<n;++j){float x=v[j];o.write((const char*)&x,4);}
}
int main(int argc,char**)
{
    const auto &p=fp::RearWing;
    if(!p.valid(fp::Architecture::Central)||!p.valid(fp::Architecture::Distributed))return 2;
    std::ofstream profile("build-control/cpp_profile.bin",std::ios::binary);
    emit(profile,p.stateResponse,p.stateTaps*729);emit(profile,p.inputResponse,p.inputTaps*432);
    emit(profile,p.distributedResponse,p.distributedTaps*432);
    emit(profile,p.observationIndex.data(),26);emit(profile,p.stateScale.data(),27);
    emit(profile,p.actuatorScale.data(),16);emit(profile,p.trim.data(),16);
    emit(profile,p.fastGain.data(),240);emit(profile,p.trimOffset.data(),45);
    float knots[135];unsigned k=0;
    for(const auto &v:p.feedforward){
        knots[k++]=v.kappa;knots[k++]=v.alpha;knots[k++]=v.w;
        for(float t:v.x)knots[k++]=t;
        for(float t:v.y)knots[k++]=t;
        for(float t:v.actuators)knots[k++]=t;
    }
    emit(profile,knots,k);
    float gains[]={p.rollKi,p.rollKaw,p.rollEtaMax,p.pitchKi,p.pitchKaw,p.pitchEtaMax,p.pitchTrim};
    emit(profile,gains,7);profile.close();
    if (!profile) return 9;
    std::ifstream src("tests/xin2_m2/data/stimulus.bin",std::ios::binary);
    bool dual=argc>1;
    std::ofstream dst(dual?"build-control/cpp_dual.bin":"build-control/cpp_commands.bin",std::ios::binary);
    NewSls central,dis[5],full,boards[5];central.reset();full.reset();
    OuterPI pi{},outer[5]{};
    for(auto &d:dis)d.reset();
    for(auto &d:boards)d.reset();
    OB prev{},last{};
    Feedforward ff{};ff.actuators=p.trim;
    FlightTuning cfg{};cfg.mode=fp::Architecture::Central;cfg.nominal=15.f;
    for(unsigned t=0;t<200;t++){
        OB x{};float a[12];
        src.read((char*)x.data(),27*4);src.read((char*)a,sizeof(a));if(!src)return 3;
        PV out[4]{};out[0]=central.centralized(p,x,ff);
        OB z{};for(unsigned j=0;j<27;j++)z[j]=x[j]/p.stateScale[j];
        for(unsigned b=0;b<5;b++){
            if(t)dis[b].pushCohort(t-1,prev,31);
            const auto d=dis[b].distributed(p,b,z,ff);
            for(unsigned i=0;i<16;i++)out[1][i]+=d[i];
        }
        prev=z;
        xin1::Input in{};
        for(auto &board:in.boards){
            board.roll=a[0];board.pitch=a[1];board.gyro={a[2],a[3],a[4]};
        }
        in.velocityFrd={15.,0.,a[5]};in.pitchReference=a[8];
        in.desiredRatesFrd={a[9],a[10],a[11]};in.airspeed=15.;
        AirData air{};air.fyNorm=a[6];air.qSlow=1.f/p.feedforward[2].kappa;air.qScale=1.f;
        xin1::Result r{};
        if(!full.update(in,true,air,cfg,pi,r))return 4;
        if(dual)for(unsigned tick=1;tick<fp::ratio(fp::Architecture::Central);tick++)if(!full.update(in,false,air,cfg,pi,r))return 7;
        for(auto i:fp::Servo)out[2][i]=r.command[i];
        for(auto i:fp::Motor)out[2][i]=r.motorDifference[i];
        OB now{};
        for(unsigned b=0;b<5;b++){
            xin1::Result s{};rsls::Array<float,7> local{};
            if(!boards[b].updateDistributed(in,true,air,b,t,last,t?31:0,outer[b],s,local))return 5;
            if(dual)for(unsigned tick=1;tick<fp::ratio(fp::Architecture::Distributed);tick++)if(!boards[b].updateDistributed(in,false,air,b,t,last,t?31:0,outer[b],s,local))return 8;
            for(unsigned i=0;i<fp::StateCount[b];i++)now[fp::observationColumn(b,i)]=local[i];
            for(auto i:fp::BoardServo[b])out[3][i]=s.command[i];
            for(auto i:fp::Motor)out[3][i]+=s.motorDifference[i];
        }
        last=now;float mean=0;
        for(auto i:fp::Motor)mean+=out[3][i]/6.f;
        for(auto i:fp::Motor)out[3][i]-=mean;
        for(auto &o:out)dst.write((const char*)o.data(),4*16);
    }
    dst.close();
    return dst?0:6;
}
