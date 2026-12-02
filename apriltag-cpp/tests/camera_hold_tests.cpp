#include "common.hpp"
#include "landing.hpp"
#include <cmath>
#include <deque>
#include <iostream>
using namespace apt;
static void check(bool v,const char* s){if(!v)throw std::runtime_error(s);}
int main(int argc,char** argv){try{
    check(argc==2,"Preset path required");Config full(json::parse(readFile(argv[1])));auto cfg=full.j.at("landing");
    check(cfg["hover_thrust"]==.3&&cfg["yaw_reference"]=="visual_hold","Wrong conservative preset");
    V3 center=cfg.at("target_pad_mm").get<V3>();
    auto up=cameraToPad(cfg,{0,-10,0}),left=cameraToPad(cfg,{-10,0,0});
    check(up[0]>0&&left[1]<0,"Camera NWU mapping wrong");
    for(double offset:{-150.,0.,125.})for(double visualYaw:{-90.,0.,75.}){
        auto effective=cfg;effective["pad_x_heading_deg"]=offset;effective["yaw_target_deg"]=std::remainder(visualYaw+offset,360.);
        AttitudeController pid;V3 p{center[0]+60,center[1]-50,250},v{},applied{};
        std::deque<V3> history(5,p);constexpr double dt=.02;
        for(int step=0;step<3100;++step){
            auto measured=history.front();history.pop_front();history.push_back(p);
            for(int k=0;k<3;++k)measured[k]+=.5*std::sin(step*.31+k);
            bool active=step>=100;auto out=pid.step(effective,measured,dt,active);auto q=out.q;
            check(out.thrust>=.24&&out.thrust<=.36,"Conservative thrust bound exceeded");
            check(std::acos(std::clamp(1-2*(q[1]*q[1]+q[2]*q[2]),-1.,1.))*180/CV_PI<=5.00001,"Conservative tilt exceeded");
            if(!active)continue;
            V3 bz{2*(q[1]*q[3]+q[0]*q[2]),2*(q[2]*q[3]-q[0]*q[1]),1-2*(q[1]*q[1]+q[2]*q[2])};
            // 1% hover-thrust mismatch, 80ms visual delay, 70ms acceleration
            // response lag and sub-mm measurement noise. This is a model only.
            double force=9.80665*out.thrust/.303;
            V3 ned{-force*bz[0],-force*bz[1],9.80665-force*bz[2]};auto desired=padToNed(effective,ned);
            for(int k=0;k<3;++k){applied[k]+=dt/(.07+dt)*(desired[k]-applied[k]);v[k]+=applied[k]*dt;p[k]+=1000*v[k]*dt;}
            check(std::hypot(p[0]-center[0],p[1]-center[1])<150&&p[2]>150&&p[2]<600,"Delayed plant escaped test workspace");
        }
        check(std::hypot(p[0]-center[0],p[1]-center[1])<15&&std::abs(p[2]-300)<20,"Conservative delayed model did not converge");
    }
    std::cout<<"PASS: camera-center mapping, visual/PX4 yaw offsets, conservative limits, delayed noisy plant with hover mismatch (simulation only)\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
