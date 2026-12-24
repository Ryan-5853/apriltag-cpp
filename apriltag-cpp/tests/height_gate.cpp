#include "arm_control.hpp"
#include <iostream>
using namespace apt;
static_assert(!ArmLookup::trackingHeightAllowed(269.99,270));
static_assert(ArmLookup::trackingHeightAllowed(270,270));
static_assert(ArmLookup::trackingHeightAllowed(400,270));
static_assert(!ArmLookup::trackingHeightAllowed(400.01,270));
int main(int argc,char** argv) {
    if(argc!=2 && argc!=3) return 2;
    std::string root=argv[1];
    auto a=json::parse(readFile(root+"/config.json")).at("arm");
    int upper=argc==3?std::stoi(argv[2]):400;
    if(argc==3) a["max_height_mm"]=upper;
    else a.erase("max_height_mm");
    ArmLookup lookup(json::parse(readFile(root+"/arm-runtime.json")));
    Config cfg(json{{"bind_cores",false},{"calibrated",true},{"arm",a}});
    ArmControl arm(cfg,root+"/config.json");
    Result r{};
    r.count=1;
    auto& t=r.tags[0];
    t.id=a.at("target_tag_id").get<int>();
    t.has_pose=true;t.approximate=false;t.margin=100;
    ArmPoint ext(a.at("extension_mm").get<double>(),a.at("extension_deg").get<double>(),a.at("extension_z_mm").get<double>());
    ArmPoint gap(a.at("track_back_mm").get<double>(),a.at("track_left_mm").get<double>(),a.at("track_up_mm").get<double>());
    int low=0,high=0,pass=0,onlyOne=0;
    for(int z=150;z<=600;z+=5){
        ArmPoint p(120,0,z);
        auto e=lookup.query(p,{},{},ext);
        if(!e.target_camera||!e.uvh)continue;
        auto q=lookup.query(lookup.trackingPoint(*e.target_camera,gap),{},e.offset,ArmPoint(0,0,0));
        if(!q.uvh)continue;
        double h=(*e.uvh)[2],k=(*q.uvh)[2];
        bool l=std::min(h,k)<270,u=std::max(h,k)>upper;
        t.translation=p;
        ++r.meta.id;r.meta.decoded_ns=nowNs();arm.submit(r,nowNs());
        json s;
        for(int i=0;i<200;i++){
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            s=arm.status();
            if(s.value("frame_id",0u)==r.meta.id)break;
        }
        if(s.value("frame_id",0u)!=r.meta.id||s.at("enabled")==true||s.at("height_blocked")!=(l||u)||
           ((l||u)&&(s.at("exact_reachable")==true||s.at("in_range")==true))){
            std::cerr<<h<<" "<<k<<" "<<s.dump().substr(0,1600)<<std::endl;return 1;
        }
        low+=l;high+=u;pass+=!l&&!u;onlyOne+=(h>upper)!=(k>upper);
    }
    std::cout<<"low="<<low<<" high="<<high<<" pass="<<pass<<" one above="<<onlyOne<<std::endl;
    return !(low&&high&&pass&&onlyOne);
}
