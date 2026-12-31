#include "arm_control.hpp"
#include <filesystem>
#include <iostream>
#include <thread>
#include <cassert>
using namespace apt;
int main(int argc,char** argv){
    if(argc!=3||std::filesystem::canonical(argv[1]).string().find("/dev/pts/")!=0)return 1;
    const std::string root=argv[2],file=root+"/config.json";
    auto table=json::parse(readFile(root+"/arm-runtime.json"));
    ArmLookup lookup(table);
    auto cfg=json::parse(readFile(file));
    cfg["calibrated"]=true;cfg["bind_cores"]=false;
    auto& arm=cfg["arm"];
    arm["serial_device"]=argv[1];arm["auto_grasp"]=1;
    arm["target_tag_id"]=0;arm["stable_ms"]=250;
    arm["yaw_tolerance_deg"]=180;arm["xy_tolerance_mm"]=10000;
    arm["track_left_mm"]=arm["track_up_mm"]=0;arm["track_back_mm"]=40;
    arm.erase("auto_grasp_guard_ms");
    assert(Config(cfg).j.at("arm").at("auto_grasp_guard_ms")==1000);
    for(int bad:{-1,10001}){
        arm["auto_grasp_guard_ms"]=bad;
        try{Config rejected(cfg);assert(false);}catch(const std::exception&){}
    }
    ArmPoint ext(arm.at("extension_mm"),arm.at("extension_deg"),arm.at("extension_z_mm"));
    ArmPoint tag;
    bool found=false;
    for(int z=500;z>=100&&!found;z-=25)for(int x=0;x<=400&&!found;x+=25)
      for(int y=-150;y<=150&&!found;y+=30){
        tag=ArmPoint(x,y,z);
        auto a=lookup.query(tag,{},{},ext);
        if(!lookup.reachable(a)||(*a.uvh)[2]<280||(*a.uvh)[2]>590)continue;
        auto b=lookup.query(lookup.trackingPoint(*a.target_camera,{40,0,0}),{},{},ArmPoint(0,0,0));
        found=lookup.reachable(b)&&(*b.uvh)[2]>=280&&(*b.uvh)[2]<=590;
    }
    assert(found);
    std::cout<<"target "<<tag<<std::endl;
    Result r{};r.count=1;
    r.tags[0].id=0;r.tags[0].has_pose=true;r.tags[0].margin=100;
    r.tags[0].approximate=false;r.tags[0].translation=tag;
    r.tags[0].rotation=cv::Matx33d::eye();
    for(int guard:{1000,350,0}){
        arm["auto_grasp_guard_ms"]=guard;
        const int stable=guard==350?0:250;
        arm["stable_ms"]=stable;
        ArmControl control(Config(cfg),file);
        auto feed=[&](){
            ++r.meta.id;r.meta.decoded_ns=nowNs();control.submit(r,nowNs());
            std::this_thread::sleep_for(std::chrono::milliseconds(16));
            auto s=control.status();
            if(s["serial_error"]!="")throw std::runtime_error(s["serial_error"].get<std::string>());
            return s;
        };
        for(int n=0;n<25;++n)assert(feed()["stable_ms"]==0);
        for(int pass=0;pass<(guard==1000?2:1);++pass){
            control.enable(true);
            assert(control.status()["stable_ms"]==0);
            if(guard==350){
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                assert(control.status()["auto_grasp_guard_waiting"]==true);
            }
            const auto start=nowNs();
            bool sawGuard=false,started=false;
            json s;
            for(int n=0;n<180;n++){
                s=feed();
                const auto ms=(nowNs()-start)/1000000;
                if(s["auto_grasp_guard_waiting"]==true||s["auto_grasp_guard_remaining_ms"]>0){
                    assert(!s.at("auto_armed").get<bool>()&&s["stable_ms"]==0&&!s.at("grabbing").get<bool>());
                    if(s["auto_grasp_guard_remaining_ms"]>0)sawGuard=true;
                }
                if(s["stable_ms"]>0){assert(ms>=unsigned(guard));started=true;}
                if(guard==1000&&pass==0&&s["stable_ms"]>=70)break;
                if(s["close_confirmed"]==true){
                    assert(ms>=unsigned(guard+stable));
                    std::cout<<"guard "<<guard<<" stable "<<stable<<" closed "<<ms<<" ms"<<std::endl;
                    break;
                }
            }
            if(s["close_confirmed"]!=true&&!(guard==1000&&pass==0))
                std::cerr<<s["message"]<<" yaw="<<s["yaw_ok"]<<" xy="<<s["xy_ok"]<<" stable="<<s["stable_ms"]<<std::endl;
            assert(sawGuard==(guard!=0));
            if(guard==1000&&pass==0)assert(started&&s["close_confirmed"]==false);
            else assert(s["close_confirmed"]==true);
            control.enable(false);
            assert(control.status()["stable_ms"]==0);
        }
    }
    std::cout<<"startup guard OK"<<std::endl;
}
