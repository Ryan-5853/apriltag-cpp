#include "arm_control.hpp"
#include <filesystem>
#include <iostream>
using namespace apt;
void check(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
int main(int argc,char** argv){
    check(argc==3 && std::filesystem::canonical(argv[1]).string().find("/dev/pts/")==0,"PTY required");
    auto table=json::parse(readFile(std::string(argv[2])+"/arm-runtime.json"));
    ArmLookup lookup(table);
    auto config=json::parse(readFile(std::string(argv[2])+"/config.json")).at("arm");
    config["serial_device"]=argv[1];
    config["target_tag_id"]=0;
    config["yaw_offset_deg"]=12.;
    config["yaw_tolerance_deg"]=5.;
    config["stable_ms"]=200;
    config["track_back_mm"]=40;
    config["track_left_mm"]=config["track_up_mm"]=0;
    config["horizontal_mm_s"]=60;config["vertical_mm_s"]=40;
    ArmPoint ext(config.at("extension_mm").get<double>(),config.at("extension_deg").get<double>(),config.at("extension_z_mm").get<double>());
    ArmPoint tag,precise,custom;
    config["post_wait_ms"]=1100;
    config["post_speed"]=1800;
    bool found=false;
    for(int z=120;z<=600&&!found;z+=20)for(int x=220;x>=-200&&!found;x-=20){
        tag=ArmPoint(x,0,z);
        auto a=lookup.query(tag,{},{},ext);
        if(!lookup.reachable(a)||(*a.uvh)[2]<260) continue;
        precise=*a.target_camera;
        auto b=lookup.query(lookup.trackingPoint(precise,{40,0,0}),{},{},ArmPoint(0,0,0));
        found=lookup.reachable(b)&&(*b.uvh)[2]>=260;if(found)custom=*b.uvh;
    }
    check(found,"no test target");
    std::cout<<"tag "<<tag<<std::endl;
    for(int scenario:{0,1}){        config["min_height_mm"]=scenario==3?400:250;
        config["post_custom"]=scenario==0?1:0;
        config["post_u_mm"]=custom[0];config["post_v_mm"]=custom[1];config["post_h_mm"]=custom[2];
        const int automatic=scenario!=0;
        config["auto_grasp"]=automatic;
        Config cfg(json{{"bind_cores",false},{"calibrated",true},{"arm",config}});
        ArmControl arm(cfg,std::string(argv[2])+"/config.json");
        arm.enable(true);
        Result r;
        r.tags[0].has_pose=true;r.tags[0].approximate=false;r.tags[0].margin=100;
        auto feed=[&](ArmPoint p,int n,bool lost=false){
            json s;
            for(int i=0;i<n;++i){
                r.count=lost?0:1;r.tags[0].translation=p;
                ++r.meta.id;r.meta.decoded_ns=nowNs();arm.submit(r,nowNs());
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                s=arm.status();
                if(!s.at("enabled").get<bool>())throw std::runtime_error(s.at("serial_error"));
                check(s.at("level_command_pitch_deg").is_null()||s.at("level_command_pitch_deg")==0,"pitch");
            }
            return s;
        };
        json s;
        const auto ray=lookup.radial(tag);
        auto orient=[&](double error){
            const auto angle=std::atan2(ray[1],ray[0])+(12.-error)*CV_PI/180.;
            const double c=std::cos(angle),s=std::sin(angle);
            const cv::Matx33d body(c,s,0,s,-c,0,0,0,-1);
            cv::Matx33d rot;
            for(int i=0;i<9;++i)rot.val[i]=table.at("rotation")[i/3][i%3];
            Tag ref;ref.rotation=cv::Matx33d::eye();
            r.tags[0].rotation=rot.t()*body*aircraftPose(ref).camera_body.t();
        };
        orient(-6);
        s=feed(tag,35);
        check(!s.at("yaw_ok").get<bool>()&&std::abs(s.at("yaw_error_deg").get<double>()+6)<.01&&
            !s.value("close_confirmed",true)&&s.at("stable_ms")==0,"yaw blocked");
        if(!automatic){
            bool rejected=false;
            try{arm.moveGripper(true);}catch(const std::runtime_error&){rejected=true;}
            check(rejected,"manual yaw bypass");
        }
        orient(4);
        s=feed(tag,40);
        check(s.at("yaw_ok").get<bool>(),"yaw allowed");
        if(!automatic){
            check(!s.value("close_confirmed",true),"manual only");
            auto a=s.at("target_camera_mm").get<std::array<double,3>>();
            check(std::abs(cv::norm(ArmPoint(a.data())-precise)-40)<1e-5,"gap");
            arm.moveGripper(true);
            s=feed(tag,20);
        }
        check(s.value("close_confirmed",false)&&s.at("grabbing")==true,"grasp");
        arm.moveGripper(false);
        arm.enable(false);
        std::cout<<"yaw passed auto="<<automatic<<std::endl;
    }
}
