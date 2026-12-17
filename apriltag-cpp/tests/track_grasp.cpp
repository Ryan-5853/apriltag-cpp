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
    for(double radius:{55.,600.}){
        ArmLookupResult prev;
        double worst=0,travel=0;int missing=0;
        for(int j=-75;j<=75;++j){
            double angle=j*.015;
            ArmPoint p(-410+radius*std::cos(angle),radius*std::sin(angle),330);
            auto next=lookup.nearest(p,{},prev);
            if(!next.ticks){++missing;continue;}
            check((*next.uvh)[2]>=250,"unsafe projection");
            if(prev.ticks){
                double step=cv::norm(*next.target_camera-*prev.target_camera);
                worst=std::max(worst,step);travel+=step;
            }
            prev=next;
        }
        std::cout<<"radius "<<radius<<" worst step "<<worst<<" missing "<<missing<<" travel "<<travel<<std::endl;
        check(!missing&&worst<=10.001&&travel>50,"boundary continuity");
    }
    for(int scenario:{3,0,1,2}){
        config["min_height_mm"]=scenario==3?400:250;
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
        if(scenario==3) {
            auto raised=feed(tag,30);
            check(raised.value("height_blocked",false)&&raised.value("home_target_sent",false)&&
                  !raised.value("close_confirmed",true),"adjustable height gate");
            arm.enable(false);
            continue;
        }
        auto s=feed({120,0,110},20);
        check(s.value("height_blocked",false)&&!s.value("exact_reachable",true)&&s.value("home_commanded",false),"height interlock");
        s=feed({1400,300,700},25);
        std::cout<<s.at("message")<<" "<<s.value("lookup_ms",0.)<<std::endl;
        check(s.value("boundary",false)&&s.at("in_range")==true&&!s.value("home_commanded",true)&&!s.value("close_confirmed",true),"boundary");
        if(!automatic){
            auto low=feed({120,0,110},1);
            check(low.value("height_blocked",false)&&low.value("home_commanded",false),"immediate low retreat");
            bool sent=low.value("home_target_sent",false);
            for(int i=0;i<100&&!sent;++i) {
                auto rising=feed(tag,1);
                check(rising.value("height_blocked",false),"height latch interrupted");
                sent=rising.value("home_target_sent",false);
            }
            check(sent,"height return not completed");
        }
        if(automatic) for(int i=0;i<26;++i){
            s=feed(tag+ArmPoint(i*3,0,0),1);
            check(!s.value("close_confirmed",true),"fast");
        }
        s=feed(tag,40);
        if(!automatic){
            check(!s.value("close_confirmed",true),"manual only");
            auto a=s.at("target_camera_mm").get<std::array<double,3>>();
            check(std::abs(cv::norm(ArmPoint(a.data())-precise)-40)<1e-5,"gap");
            arm.moveGripper(true);
            s=feed(tag,20);
        }
        if(scenario==2){
            check(!s.value("close_confirmed",true)&&s.at("gripper_error")!=""&&s.at("gripper_release_ready")==true,"release after close fault");
            try {arm.moveGripper(false);check(false,"expected release fault");}
            catch(const std::runtime_error&){check(arm.status().at("gripper_error")!="","release fault");}
            check(arm.status().at("gripper_release_ready")==true,"release retry");
            arm.moveGripper(false);
            s=feed(tag,25);
            check(s.at("gripper_error")==""&&!s.value("close_confirmed",true)&&!s.value("auto_armed",true),"fault recovery");
            arm.enable(false);
            std::cout<<"passed blocked jaw and retry"<<std::endl;
            continue;
        }
        check(s.value("close_confirmed",false)&&s.at("grabbing")==true,"grasp");
        auto a=s.at("target_camera_mm").get<std::array<double,3>>();
        check(cv::norm(ArmPoint(a.data())-precise)<1e-5,"exact");
        s=feed({0,0,80},5);
        check(s.at("target_camera_mm")==json::array({a[0],a[1],a[2]}),"frozen target");
        if(scenario==1){
            arm.emergencyHome();
            s=feed(tag,60);
            check(s.value("emergency",false)&&s.at("home_target_sent")==true&&!s.value("close_confirmed",true),"emergency");
        } else {
            s=feed(tag,105,true);
            check(s.value("post_state","")=="done"&&s.at("command_ticks")==json(lookup.returnPose(config)),"post pose");
            arm.moveGripper(false);
        }
        s=feed(tag,25);
        check(!s.value("close_confirmed",true),"retrigger");
        arm.enable(false);
        std::cout<<"passed auto="<<automatic<<std::endl;
    }
}
