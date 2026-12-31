#include "arm_control.hpp"
#include <filesystem>
#include <thread>
#include <cassert>
#include <iostream>
using namespace apt;
int main(int argc,char** argv){
    if(argc!=4||std::filesystem::canonical(argv[1]).string().find("/dev/pts/")!=0)return 1;
    std::string file=std::string(argv[2])+"/config.json";
    auto cfg=json::parse(readFile(file));
    cfg["arm"]["serial_device"]=argv[1];cfg["calibrated"]=true;
    std::atomic<bool> ready{false};
    ArmControl arm(Config(cfg),file);
    auto send=[&](std::string op,json req=json::object()){
        req["op"]=op;req["launch"]=true;
        return arm.recovery(req,&ready);
    };
    auto wait=[&](std::string phase){
        for(int i=0;i<300;i++){
            auto s=send("status");
            if(s.at("ready")==true&&s.at("phase")==phase)return s;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        throw std::runtime_error(send("status").at("message").get<std::string>());
    };
    send("teach");wait("idle");send("cancel");
    assert(!arm.status().at("startup_home").get<bool>());
    arm.enable(false);
    arm.enable(true);
    std::string mode=argv[3];
    for(int i=0;i<500;i++){
        auto st=arm.status();
        if(!st.at("enabled").get<bool>()){
            std::cout<<st.at("message")<<std::endl;
            return 2;
        }
        if(!st.at("startup_home").get<bool>()){
            assert(st.at("tx_frames")==1&&st.at("stable_ms")==0);
            const bool automatic=st.at("config").at("auto_grasp")==1;
            const bool guarded=automatic&&st.at("config").at("auto_grasp_guard_ms")!=0;
            assert(st.at("auto_grasp_guard_waiting")==guarded);
            assert(st.at("auto_armed")==(automatic&&!guarded));
            arm.enable(false);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            assert(arm.status().at("enabled")==false);
            return 0;
        }
        assert(st.at("auto_armed")==false);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return 3;
}
