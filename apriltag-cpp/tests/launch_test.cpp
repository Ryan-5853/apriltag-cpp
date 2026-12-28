#include "arm_control.hpp"
#include <filesystem>
#include <thread>
#include <cassert>
#include <iostream>
using namespace apt;
int main(int argc,char** argv){
    if(argc!=3||std::filesystem::canonical(argv[1]).string().find("/dev/pts/")!=0)return 1;
    std::string file=std::string(argv[2])+"/config.json";
    auto cfg=json::parse(readFile(file));
    cfg["arm"]["serial_device"]=argv[1];cfg["calibrated"]=false;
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
    send("teach");wait("idle");
    auto q=send("empty",{{"name","P"}}).at("actual");
    send("park",{{"name","P"}});
    q[0]=q[0].get<int>()+24;
    json rows=json::array({json{{"event","clamp"},{"speed",720},{"acceleration",48},{"wait",50}},json{{"point","P"},{"loaded",false},{"ticks",q},{"speed",600},{"acceleration",32},{"wait",60}}});
    send("path",{{"name","A"},{"rows",rows}});
    send("pickup",{{"name","A"}});
    auto cycle=wait("waiting").at("cycle");
    assert(!ready);
    send("positioned",{{"cycle",cycle}});
    assert(ready);
    try{send("jaw",{{"close",false}});return 2;}catch(const std::exception&){}
    send("fly",{{"cycle",cycle}});
    assert(!ready);wait("idle");arm.enable(false);
    std::cout<<"launch PTY OK"<<std::endl;
}
