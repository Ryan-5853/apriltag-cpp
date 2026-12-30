#include "arm_control.hpp"
#include <filesystem>
#include <iostream>
using namespace apt;
using namespace std::chrono_literals;
void check(bool b,const char* msg){if(!b)throw std::runtime_error(msg);}
int main(int argc,char** argv){
    check(argc==2&&std::filesystem::canonical(argv[1]).string().find("/dev/pts/")==0,"PTY only");
    auto data=json::parse(readFile("./config.json"));
    auto &arm=data["arm"];
    arm["serial_device"]=argv[1];arm["yaw_tolerance_deg"]=180;arm["auto_grasp"]=1;
    arm["grip_tolerance_ticks"]=100;
    data["bind_cores"]=false;
    Config cfg(data);
    std::atomic<uint64_t> deadline{0};
    ArmControl c(cfg,"./config.json",&deadline);
    Result r;r.count=1;r.tags[0].id=0;r.tags[0].has_pose=true;r.tags[0].approximate=false;
    r.tags[0].margin=80;r.tags[0].translation=ArmPoint(-9.5,13.3,340.6);
    auto feed=[&](int n){
        while(n--){
            ++r.meta.id;r.meta.decoded_ns=nowNs();c.submit(r,nowNs());
            std::this_thread::sleep_for(12ms);
        }
    };
    auto state=[&](){return c.recovery({{"op","status"}});};
    auto mode=[](int q){std::ofstream("test_position")<<q;};
    auto fail=[&](json req){
        bool denied=false;
        try{c.recovery(req);}catch(const std::exception& e){denied=true;std::cout<<e.what()<<std::endl;}
        check(denied&&deadline==0,"power must be denied");
    };
    for(int scenario:{0,1,2,3}){
        std::cout<<"scenario "<<scenario<<std::endl;
        mode(1604);c.enable(true);
        for(int i=0;i<200&&!state()["can_recover"].get<bool>();++i)feed(1);
        std::cout<<c.status().at("message")<<" "<<state()["grip"]<<std::endl;
        check(state()["can_recover"]==true,"semi wait");
        check(state()["can_power_off"]==false,"101 ticks must fail");
        auto g=state()["grip"];
        check(g["repeats"].get<int>()>1,"no repeated close");
        json req={{"op","childPowerOff"},{"grip_cycle",g["cycle"]},{"visual_confirmed",true}};
        fail(req);
        mode(1603);feed(26);
        check(state()["can_power_off"]==true,"100 ticks must pass");
        fail({{"op","childPowerOff"}});
        fail({{"op","childPowerOff"},{"visual_confirmed",true},{"grip_cycle","old"}});
        if(scenario==0){
            mode(-1);fail(req);feed(10);
            check(state()["can_power_off"]==false,"timeout");
            mode(1503);feed(28);
            c.recovery(req);
            check(deadline>nowNs(),"not granted");
            auto n=state()["grip"]["repeats"];feed(28);
            check(deadline>nowNs()&&n==state()["grip"]["repeats"],"post power repeat");
            mode(2200);feed(16);check(deadline==0,"loss revocation");
        }else if(scenario==1){
            c.moveGripper(false);feed(24);fail(req);
        }else if(scenario==2){
            c.emergencyHome();feed(24);fail(req);
        }else{
            c.recovery(req);check(deadline>nowNs(),"second grant");
        }
        c.enable(false);feed(15);fail(req);
        check(deadline==0,"stop revocation");
    }
    std::cout<<"J6 PTY checks passed"<<std::endl;
}
