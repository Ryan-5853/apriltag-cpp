#include <atomic>
// Standalone test, no serial devices. g++ -std=c++17 -Iinclude tests/recovery_test.cpp -o recovery-test
#include <nlohmann/json.hpp>
#include <filesystem>
#include <iostream>
#include <cassert>
#include <optional>
#include <functional>
#include <algorithm>
using json=nlohmann::json;
using ArmPose=std::array<int,5>;
constexpr uint64_t Millisecond=1000000,LevelPeriod=20*Millisecond;
constexpr int MaxSpeed=2400,MaxAcceleration=254,MaxWaypointStep=24;
constexpr int HomeTolerance=12,ManualSpeed=300,ManualAcceleration=10;
uint64_t nowNs(){return Millisecond;}
std::string disk,backup;
void atomicWrite(std::string path,std::string s){
    (path.find(".backup-")==std::string::npos?disk:backup)=s;
}
std::string readFile(std::string){return disk;}
int poseDistance(ArmPose a,ArmPose b) {
    int d=0;
    for(int i=0;i<5;i++) d=std::max(d,std::abs(a[i]-b[i]));
    return d;
}
int wireSpeed,wireAcceleration;
ArmPose levelGoals(ArmPose,ArmPose b,int speed,int acceleration,bool){
    wireSpeed=speed;wireAcceleration=acceleration;return b;
}
struct Serial {
    ArmPose q{1500,1500,1500,1500,1500},actual=q;
    ArmPose goals(){return q;}
    int reads=0;bool busy=false;
    ArmPose homePositions(){++reads;return actual;}
    int prepared=0;
    json torqueStates(){return json::array({1,1,1,1,1});}
    void prepareAxis(int id,json){q[id-1]=actual[id-1];++prepared;}
    int relaxed=0;
    void relax(int){++relaxed;}
    bool trySend(ArmPose next){if(busy)return false;q=next;return true;}
};
#include "recovery.hpp"
int main() {
    Recovery r;json axes;
    Serial bus;
    for(int i=0;i<5;i++)axes.push_back({{"calibrated_limits",{1000,2000}},{"min_ticks",500},{"max_ticks",3100}});
    auto send=[&](json req){r.command(req,"key",axes,r.teaching,&bus);};
    auto reject=[&](json req){try{send(req);assert(false);}catch(const std::exception&){}};
    r.teaching=true;r.begin(axes);
    {
        Recovery old;Serial sim;
        old.data["key"]="old";
        old.data["points"]["P"]={{"empty",sim.actual}};
        json row={{"point","P"},{"loaded",false},{"wait",0}};
        old.data["paths"]["A"]=json::array({row});
        const auto original=old.data;
        auto call=[&](json req){old.command(req,"new",axes,old.teaching,&sim);};
        auto denied=[&](json req){try{call(req);assert(false);}catch(const std::runtime_error&){}};
        denied({{"op","read"}});denied({{"op","lock"}});
        old.teaching=true;old.begin(axes);
        try{old.command({{"op","lock"}},"new",axes,true,nullptr);assert(false);}catch(const std::runtime_error&){}
        call({{"op","read"}});assert(old.actual==sim.actual&&sim.prepared==0);
        denied({{"op","relax"}});assert(!sim.relaxed);
        call({{"op","relax"},{"unloaded",true}});assert(sim.relaxed==5);
        sim.actual[2]=3200;denied({{"op","lock"}});assert(!sim.prepared);
        sim.actual[2]=1600;call({{"op","lock"}});assert(sim.prepared==5&&sim.q==sim.actual);
        call({{"op","jog"},{"axis",3},{"delta",5}});assert(sim.q[2]==1605);
        denied({{"op","jog"},{"axis",3},{"delta",13}});
        denied({{"op","goto"},{"row",row}});denied({{"op","run"},{"name","A"}});
        denied({{"op","empty"},{"name","new"}});denied({{"op","loaded"},{"name","P"}});
        denied({{"op","deletePath"},{"name","A"}});denied({{"op","mode"},{"mode","auto"},{"name","A"}});
        json fresh={{"op","newLibrary"},{"previous","old"},{"workspace","new"}};
        denied(fresh);old.reset();
        denied({{"op","newLibrary"},{"previous","old"},{"workspace","stale"}});
        assert(!old.running()&&old.data==original&&backup.empty()&&disk.empty());
        call(fresh);denied(fresh);
        assert(json::parse(backup)==original&&json::parse(disk)==old.data);
        assert(old.data["key"]=="new"&&old.data["paths"].empty()&&old.data["points"].empty());
        old.teaching=true;old.begin(axes);
        call({{"op","empty"},{"name","new"}});assert(old.data["points"].contains("new"));
        disk.clear();backup.clear();
    }
    {
        Recovery live; Serial sim;
        live.teaching=true;
        auto limits=axes;
        limits[3]["calibrated_limits"]={1019,2961};
        limits[4]["calibrated_limits"]={1179,2990};
        live.begin(limits);
        sim.q=sim.actual={1666,1627,1657,3080,3078};
        live.command({{"op","recenter"}},"key",limits,true,&sim);
        for(int n=1;n<=32&&live.running();n++){
            live.step(sim,limits,n*LevelPeriod);sim.actual=sim.q;
        }
        const ArmPose expected{1666,1627,1657,2961,2990};
        assert(!live.running()&&sim.q==expected);
        sim.q=sim.actual={1666,1627,1657,3080,3078};
        live.data["points"]["test"]={{"empty",expected}};
        live.command({{"op","goto"},{"row",{{"point","test"},{"loaded",false},{"wait",0}}}},"key",limits,true,&sim);
        live.step(sim,limits,LevelPeriod);assert(sim.q[3]<3080&&sim.q[4]<3078);
    }
    bus.actual[4]=3101;
    reject({{"op","lock"}});assert(bus.prepared==0);
    reject({{"op","empty"},{"name","bad"}});
    {
        Recovery raw;Serial sim;auto limits=axes;
        limits[4]={{"min_ticks",0},{"max_ticks",4095},{"calibrated_limits",{1179,2990}}};
        raw.teaching=true;raw.begin(limits);
        auto command=[&](json req){raw.command(req,"key",limits,raw.teaching,&sim);};
        sim.q=sim.actual={1652,1415,2203,2690,3072};
        command({{"op","empty"},{"name","wrist"}});
        command({{"op","jog"},{"axis",5},{"delta",12}});
        command({{"op","loaded"},{"name","wrist"}});
        const auto& pt=raw.data.at("points").at("wrist");
        assert(pt["empty"][4]==3072&&pt["loaded"][4]==3084&&pt["measured"][4]==3072);
        json row={{"point","wrist"},{"wait",0},{"loaded",false}};
        command({{"op","goto"},{"row",row}});
        for(int n=1;n<=5&&raw.running();++n)raw.step(sim,limits,n*LevelPeriod);
        assert(!raw.running()&&sim.q[4]==3072);
        row["loaded"]=true;
        command({{"op","path"},{"name","raw"},{"rows",json::array({row})}});
        raw.reset();command({{"op","mode"},{"mode","auto"},{"name","raw"}});
        raw.begin(limits);
        for(int n=1;n<=5&&raw.running();++n)raw.step(sim,limits,n*LevelPeriod);
        assert(!raw.running()&&sim.q[4]==3084);
        for(int val:{0,4095}){sim.q[4]=val;assert(Recovery::valid(sim.q,limits)[4]==val);}
        for(int val:{-1,4096}){sim.q[4]=val;try{Recovery::valid(sim.q,limits);assert(false);}catch(const std::exception&){}}
    }
    bus.actual[3]=3079;bus.actual[4]=3077;
    send({{"op","lock"}});assert(bus.prepared==5&&bus.actual==bus.q&&r.torque.size()==5);
    send({{"op","empty"},{"name","outside"}});
    send({{"op","jog"},{"axis",4},{"delta",1}});
    assert(bus.q[3]==3080);
    send({{"op","jog"},{"axis",4},{"delta",-1}});
    send({{"op","jog"},{"axis",4},{"delta",-6}});
    assert(bus.q[3]==3073&&bus.q[4]==3077);
    bus.actual=bus.q;
    send({{"op","recenter"}});
    for(int i=1;i<220&&r.running();i++){
        auto before=bus.q;
        r.step(bus,axes,i*LevelPeriod);
        assert(bus.q[3]<=before[3]&&bus.q[4]<=before[4]&&poseDistance(bus.q,before)<=6);
        for(int k=0;k<3;k++)assert(bus.q[k]==1500);
        bus.actual=bus.q;
    }
    assert(!r.running()&&bus.q[3]==2000&&bus.q[4]==2000);
    send({{"op","cancel"}});r.reset();assert(!r.teaching&&!r.running());
    r.teaching=true;r.begin(axes);
    bus.actual[3]=bus.actual[4]=1500;send({{"op","lock"}});
    send({{"op","empty"},{"name","other"}});
    send({{"op","empty"},{"name","p"}});
    send({{"op","jog"},{"axis",2},{"delta",6}});
    send({{"op","loaded"},{"name","p"}});
    assert(!r.data["points"]["other"].contains("loaded"));
    auto p=r.data["points"]["p"];
    assert(p["empty"][1]==1500&&p["loaded"][1]==1506&&p["measured"][1]==1500);
    json a={{"point","p"},{"loaded",true},{"wait",100}};
    auto b=a;b["loaded"]=false;
    {
        Recovery motion;Serial sim;
        motion.data=r.data;
        json fast={{"point","p"},{"loaded",false},{"ticks",{1524,1500,1500,1500,1500}},
                   {"wait",40},{"speed",2400},{"acceleration",72}};
        json slow=fast;slow["speed"]=100;slow["acceleration"]=1;slow["ticks"][0]=1528;
        json jaw={{"event","release"},{"speed",900},{"acceleration",60},{"wait",0}};
        auto save=[&](json rows){motion.command({{"op","path"},{"name","motion"},{"rows",rows}},"key",axes,false,nullptr);};
        for(auto bad:{json{{"speed",99}},json{{"speed",2401}},json{{"speed",200.5}},
                      json{{"acceleration",0}},json{{"acceleration",255}},json{{"acceleration",nullptr}}}){
            for(auto row:{fast,jaw}){
                row.update(bad);
                try{save(json::array({row}));assert(false);}catch(const std::exception&){}
            }
        }
        save(json::array({fast,jaw,slow}));
        motion.data=json::parse(disk);
        motion.command({{"op","mode"},{"name","motion"},{"mode","auto"}},"key",axes,false,nullptr);
        motion.begin(axes);
        motion.step(sim,axes,LevelPeriod);
        assert(sim.q[0]==1524&&wireSpeed==2400&&wireAcceleration==72&&motion.due==30*Millisecond);
        motion.step(sim,axes,motion.due);
        assert(wireSpeed==2400&&wireAcceleration==72);
        bool sent=false;
        motion.step(sim,axes,3*LevelPeriod,[&](bool close,int speed,int acc){
            assert(!close&&speed==900&&acc==60);sent=true;
        });
        assert(sent);
        motion.step(sim,axes,4*LevelPeriod);
        assert(sim.q[0]==1526&&wireSpeed==100&&wireAcceleration==1);
        motion.step(sim,axes,5*LevelPeriod);
        assert(sim.q[0]==1528);
    }
    {
        Recovery events;
        events.data=r.data;events.teaching=true;events.begin(axes);
        auto eventCmd=[&](json req){events.command(req,"key",axes,events.teaching,&bus);};
        json release={{"event","release"},{"wait",60}},clamp={{"event","clamp"},{"wait",0}};
        auto pose=b;pose["wait"]=0;
        eventCmd({{"op","path"},{"name","mix"},{"rows",{pose,release,pose,clamp}}});
        eventCmd({{"op","deletePoint"},{"name","other"}});
        events.reset();events.data=json::parse(disk);
        eventCmd({{"op","mode"},{"mode","auto"},{"name","mix"}});
        events.begin(axes);
        std::vector<bool> actions;
        auto tick=[&](int n){events.step(bus,axes,n*LevelPeriod,[&](bool close,int speed,int acc){assert(speed==2400&&acc==254);actions.push_back(close);});};
        tick(1);assert(actions.empty()&&bus.q[1]==1500);
        tick(2);tick(3);tick(4);assert(actions.size()==1&&!actions.front());
        tick(5);tick(6);assert(actions.size()==2&&actions.back()&&!events.running());
        events.begin(axes);tick(7);tick(8);eventCmd({{"op","cancel"}});
        assert(!events.running()&&actions.size()==3&&!actions.back());
        bus.q[1]=1506;
    }
    {
        Recovery editor;Serial sim;
        editor.data=r.data;editor.teaching=true;editor.begin(axes);
        auto exec=[&](json req){editor.command(req,"key",axes,true,&sim);};
        auto custom=b;custom["ticks"]={1506,1500,1500,1500,1500};custom["wait"]=0;
        json delay={{"event","wait"},{"wait",100}};
        exec({{"op","path"},{"name","edited"},{"rows",{delay,custom,delay}}});
        assert(editor.data["points"]["p"]["empty"][0]==1500);
        exec({{"op","run"},{"name","edited"}});
        for(int n=1;n<=5;n++)editor.step(sim,axes,n*LevelPeriod);
        assert(sim.q[0]==1500&&editor.running());
        editor.step(sim,axes,6*LevelPeriod);assert(sim.q[0]==1506);
        editor.step(sim,axes,7*LevelPeriod);assert(editor.running());
        editor.step(sim,axes,12*LevelPeriod);assert(!editor.running());
        exec({{"op","run"},{"name","edited"}});editor.step(sim,axes,13*LevelPeriod);
        exec({{"op","cancel"}});assert(!editor.running());
        custom["ticks"][0]=9999;
        try{exec({{"op","path"},{"name","bad"},{"rows",{custom}}});assert(false);}catch(const std::exception&){}
    }
    reject({{"op","path"},{"name","invalid"},{"rows",json::array({json{{"event","bad"},{"wait",0}}})}});
    send({{"op","path"},{"name","run"},{"rows",{a,b}}});
    reject({{"op","deletePoint"},{"name","p"}});
    r.reset();r.data=json::parse(disk);
    send({{"op","mode"},{"mode","auto"},{"name","run"}});
    r.begin(axes);
    bus.actual.fill(1100);int reads=bus.reads;
    for(int i=1;i<=25;i++){
        r.step(bus,axes,i*LevelPeriod);
        if(i==5)assert(bus.q[1]==1506);
        if(i==6)assert(bus.q[1]==1500);
        if(!r.running())break;
    }
    assert(!r.running()&&bus.q[1]==1500&&bus.reads==reads);
    {
        Recovery semi;semi.data=r.data;semi.data["mode"]="semi";semi.data["auto"]="";
        assert(semi.semiPath()=="run");
        auto go=[&](std::string name){semi.command({{"op","recover"},{"name",name}},"key",axes,true,&bus);};
        auto denied=[&](std::string name){try{go(name);assert(false);}catch(const std::exception&){}};
        denied("run");semi.begin(axes);assert(!semi.running());
        denied("stale");go("run");assert(semi.running());denied("run");
        for(int n=1;n<25&&semi.running();n++)semi.step(bus,axes,n*LevelPeriod);
        assert(!semi.running()&&bus.q[1]==1500);
        semi.reset();semi.data["paths"]["other"]=semi.data["paths"]["run"];
        assert(semi.semiPath().empty());
        semi.command({{"op","mode"},{"mode","semi"},{"name","other"}},"key",axes,false,nullptr);
        semi.data=json::parse(disk);assert(semi.semiPath()=="other");
        semi.teaching=true;semi.begin(axes);denied("other");
        semi.reset();semi.begin(axes);go("other");assert(semi.running());
    }
    r.reset();send({{"op","mode"},{"mode","semi"}});r.begin(axes);
    assert(!r.running());
    send({{"op","goto"},{"row",a}});
    assert(r.running());send({{"op","cancel"}});assert(!r.running());
    auto immediate=a;immediate["wait"]=0;
    send({{"op","goto"},{"row",immediate}});
    bus.busy=true;r.step(bus,axes,LevelPeriod);assert(r.running()&&bus.q[1]==1500);
    bus.busy=false;r.step(bus,axes,2*LevelPeriod);
    assert(!r.running()&&bus.q[1]==1506&&bus.reads==reads);
    r.reset();send({{"op","mode"},{"mode","manual"}});r.begin(axes);
    auto q=bus.q;q[0]=1800;reject({{"op","forward"},{"ticks",q}});
    q[0]=1510;send({{"op","forward"},{"ticks",q}});
    r.step(bus,axes,LevelPeriod);assert(bus.q[0]==1506);
    r.step(bus,axes,300*Millisecond);assert(!r.running());
    send({{"op","cancel"}});reject({{"op","forward"},{"ticks",q}});
    {
        Recovery l;
        std::atomic<bool> ready{false};
        l.signal=&ready;l.teaching=true;l.begin(axes);
        Serial servo;
        const auto park=servo.q;
        l.command({{"op","empty"},{"name","home"}},"key",axes,true,&servo);
        l.command({{"op","park"},{"name","home"}},"key",axes,true,&servo);
        auto target=park;target[0]+=30;
        json clamp={{"event","clamp"},{"wait",20}};
        json move={{"point","home"},{"loaded",false},{"ticks",target},{"wait",40}};
        auto& path=l.data["paths"]["A"];
        auto denied=[](auto fn){try{fn();assert(false);}catch(const std::exception&){}};
        path=json::array({move});denied([&]{l.pickup("A",axes,servo);});
        path=json::array({clamp,move,json{{"event","release"},{"wait",0}}});
        denied([&]{l.pickup("A",axes,servo);});
        path=json::array({clamp,move});
        int opens=0,closes=0;
        auto run=[&]{
            for(int n=1;n<30&&l.running();n++)
                l.step(servo,axes,n*LevelPeriod,[&](bool close,int,int){assert(close);++closes;});
            assert(!l.running());
        };
        auto confirm=[&](std::string op){l.confirmLaunch({{"op",op},{"cycle",l.cycle}},[&]{++opens;});};
        auto fly=[&]{confirm("fly");};
        l.pickup("A",axes,servo);denied(fly);run();
        assert(l.phase=="waiting"&&!ready&&closes==1&&servo.q==target);
        denied(fly);confirm("positioned");assert(ready&&opens==0);
        denied([&]{l.confirmLaunch({{"op","fly"},{"cycle","stale"}},[]{});});
        fly();assert(!ready&&opens==1&&servo.q==target);denied(fly);run();
        assert(servo.q==park&&l.phase=="idle");
        l.pickup("A",axes,servo);run();confirm("positioned");l.cancel("stop");
        denied(fly);assert(!ready&&opens==1);
        l.pickup("A",axes,servo);run();confirm("positioned");
        denied([&]{l.confirmLaunch({{"op","fly"},{"cycle",l.cycle}},[]{throw std::runtime_error("serial");});});
        assert(!l.running()&&!ready&&servo.q==target);denied(fly);
        // Overview uses a separately measured target, never the three-step park.
        assert(!l.releaseReady("key",axes));
        denied([&]{l.pickup("A",axes,servo,true);});
        servo.actual[2]=3101;
        denied([&]{l.captureReleasePose("key",axes,servo);});
        servo.actual[2]=1640;
        denied([&]{l.captureReleasePose("other",axes,servo);});
        l.captureReleasePose("key",axes,servo);
        assert(l.releaseReady("key",axes)&&!l.releaseReady("other",axes));
        assert(l.data.at("park")=="home"&&l.data.at("paths").contains("A"));
        assert(json::parse(disk).at("release_pose")==servo.actual);
        l.pickup("A",axes,servo,true);run();
        assert(l.park==servo.actual&&l.park!=park&&l.overview);
        denied([&]{l.captureReleasePose("key",axes,servo);});
        auto open=[&](){++opens;return uint64_t(123);};
        denied([&]{l.releaseToPose({{"cycle","stale"}},axes,200,open);});
        l.data["release_pose"][0]=3101;
        denied([&]{l.releaseToPose({{"cycle",l.cycle}},axes,200,open);});
        l.data["release_pose"]=park;
        denied([&]{l.releaseToPose({{"cycle",l.cycle}},axes,200,open);});
        assert(opens==1);
        l.data["release_pose"]=servo.actual;
        l.releaseToPose({{"cycle",l.cycle}},axes,200,open);
        assert(l.due==123+200*Millisecond&&l.phase=="opening"&&opens==2);
        denied([&]{l.releaseToPose({{"cycle",l.cycle}},axes,200,open);});
        l.cancel("stop");assert(!l.overview&&!l.due&&l.phase=="idle"&&opens==2);
    }
    std::cout<<"recovery tests OK\n";
}
