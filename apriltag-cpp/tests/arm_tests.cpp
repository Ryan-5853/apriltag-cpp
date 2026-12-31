#include "arm_control.hpp"
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace apt;

static std::string hex(const std::vector<uint8_t>& bytes) {
    std::ostringstream out;
    for (auto b:bytes) out<<std::hex<<std::setfill('0')<<std::setw(2)<<int(b);
    return out.str();
}

static void require(bool accepted,const std::string& description) {
    if (!accepted) throw std::runtime_error(description);
}

static ArmPoint point(const json& value) {
    const auto array=value.get<std::array<double,3>>();
    return ArmPoint(array.data());
}

static void serialTest(const std::string& device,const std::string& config_path,const json& target) {
    const auto resolved=std::filesystem::canonical(device).string();
    require(resolved.rfind("/dev/pts/",0)==0,"Serial test requires a pseudo terminal");
    Config config(json{{"bind_cores",false},{"calibrated",true},{"arm",{{"serial_device",device}}}});
    ArmControl control(config,config_path);
    control.enable(true);
    auto wait=[&](auto ready){
        for (int i=0;i<200;++i) {
            const auto state=control.status();
            require(state.at("serial_error")=="",state.at("serial_error"));
            if (ready(state)) return state;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        throw std::runtime_error("Timed out waiting for arm worker");
    };
    const auto ready=wait([](const json& state){return state.at("serial_verified")==true;});
    const bool has_home=ready.at("home_available").get<bool>();
    int frames=0;
    if (has_home) {
        const auto parked=wait([](const json& state){return state.at("home_reached")==true;});
        require(parked.at("tx_frames")==++frames,"Enabling without a visual target must send one home command");
    }
    Result visual;
    visual.count=1;
    visual.tags[0].has_pose=true;
    visual.tags[0].approximate=false;
    visual.tags[0].translation=point(target);
    for (int i=1;i<=2;++i) {
        visual.meta.id=i;
        visual.meta.decoded_ns=nowNs();
        control.submit(visual,nowNs());
        ++frames;
        const auto state=wait([&](const json& s){return s.at("tx_frames")==frames&&!s.at("home_commanded").get<bool>();});
        std::cout<<"Frame "<<i<<" ready-to-UART "<<state.at("ready_to_write_ms")<<" ms\n";
    }
    if (has_home) {
        const auto parked=wait([](const json& state){return state.at("home_reached")==true;});
        require(parked.at("tx_frames")==++frames,"No new camera frames must cause one home command");
        visual.meta.id=3;
        visual.meta.decoded_ns=nowNs();
        control.submit(visual,nowNs());
        ++frames;
        wait([&](const json& state){return state.at("tx_frames")==frames&&!state.at("home_commanded").get<bool>();});
        visual.meta.id=4;
        visual.meta.decoded_ns=nowNs();
        visual.count=0;
        control.submit(visual,nowNs());
        const auto lost=wait([](const json& state){return state.at("home_reached")==true;});
        require(lost.at("tx_frames")==++frames,"Loss of a target must command home");
    }
    visual.meta.id=5;
    visual.count=1;
    visual.meta.decoded_ns=nowNs()-200000000;
    control.submit(visual,nowNs());
    const auto stale=wait([](const json& s){return s.value("frame_id",0)==5;});
    require(stale.at("tx_frames")==frames,"A stale result was transmitted");
    control.enable(false);
    visual.meta.id=6;
    visual.meta.decoded_ns=nowNs();
    control.submit(visual,nowNs());
    const auto stopped=wait([](const json& s){return s.value("frame_id",0)==6;});
    require(!stopped.at("enabled").get<bool>()&&stopped.at("tx_frames")==frames,"Disabled controller transmitted");
}

int main(int argc,char** argv) {
    try {
        const std::array<int,4> ticks{1000,1200,1300,1450};
        const std::array<int,2> fixed{2037,2529};
        // Byte-for-byte fixtures from the Windows STSBus implementation.
        require(hex(armGoals(ticks,{},300,50))==
            "fffffe248329070132e80300002c010232b00400002c010332140500002c010432aa0500002c013d",
            "Four-axis motion packet differs from Windows");
        require(hex(armGoals(ticks,fixed,300,50))==
            "fffffe348329070132e80300002c010232b00400002c010332140500002c010432aa0500002c010532f50700002c010632e10900002c017e"
            "fffffe108328010101020103010401050106012a","Initial goals and torque packet differ from Windows");
        require(hex(armGripperGoal(2529,true))==
            "ffff060a0329fee1090000600972",
            "Grasp must send a unicast position write to ID 6 with the maximum motion profile");
        require(hex(armGripperGoal(2620,false))==
            "ffff060a0329fe3c0a0000600916",
            "Release must send a unicast position write to ID 6 with the maximum motion profile");
        require(hex(armGoals(ticks,fixed,300,50,false))==
            "fffffe2c8329070132e80300002c010232b00400002c010332140500002c010432aa0500002c010532f50700002c01d5"
            "fffffe0e8328010101020103010401050133",
            "First tracking frame after grasp must omit ID 6");
        const ArmLevelModel level{{1,1},{1000,3000},2000,.09,1.};
        const std::array<int,2> wrist_limits{1500,2500};
        ArmPose current{1023,1000,3000,2000,2037};
        const ArmPose goal{1100,1120,3080,2000,2037};
        const auto correction=armLevelStep(level,{1023,1000,3000,2050,2037},goal,wrist_limits,24);
        require(correction==ArmPose{1023,1000,3000,2026,2037},
                "A tilted starting pose must first correct its wrist in small steps");
        require(armLevelStep(level,{1023,1000,3000,2000,2000},goal,wrist_limits,24)==ArmPose{1023,1000,3000,2000,2024},
                "Wrist rotation must return to the calibrated position before reaching");
        for (int i=0;i<30;++i) {
            const auto waypoint=armLevelStep(level,current,goal,wrist_limits,20);
            require(waypoint.has_value(),"A level waypoint could not be generated");
            require(level.errorTicks(*waypoint)==0,"A waypoint is off the calibrated pitch constraint");
            for (size_t axis=0;axis<current.size();++axis)
                require(std::abs((*waypoint)[axis]-current[axis])<=20,"A waypoint exceeds the joint step bound");
            if (*waypoint==current) break;
            current=*waypoint;
        }
        require(current==ArmPose{1100,1120,3080,1800,2037},"The level waypoints did not reach the corrected goal");
        require(!armLevelStep(level,current,{1100,1600,3150,2000,2037},wrist_limits,20),
                "A pose that requires an out-of-range wrist position was accepted");
        const ArmLevelModel board_level{{1,1},{1034,3057},2007,.112,1.43};
        const ArmPose resting{1029,1042,3060,2005,2037},home{1023,1034,3057,2007,2037};
        const auto wrist_command=armLevelStep(board_level,resting,home,{1019,2961},20);
        require(wrist_command==ArmPose{1029,1042,3060,1996,2037},
                "The initial commanded correction must handle the measured nine-tick offset");
        const auto extension=armLevelStep(board_level,*wrist_command,{1080,1200,2900,2007,2037},{1019,2961},20);
        require(extension&&(*extension)[1]!=resting[1]&&board_level.errorTicks(*extension)==0,
                "The previous command must advance tracking despite the measured resting wrist offset");
        auto lifted=board_level;
        lifted.wrist_zero-=30;
        auto pose=home;
        for(int i=0;i<20;i++){
            const auto step=armLevelStep(lifted,pose,{1080,1200,2900,2007,2037},{1019,2961},20);
            require(step && std::abs((*step)[3]-pose[3])<=20,"Grasp wrist step exceeded");
            pose=*step;
        }
        require(pose==ArmPose{1080,1200,2900,1968,2037},"Grasp lift did not converge");
        for(int i=0;i<20;i++) pose=armLevelStep(board_level,pose,home,{1019,2961},20).value();
        require(pose==home,"Grasp lift leaked into return");
        if (argc==2) {
            const auto data=json::parse(readFile(argv[1]));
            ArmLookup table(data);
            const auto center=point(data.at("center"));
            cv::Matx33d rotation;
            for(int i=0;i<3;++i) for(int j=0;j<3;++j) rotation(i,j)=data.at("rotation").at(i).at(j);
            const auto expected=center+rotation.t()*ArmPoint(100.,0.,0.);
            for(double sign:{-1.,1.}) {
                const auto tag=center+rotation.t()*ArmPoint(0.,sign*150.,sign*32.);
                const auto result=table.query(tag,{},{},ArmPoint(50.,sign*90.,sign*32.));
                require(result.target_camera && cv::norm(*result.target_camera-expected)<1e-6,"Inverse aircraft offset");
            }
            const auto same=table.query(center,{},{},ArmPoint(0.,0.,0.));
            require(same.target_camera && cv::norm(*same.target_camera-center)<1e-9,"Zero offset");
            require(!table.query(center,{},{},ArmPoint(50.,0.,0.)).target_camera,"Below minimum radius");
            // Vary height on a tilted camera and check the inverse in aligned axes.
            for (double angle:{-90.,-2.,0.,2.,90.}) {
                const double a=angle*CV_PI/180.;
                for (double z:{-150.,0.,120.,220.,320.}) {
                    const auto tag=center+rotation.t()*ArmPoint(350.*std::cos(a),350.*std::sin(a),z);
                    const auto result=table.query(tag,{},{},ArmPoint(130.,angle,-60.));
                    const auto desired=center+rotation.t()*ArmPoint(220.,0.,z+60.);
                    require(result.target_camera && cv::norm(*result.target_camera-desired)<1e-6,
                            "XY radial distance, yaw or independent Z failed");
                }
            }
            for (double x:{0.,50.,129.}) {
                const auto high=center+rotation.t()*ArmPoint(x,0.,800.);
                require(!table.query(high,{},{},ArmPoint(130.,2.,-60.)).target_camera,
                        "Height must not make a short XY radius valid");
            }
            const auto atLimit=center+rotation.t()*ArmPoint(130.,0.,300.);
            const auto atAxis=table.query(atLimit,{},{},ArmPoint(130.,2.,60.));
            require(atAxis.target_camera && cv::norm(*atAxis.target_camera-center-rotation.t()*ArmPoint(0.,0.,240.))<1e-6,
                    "XY equality or positive Z failed");
            const auto zOnly=table.query(center,{},{},ArmPoint(0.,22.,-60.));
            require(zOnly.target_camera && cv::norm(*zOnly.target_camera-center-rotation.t()*ArmPoint(0.,0.,60.))<1e-6,
                    "Zero horizontal radius with no extension");
            std::cout<<"XY, yaw and independent Z tests passed\n";
            std::cout<<"Aircraft offset tests passed\n";
        }
        if (argc==5&&std::string(argv[1])=="--pty")
            serialTest(argv[2],argv[3],json::parse(argv[4]));
        if (argc==3) {
            ArmLookup table(json::parse(readFile(argv[1])));
            const auto cases=json::parse(readFile(argv[2]));
            int inside=0,count=0,mismatches=0;
            std::vector<double> accepted,rejected;
            for (const auto& item:cases) {
                ++count;
                const auto seed=item.at("seed").is_null()?std::nullopt:std::optional<ArmPoint>(point(item.at("seed")));
                const auto start=nowNs();
                const auto result=table.query(point(item.at("point")),item.at("yaw").get<int>(),seed);
                const auto measured=(nowNs()-start)/1e6;
                const auto got=result.ticks?json(*result.ticks):json(nullptr);
                if (got!=item.at("ticks")) {
                    ++mismatches;
                    std::cerr<<"Case "<<count<<": expected "<<item.at("ticks")<<" received "<<got<<'\n';
                }
                if (result.ticks) {++inside;accepted.push_back(measured);}
                else rejected.push_back(measured);
            }
            auto median=[](auto& samples){
                if (samples.empty()) return 0.;
                std::sort(samples.begin(),samples.end());
                return samples[samples.size()/2];
            };
            const auto slice=table.slice(24);
            require(slice.at("mask").get<std::string>().find('1')!=std::string::npos,"Workspace midpoint slice is empty");
            std::cout<<"Compared "<<count<<" native lookups to Windows, "<<inside<<" reachable and "
                     <<mismatches<<" mismatches. Lookup median "<<median(accepted)<<" ms reachable / "
                     <<median(rejected)<<" ms rejected.\n";
            require(mismatches==0,"Native result differs from Windows reference");
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
