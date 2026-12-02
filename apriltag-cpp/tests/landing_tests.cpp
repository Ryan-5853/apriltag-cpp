#include "landing.hpp"
#include "common.hpp"
#include <cmath>
#include <deque>
#include <fcntl.h>
#include <pty.h>
#include <unistd.h>
#include <iostream>

using namespace apt;
static void check(bool v,const char* text){if(!v)throw std::runtime_error(text);}
static std::vector<uint8_t> unhex(const std::string& s){std::vector<uint8_t> b;for(size_t i=0;i<s.size();i+=2)b.push_back(std::stoul(s.substr(i,2),nullptr,16));return b;}
static void near(const V3& a,const V3& b){for(int i=0;i<3;++i)check(std::abs(a[i]-b[i])<1e-8,"Coordinate transform incorrect");}
static void testAdaptiveHover(double actual_hover){
    auto cfg=landingDefaults();
    cfg["hover_thrust"]=.35;
    cfg["target_pad_mm"]={0,0,700};
    cfg["velocity_kp"]={2,2,3};
    AttitudeController controller;
    constexpr double dt=.02;
    double z=.7,v=0,acceleration=0,last_thrust=.35;
    double min_height=z,max_height=z;
    std::deque<double> heights(4,z);
    for(int i=0;i<1500;++i){
        const double measured=heights.front()*1000+.8*std::sin(i*.37);
        heights.pop_front();heights.push_back(z);
        auto setpoint=controller.step(cfg,{0,0,measured},dt,true,1.);
        check(std::abs(setpoint.thrust-last_thrust)<=cfg["thrust_slew_per_s"].get<double>()*dt+1e-9,"Adaptive thrust slew exceeded");
        last_thrust=setpoint.thrust;
        const double desired=9.80665*(setpoint.thrust/actual_hover-1.);
        acceleration+=dt/(.07+dt)*(desired-acceleration);
        v+=acceleration*dt;z+=v*dt;
        min_height=std::min(min_height,z);
        max_height=std::max(max_height,z);
    }
    std::cout<<"hover plant "<<actual_hover<<" learned "<<controller.hoverThrust()<<" height range "
             <<min_height<<" to "<<max_height<<" m, final "<<z<<" m\n";
    check(std::abs(controller.hoverThrust()-actual_hover)<.002,"Wrong learned hover thrust");
    check(std::abs(z-.7)<.02,"Adaptive height hold did not converge");
    const double learned=controller.hoverThrust();
    for(int i=0;i<100;++i)controller.step(cfg,{0,0,700.+i*3},dt,true,0);
    check(!controller.observingHover()&&controller.hoverThrust()==learned,"Manual flight altered hover thrust");
    controller.rebaseMeasurement({0,0,500});
    for(int i=0;i<20;++i)controller.step(cfg,{0,0,500.+i},dt,true,1.);
    controller.pauseHoverObservation();
    controller.rebaseMeasurement({0,0,900});
    for(int i=0;i<20;++i)controller.step(cfg,{0,0,900.-i},dt,true,1.);
    check(controller.hoverThrust()==learned,"Observer bridged a vision outage");
    controller.reset();
    controller.step(cfg,{0,0,700},dt,true);
    check(controller.hoverThrust()==.35,"New session did not use configured seed");
}
int main(){try{
    testAdaptiveHover(.31);
    testAdaptiveHover(.39);
    auto j=landingDefaults();validateLanding(j);
    auto highbaud=j;highbaud["serial_baud"]=3000000;validateLanding(highbaud);
    near(cameraToPad(j,{50,-20,300}),{50,-20,300});
    j["camera_rpy_deg"]={0,0,90};j["camera_origin_pad_mm"]={10,20,30};near(cameraToPad(j,{100,0,300}),{10,120,330});
    j["camera_rpy_deg"]={180,0,0};near(cameraToPad(j,{0,20,300}),{10,0,-270});
    j=landingDefaults();near(padToNed(j,{1,2,3}),{1,-2,-3});j["pad_x_heading_deg"]=90;near(padToNed(j,{1,2,3}),{2,1,-3});
    for(const auto& patch:std::vector<LandingJson>{{{"max_age_ms",0}},{{"kp",{-1,1,1}}},{{"camera_rpy_deg",{0,0}}},{{"target_pad_mm",{0,0,900}}},{{"serial_device","/tmp/anything"}},{{"stable_frames",1.5}},{{"unknown",true}},{{"serial_baud",9600}},{{"thrust_min",.6}},{{"hover_thrust",1.0}},{{"max_tilt_deg",90}},{{"velocity_kp",{-1,0,0}}},{{"thrust_slew_per_s",0}}}){
        auto bad=landingDefaults();bad.update(patch);bool rejected=false;try{validateLanding(bad);}catch(...){rejected=true;}check(rejected,"Invalid control configuration accepted");}
    j=landingDefaults();PositionPid pid;auto v=pid.step(j,{100,-100,200},.05);check(v[0]<0&&v[1]>0&&v[2]>0,"PID feedback sign incorrect");
    for(int i=0;i<100;++i){v=pid.step(j,{10000,-10000,-10000},.05);check(std::hypot(v[0],v[1])<=.150001&&std::abs(v[2])<=.100001,"Speed limit violated");}
    pid.reset();v=pid.step(j,{100000,100000,100000},.05);check(std::sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2])<=.015001,"Acceleration limit violated");
    const auto& tracked=pid.tracking();
    for(int i=0;i<3;++i)check(tracked.raw[i]==tracked.p[i]+tracked.i[i]+tracked.d[i],"Position tracking terms do not match raw command");
    check(std::hypot(tracked.limited[0],tracked.limited[1])<=.150001&&std::abs(tracked.limited[2])<=.100001,"Position tracking omitted velocity clamp");
    pid.reset();near(pid.step(j,{1,1,300},.05),{0,0,0});near(pid.step(j,{0,0,300},0),{0,0,0});
    // Fixtures produced independently by pymavlink 2.4.50, common dialect.
    auto hb=unhex("fd09000000010100000000000000020c000403b6bd");
    auto hb1=unhex("fe090001010000000000020c0004032c7e");
    auto expected=unhex("fd27000007f5bf520000d20400000000803f0000000000000000000000000000000000000000000000000000003f010107da65");
    AttitudeSetpoint level;level.thrust=.5;
    check(mavAttitude(j,7,1234,level)==expected,"SET_ATTITUDE_TARGET wire bytes differ from pymavlink");
    check(mavCaptureBeep(j,7)==unhex("fd0d000007f5bf02010001014d46543132304c384f35436ed1"),
        "PLAY_TUNE wire bytes differ from pymavlink");
    check(mavRequestOffboard(j,7)==unhex("fd20000007f5bf4c00000000803f0000c0400000000000000000000000000000000000000000b00001010ac5"),
        "COMMAND_LONG wire bytes differ from pymavlink");
    auto neutral=accelerationToAttitude(j,{0,0,0});check(neutral.q[0]==1&&neutral.thrust==.5,"Hover attitude/thrust incorrect");
    check(accelerationToAttitude(j,{0,0,100}).thrust==.8,"Thrust saturation incorrect");
    AttitudeController estimator;
    for(int i=0;i<40;++i){auto warm=estimator.step(j,{double(i)*10,0,300},.05,false);check(warm.q[0]==1&&warm.thrust==.5,"Warmup must send level attitude and hover thrust");}
    check(std::abs(estimator.velocity_measured[0]-.2)<.001,"Board visual velocity estimator incorrect");
    auto migrated=Config(json{{"landing",{{"velocity_estimate_confirmed",true}}}}).j.at("landing");
    check(!migrated.contains("velocity_estimate_confirmed")&&!migrated["attitude_control_confirmed"].get<bool>()&&!migrated["thrust_model_confirmed"].get<bool>(),"Velocity prototype migration bypasses new preflight");
    const auto capture_migrated=Config(json{{"landing",{{"max_speed_xy_m_s",.23},{"max_speed_z_m_s",.14},
        {"capture_max_speed_z_m_s",.17}}}}).j.at("landing");
    check(capture_migrated["capture_max_speed_xy_m_s"]==.23&&capture_migrated["capture_max_speed_z_m_s"]==.17
        &&capture_migrated["max_speed_z_m_s"]==.14,"Capture speed migration lost or coupled a configured value");
    auto bad_capture=j;bad_capture["capture_edge_margin_percent"]=50;
    bool rejected_capture=false;
    try{validateLanding(bad_capture);}catch(const std::runtime_error&){rejected_capture=true;}
    check(rejected_capture,"Capture accepted an edge margin with no usable image area");
    check(accelerationToAttitude(j,{1,0,0}).rpy_deg[1]<0,"North acceleration pitch sign incorrect");
    check(accelerationToAttitude(j,{0,1,0}).rpy_deg[0]<0,"Pad +Y maps west: roll sign incorrect");
    check(accelerationToAttitude(j,{0,0,1}).thrust>.5&&accelerationToAttitude(j,{0,0,-1}).thrust<.5,"Vertical thrust sign incorrect");
    auto tilt=accelerationToAttitude(j,{100,100,0});double w=tilt.q[0],x=tilt.q[1],y=tilt.q[2],z=tilt.q[3];
    check(std::abs(w*w+x*x+y*y+z*z-1)<1e-10&&std::acos(1-2*(x*x+y*y))*180/3.141592653589793<=12.00001&&tilt.saturated,"Quaternion norm or tilt limit incorrect");
    auto badQuaternion=level;badQuaternion.q={0,0,0,0};bool badRejected=false;try{mavAttitude(j,0,0,badQuaternion);}catch(...){badRejected=true;}check(badRejected,"Invalid attitude quaternion transmitted");
    for(int heading:{0,90}){
        auto model=j;model["yaw_target_deg"]=heading;model["pad_x_heading_deg"]=heading;
        AttitudeController cascade;V3 position{100,-80,220},velocity{};
        for(int i=0;i<40;++i)cascade.step(model,position,.05,false);
        for(int i=0;i<400;++i){
            auto target=cascade.step(model,position,.05,true);auto q=target.q;
            V3 bodyZ{2*(q[1]*q[3]+q[0]*q[2]),2*(q[2]*q[3]-q[0]*q[1]),1-2*(q[1]*q[1]+q[2]*q[2])};
            double force=9.80665*target.thrust/model["hover_thrust"].get<double>();
            V3 ned{-force*bodyZ[0],-force*bodyZ[1],9.80665-force*bodyZ[2]};auto pad=padToNed(model,ned);
            for(int k=0;k<3;++k){velocity[k]+=pad[k]*.05;position[k]+=velocity[k]*.05*1000;}
            check(target.thrust>=.1&&target.thrust<=.8,"Thrust clamp violated");
        }
        check(std::hypot(position[0],position[1])<7&&std::abs(position[2]-300)<7,"Ideal cascaded attitude/thrust plant failed to converge");
    }
    HeartbeatParser parser;check(!parser.feed(hb.data(),5,1,1),"Fragmented heartbeat accepted early");check(parser.feed(hb.data()+5,hb.size()-5,1,1),"MAVLink2 heartbeat not parsed");
    const auto attitude=unhex("fd1000000001011e0000d2040000cdcc4c3d0ad7a3bc9a99993fe853");
    parser.feed(attitude.data(),attitude.size(),1,1);check(parser.attitudeSequence()==1&&std::abs(parser.attitudeRad()[2]-1.2)<1e-6,"Truncated MAVLink2 ATTITUDE yaw not decoded");
    check(parser.bodyRatesValid(),"Zero-truncated body rates were invalid");near(parser.bodyRatesRadS(),{0.,0.,0.});
    auto corruptAttitude=attitude;corruptAttitude.back()^=1;parser.feed(corruptAttitude.data(),corruptAttitude.size(),1,1);check(parser.attitudeSequence()==1,"Corrupt ATTITUDE accepted");
    parser.feed(attitude.data(),attitude.size(),2,1);check(parser.attitudeSequence()==1,"Wrong vehicle ATTITUDE accepted");
    const auto zeroYaw=unhex("fd0c00000001011e0000d2040000cdcc4c3d0ad7a3bc5fd5");parser.feed(zeroYaw.data(),zeroYaw.size(),1,1);check(parser.attitudeSequence()==2&&parser.attitudeRad()[2]==0,"Zero-truncated yaw not padded correctly");
    const auto movingAttitude=unhex("fd1c00000001011e0000d2040000cdcccc3d0ad7a3bc9a99993f0000803e000000bf0000e03fd7d9");
    parser.feed(movingAttitude.data(),movingAttitude.size(),1,1);
    check(parser.attitudeSequence()==3&&parser.bodyRatesValid(),"ATTITUDE with nonzero body rates was not decoded");
    near(parser.bodyRatesRadS(),{.25,-.5,1.75});
    check(parser.feed(hb1.data(),hb1.size(),1,1),"MAVLink1 heartbeat not parsed");
    const auto offboard=unhex("fd09000000010100000000000600020c810403d291");
    const auto disarmedOffboard=unhex("fd09000000010100000000000600020c010403bcbc");
    const auto manual=unhex("fd09000000010100000000000100020c010403b220");
    const auto rtl=unhex("fd09000000010100000000000405020c8104031e6a");
    const auto armedPosition=unhex("fd09000000010100000000000300020c810403b306");
    const auto stabilized=unhex("fd09000000010100000000000700020c8104036d10");
    const auto onGround=unhex("fd020000000101f50000000116e9");
    const auto inAir=unhex("fd020000000101f5000000027ec3");
    check(parser.feed(armedPosition.data(),armedPosition.size(),1,1)&&parser.canCapture(),
        "Armed position control did not permit automatic capture");
    for(const auto& packet:{offboard,unhex("fe090001010000000600020c8104034852")}){
        check(parser.feed(packet.data(),packet.size(),1,1)&&parser.armedOffboard(),"Armed Offboard heartbeat not recognized");
        check(parser.feed(hb.data(),hb.size(),1,1)&&!parser.armedOffboard(),"Manual heartbeat did not clear Offboard");
    }
    for(const auto& packet:{disarmedOffboard,unhex("fd09000000010100000000000700020c8104036d10")}){
        check(parser.feed(packet.data(),packet.size(),1,1)&&!parser.armedOffboard(),"Ineligible mode allowed hover learning");
    }
    check(parser.feed(disarmedOffboard.data(),disarmedOffboard.size(),1,1)&&parser.offboard()&&!parser.armed()
        &&std::string(parser.flightMode())=="OFFBOARD","Disarmed Offboard did not report flight mode");
    check(!parser.feed(manual.data(),manual.size(),2,1)&&parser.offboard(),"Other vehicle changed tracked mode");
    check(parser.feed(manual.data(),manual.size(),1,1)&&!parser.offboard()
        &&std::string(parser.flightMode())=="MANUAL","Manual mode did not clear Offboard");
    check(parser.feed(rtl.data(),rtl.size(),1,1)&&parser.armed()&&!parser.offboard()
        &&!parser.canCapture()&&std::string(parser.flightMode())=="AUTO.RTL","PX4 RTL was not decoded or allowed automatic capture");
    check(parser.feed(hb.data(),hb.size(),1,1)&&parser.flightMode()==nullptr,"Heartbeat without custom mode reported a mode");
    check(!parser.feed(hb.data(),hb.size(),2,1),"Wrong vehicle heartbeat accepted");
    auto corrupt=hb;corrupt.back()^=1;check(!parser.feed(corrupt.data(),corrupt.size(),1,1),"Corrupt heartbeat accepted");check(parser.feed(hb.data(),hb.size(),1,1),"Parser failed to recover");
    int master,slave;char name[128];check(openpty(&master,&slave,name,nullptr,nullptr)==0,"openpty failed");close(slave);fcntl(master,F_SETFL,O_NONBLOCK);
    j["serial_enabled"]=true;j["serial_device"]=name;j["serial_baud"]=3000000;j["extrinsics_confirmed"]=true;j["ned_alignment_confirmed"]=true;j["attitude_control_confirmed"]=true;j["thrust_model_confirmed"]=true;j["warmup_s"]=1.;j["heartbeat_timeout_s"]=.5;
    Config config({{"calibrated",true},{"bind_cores",false},{"landing",j}});LandingControl control(config.j);
    uint64_t frame=0;
    auto observe=[&](V3 position){LandingObservation o;o.valid=true;o.frame=++frame;o.stamp=nowNs();o.tag_mm=o.cg_mm=position;control.observe(o);};
    auto beat=[&]{check(write(master,hb.data(),hb.size())==ssize_t(hb.size()),"PTY heartbeat write failed");};
    std::vector<uint8_t> wire;int attitudeFrames=0;
    std::vector<uint8_t> setpoint;
    auto drain=[&](bool verifyHeld=false){uint8_t b[4096];ssize_t n;
        while((n=read(master,b,sizeof(b)))>0)wire.insert(wire.end(),b,b+n);
        while(wire.size()>=12){check(wire[0]==0xfd,"Invalid outgoing MAVLink framing");size_t length=wire[1]+12;if(wire.size()<length)break;
            check(wire[7]==0||wire[7]==82,"Unexpected outgoing message: velocity output not allowed");
            if(wire[7]==82){
                check(wire[1]==39&&wire[10+38]==7,"Incorrect outgoing attitude type mask");
                std::vector<uint8_t> payload(wire.begin()+14,wire.begin()+46); // Exclude the transmit timestamp.
                if(verifyHeld)check(payload==setpoint,"Attitude or thrust changed during visual hold");
                setpoint=std::move(payload);++attitudeFrames;
            }
            wire.erase(wire.begin(),wire.begin()+length);}
    };
    const V3 trackingPosition{30,-20,320};
    auto advance=[&](int count,bool heart){for(int i=0;i<count;++i){
        observe(trackingPosition);if(heart&&i%3==0)beat();drain();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));}};
    LandingObservation missing;missing.frame=++frame;missing.stamp=nowNs();missing.reason="test lost target";
    control.observe(missing);
    auto waitFor=[&](auto predicate){for(int i=0;i<40&&!predicate();++i)std::this_thread::sleep_for(std::chrono::milliseconds(5));return predicate();};
    check(write(master,disarmedOffboard.data(),disarmedOffboard.size())==ssize_t(disarmedOffboard.size()),"PTY heartbeat write failed");
    check(waitFor([&]{return control.status()["px4_offboard"]==true;}),"Flight mode was not observable with control disabled");
    auto offboardStatus=control.status();
    check(offboardStatus["px4_flight_mode"]=="OFFBOARD"&&offboardStatus["px4_armed"]==false
        &&offboardStatus["enabled"]==false,"Board control state was confused with PX4 mode");
    beat();
    check(waitFor([&]{return control.status()["px4_heartbeat_valid"].get<bool>();}),"PTY heartbeat was not received");
    control.enable(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(75));
    drain();
    auto waiting=control.status();
    check(waiting["enabled"]&&!waiting["active"].get<bool>()&&!waiting["holding"].get<bool>()&&attitudeFrames==0,"Control sent an attitude setpoint before the first target");
    observe(trackingPosition);
    check(waitFor([&]{drain();return attitudeFrames>0;}),"First valid frame did not start MAVLink output immediately");
    check(control.status()["active"],"First valid frame did not activate control");
    advance(27,true);
    check(control.status()["message_id"]==82&&control.status()["type_mask"]==7,"Control still outputs velocity setpoints");
    check(attitudeFrames>=20,"PTY did not receive sustained SET_ATTITUDE_TARGET frames");
    control.observe(missing);
    std::this_thread::sleep_for(std::chrono::milliseconds(75));
    drain();
    const auto held=control.status();
    check(held["enabled"]&&held["active"]&&held["holding"]&&!held["valid"].get<bool>(),"Target loss did not enter hold");
    const int sentBeforeHold=attitudeFrames;
    for(int i=0;i<12;++i){beat();std::this_thread::sleep_for(std::chrono::milliseconds(100));drain(true);}
    auto current=control.status();
    check(attitudeFrames>sentBeforeHold+10,"PTY did not receive sustained held MAVLink frames");
    check(current["attitude_quaternion_wxyz"]==held["attitude_quaternion_wxyz"]&&current["thrust"]==held["thrust"],"Control state changed the held setpoint");
    advance(3,true);
    current=control.status();
    check(current["enabled"]&&current["active"]&&!current["holding"].get<bool>(),"Vision did not automatically resume after a long gap");
    beat();
    std::this_thread::sleep_for(std::chrono::milliseconds(240));
    current=control.status();
    check(current["enabled"]&&current["holding"]&&!current["valid"].get<bool>(),"Camera stall did not enter hold");
    std::this_thread::sleep_for(std::chrono::milliseconds(360));
    auto timeout=control.status();
    check(!timeout["enabled"].get<bool>(),"Heartbeat loss during hold did not halt control");
    check(timeout["px4_flight_mode"].is_null()&&timeout["px4_offboard"].is_null()&&timeout["px4_armed"].is_null(),
        "Expired heartbeat still reported a flight mode or armed state");
    advance(3,true);
    check(!control.status()["enabled"].get<bool>(),"Control automatically restarted after link fault");
    control.enable(true);advance(2,true);
    observe({300,0,300});
    std::this_thread::sleep_for(std::chrono::milliseconds(70));
    check(!control.status()["enabled"].get<bool>(),"Position jump did not halt control");
    advance(3,true);control.enable(true);advance(2,true);
    LandingObservation outside;outside.fault=true;outside.reason="test workspace fault";control.observe(outside);
    check(!control.status()["enabled"].get<bool>(),"Workspace fault did not halt control");
    control.observe(missing);control.enable(true);
    control.enable(false);
    check(!control.status()["enabled"].get<bool>()&&!control.status()["holding"].get<bool>(),"User stop did not clear hold");
    close(master);
    {
        int vm,vs;char vn[128];check(openpty(&vm,&vs,vn,nullptr,nullptr)==0,"visual yaw openpty failed");close(vs);fcntl(vm,F_SETFL,O_NONBLOCK);
        auto visual=j;visual["serial_device"]=vn;visual["yaw_reference"]="visual_hold";visual["ned_alignment_confirmed"]=false;visual["attitude_timeout_s"]=.1;visual["control_hz"]=50;
        Config vc({{"calibrated",true},{"bind_cores",false},{"landing",visual}});LandingControl hold(vc.j);uint64_t vf=0;
        auto advanceVisual=[&](int n,bool tele,bool seen=true,bool in_offboard=false){for(int i=0;i<n;++i){LandingObservation o;o.valid=seen;o.frame=++vf;o.stamp=nowNs();o.tag_mm=o.cg_mm={0,0,300};o.visual_attitude_valid=seen;o.visual_rpy_deg={0,0,-90};hold.observe(o);
            const auto& beat_packet=in_offboard?offboard:hb;
            check(write(vm,beat_packet.data(),beat_packet.size())==ssize_t(beat_packet.size()),"PTY heartbeat write failed");if(tele)check(write(vm,movingAttitude.data(),movingAttitude.size())==ssize_t(movingAttitude.size()),"PTY ATTITUDE write failed");
            uint8_t drain[4096];while(read(vm,drain,sizeof(drain))>0){}std::this_thread::sleep_for(std::chrono::milliseconds(20));}};
        advanceVisual(4,true,false);hold.enable(true);
        check(hold.status()["visual_yaw_target_deg"].is_null(),"Visual yaw was captured before receiving a target");
        advanceVisual(3,true);auto state=hold.status();
        check(state["active"],"Visual hold did not activate on capture");check(std::abs(state["attitude_rpy_deg"][2].get<double>()-1.2*180/3.141592653589793)<1e-4,"Visual heading was sent without PX4 yaw alignment");
        check(state["visual_yaw_target_deg"]==-90.,"Visual yaw target was not captured from the first usable target");
        check(std::abs(state["px4_attitude_rpy_deg"][0].get<double>()-.1*180/3.141592653589793)<1e-5,"Measured PX4 roll was not exported");
        check(std::abs(state["px4_body_rates_deg_s"][2].get<double>()-1.75*180/3.141592653589793)<1e-5,"Measured PX4 body rate was not exported");
        check(state["tracking"]["velocity_pid_m_s2"]["raw"].is_array(),"Active velocity diagnostics were not exported");
        check(!state["hover_thrust_observing"].get<bool>(),"Manual flight started hover observation");
        advanceVisual(5,true,true,true);check(hold.status()["hover_thrust_observing"],"Offboard telemetry did not start hover observation");
        check(hold.status()["post_capture_state"]=="idle","Manual Offboard started the automatic post-capture flow");
        advanceVisual(3,true,false,true);auto lost=hold.status();check(!lost["hover_thrust_observing"].get<bool>(),"Lost tag kept hover observer active");
        check(!lost.contains("tracking")&&lost["px4_attitude_rpy_deg"].is_array(),"Vision loss hid valid PX4 attitude or kept stale PID terms");
        advanceVisual(9,false);auto stale=hold.status();check(!stale["enabled"].get<bool>(),"Missing PX4 attitude did not halt visual control");
        check(stale["px4_attitude_rpy_deg"].is_null()&&stale["px4_body_rates_deg_s"].is_null(),"Stale PX4 telemetry was exported as valid");close(vm);
    }
    {
        int cm,cs;char cn[128];check(openpty(&cm,&cs,cn,nullptr,nullptr)==0,"capture openpty failed");
        close(cs);fcntl(cm,F_SETFL,O_NONBLOCK);
        auto capture_cfg=j;capture_cfg["serial_device"]=cn;capture_cfg["control_hz"]=50;
        capture_cfg["capture_stable_s"]=.75;
        capture_cfg["yaw_reference"]="visual_hold";
        capture_cfg["post_capture_yaw_enabled"]=true;
        Config cc({{"calibrated",true},{"bind_cores",false},{"landing",capture_cfg}});LandingControl capture(cc.j);
        uint64_t cf=0;
        int beeps=0,requests=0;
        std::vector<uint8_t> capture_wire;
        auto drainCapture=[&]{
            uint8_t buffer[4096];ssize_t n;
            while((n=read(cm,buffer,sizeof(buffer)))>0)capture_wire.insert(capture_wire.end(),buffer,buffer+n);
            while(capture_wire.size()>=12){
                check(capture_wire[0]==0xfd,"Invalid capture MAVLink framing");
                const size_t length=capture_wire[1]+12;
                if(capture_wire.size()<length)break;
                const unsigned id=capture_wire[7]|(capture_wire[8]<<8)|(capture_wire[9]<<16);
                if(id==258)++beeps;
                if(id==76){check(beeps>0,"Offboard request preceded its beep");++requests;}
                capture_wire.erase(capture_wire.begin(),capture_wire.begin()+length);
            }
        };
        double measured_height_mm=550.;
        auto sampleCapture=[&](const std::vector<uint8_t>& heartbeat,bool seen,bool interior,double x=0.,bool airborne=true){
            check(write(cm,heartbeat.data(),heartbeat.size())==ssize_t(heartbeat.size()),"Capture heartbeat write failed");
            const auto& landed=airborne?inAir:onGround;
            check(write(cm,landed.data(),landed.size())==ssize_t(landed.size()),"Capture landed state write failed");
            check(write(cm,movingAttitude.data(),movingAttitude.size())==ssize_t(movingAttitude.size()),"Capture ATTITUDE write failed");
            LandingObservation o;o.valid=seen;o.inside_capture_area=interior;o.frame=++cf;o.stamp=nowNs();
            o.tag_mm=o.cg_mm={x,0,measured_height_mm};o.visual_attitude_valid=seen;o.visual_rpy_deg={0,0,-90};
            capture.observe(o);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            drainCapture();
        };
        sampleCapture(armedPosition,true,true);
        check(waitFor([&]{return capture.status()["px4_armed"]==true;}),"Armed capture heartbeat unavailable");
        for(int i=0;i<29;++i)sampleCapture(armedPosition,true,true);
        check(beeps==0&&requests==0,"Capture triggered with the control stream disabled");
        capture.enable(true);
        for(int i=0;i<55;++i)sampleCapture(armedPosition,true,true);
        check(beeps==0&&requests==0&&capture.status()["capture_state"]=="flight_untracked",
            "Controller startup in an already armed flight permitted capture");
        sampleCapture(hb,false,false,0.,false);
        check(waitFor([&]{return capture.status()["px4_armed"]==false;}),"Capture did not receive disarmed heartbeat");
        for(int i=0;i<30;++i)sampleCapture(armedPosition,true,true,0.,false);
        check(beeps==0&&requests==0,"Capture triggered while on the ground");
        for(int i=0;i<45;++i)sampleCapture(armedPosition,true,false);
        check(beeps==0&&requests==0,"Capture triggered near the image edge");
        for(int i=0;i<35;++i)sampleCapture(armedPosition,true,true,7.*i);
        check(beeps==0&&requests==0,"Capture triggered at excessive speed");
        for(int i=0;i<65&&beeps<1;++i)sampleCapture(armedPosition,true,true,238.);
        check(beeps==1&&requests==0,"Stable interior tag did not start capture countdown");
        for(int i=0;i<20;++i)sampleCapture(armedPosition,false,false,238.);
        check(beeps==1&&requests==0,"Target loss did not cancel pending Offboard request");
        for(int i=0;i<30;++i)sampleCapture(armedPosition,true,true,238.);
        check(beeps==1&&requests==0,"Reacquisition reused the prior stability window");
        for(int i=0;i<40&&beeps<2;++i)sampleCapture(armedPosition,true,true,238.);
        check(beeps==2&&requests==0,"Capture did not restart after a fresh stability window");
        const uint64_t beep_read=nowNs();
        for(int i=0;i<35&&!requests;++i)sampleCapture(armedPosition,true,true,238.);
        check(requests==1&&nowNs()-beep_read>=260000000ULL,"Offboard request was absent or sent before the countdown");
        check(capture.status()["capture_state"]=="requested","Capture reported success before PX4 heartbeat confirmation");
        check(capture.status()["post_capture_state"]=="idle","Flow started before Offboard confirmation");
        measured_height_mm=530.;
        for(int i=0;i<4;++i)sampleCapture(armedPosition,true,true,238.);
        check(capture.status()["target_pad_mm"][2]==550.,"Pending handoff height followed the measured descent");
        measured_height_mm=520.;
        sampleCapture(offboard,true,true,238.);
        check(waitFor([&]{return capture.status()["capture_state"]=="offboard";}),"PX4 Offboard heartbeat did not confirm capture");
        for(int i=0;i<30;++i)sampleCapture(offboard,true,true,238.);
        auto post=capture.status();
        check(post["post_capture_state"]=="stabilizing"&&post["target_pad_mm"][2]==550.&&post["visual_yaw_target_deg"]==-90.,
            "Post-capture wait did not hold the captured height and yaw");
        sampleCapture(offboard,false,false,238.);
        for(int i=0;i<85;++i)sampleCapture(offboard,true,true,238.);
        check(capture.status()["post_capture_state"]=="stabilizing","Post-capture wait reused time from before tag loss");
        for(int i=0;i<50&&capture.status()["target_pad_mm"][2]==550.;++i)sampleCapture(offboard,true,true,238.);
        post=capture.status();
        check(post["post_capture_state"]=="adjusting"&&post["target_pad_mm"][2]<550.&&post["visual_yaw_target_deg"]>-90.,
            "Post-capture flow did not feed the height and yaw to the controller");
        sampleCapture(stabilized,false,false,238.);
        check(waitFor([&]{return capture.status()["post_capture_state"]=="cancelled";}),"Pilot exit did not cancel the post-capture flow");
        check(capture.status()["enabled"]==false,"Pilot exit did not halt post-capture control");
        capture.enable(true);
        for(int i=0;i<60;++i)sampleCapture(stabilized,true,true,238.);
        check(beeps==2&&requests==1&&capture.status()["capture_state"]=="offboard_exited","Re-enabling the stream cleared the flight capture lock");
        sampleCapture(hb,false,false,238.,false);
        check(waitFor([&]{return capture.status()["px4_armed"]==false;}),"Second disarmed heartbeat missing");
        for(int i=0;i<65&&requests<2;++i)sampleCapture(stabilized,true,true,238.);
        check(beeps==3&&requests==2,"A new flight did not rearm automatic capture");
        for(int i=0;i<175&&capture.status()["capture_state"]!="unconfirmed";++i)sampleCapture(stabilized,true,true,238.);
        check(capture.status()["capture_state"]=="unconfirmed","Capture did not time out");
        sampleCapture(offboard,true,true,238.);
        check(waitFor([&]{return capture.status()["capture_state"]=="offboard";}),"Late Offboard heartbeat missing");
        check(capture.status()["post_capture_state"]=="idle","An expired request started the post-capture flow");
        capture.enable(false);
        close(cm);
    }
    std::cout<<"PASS: controller, MAVLink fixtures, PTY visual hold and automatic Offboard capture\n";return 0;
}catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}}
