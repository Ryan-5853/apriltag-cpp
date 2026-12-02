#include "landing.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace apt {
LandingJson landingDefaults(){return {
    {"extrinsics_confirmed",false},{"camera_rpy_deg",{0.,0.,0.}},{"camera_origin_pad_mm",{0.,0.,0.}},
    {"cg_offset_pad_mm",{0.,0.,0.}},{"target_tag_id",0},{"target_pad_mm",{0.,0.,300.}},
    {"ned_alignment_confirmed",false},{"pad_x_heading_deg",0.},
    {"yaw_reference","px4_fixed"},{"attitude_timeout_s",.25},{"yaw_alignment_tau_s",.3},{"yaw_alignment_max_jump_deg",20.},
    {"kp",{.6,.6,.5}},{"ki",{0.,0.,0.}},{"kd",{.1,.1,.1}},
    {"integral_limit_m_s",{.05,.05,.05}},{"deadband_mm",{3.,3.,5.}},
    {"max_speed_xy_m_s",.15},{"max_speed_z_m_s",.1},{"max_accel_m_s2",.3},{"filter_tau_s",.08},
    {"control_hz",20},{"warmup_s",1.5},{"stable_frames",10},{"max_age_ms",150.},
    {"capture_stable_s",.5},{"capture_edge_margin_percent",10.},
    {"capture_max_speed_xy_m_s",.15},{"capture_max_speed_z_m_s",.1},{"capture_max_velocity_change_m_s",.05},
    {"post_capture_enabled",true},{"post_capture_stable_s",2.},{"post_capture_height_mm",500.},
    {"post_capture_descent_mm_s",30.},{"post_capture_yaw_enabled",false},
    {"post_capture_yaw_target_deg",0.},{"post_capture_yaw_deg_s",10.},
    {"min_margin",30.},{"max_reprojection_px",2.},{"max_hamming",0},
    {"max_position_jump_mm",100.},{"workspace_radius_mm",500.},{"min_height_mm",30.},{"max_height_mm",800.},
    {"serial_enabled",false},{"serial_device","/dev/ttyS3"},{"serial_baud",115200},{"serial_rtscts",false},
    {"source_system",245},{"source_component",191},{"target_system",1},{"target_component",1},
    {"heartbeat_timeout_s",3.},{"attitude_control_confirmed",false},{"thrust_model_confirmed",false},
    {"velocity_kp",{2.,2.,2.}},{"velocity_ki",{0.,0.,0.}},{"velocity_kd",{0.,0.,0.}},
    {"velocity_integral_limit_m_s2",{.5,.5,.5}},{"velocity_derivative_tau_s",.15},
    {"accel_xy_limit_m_s2",1.5},{"accel_z_limit_m_s2",2.},{"jerk_limit_m_s3",3.},
    {"max_tilt_deg",12.},{"yaw_target_deg",0.},
    {"hover_thrust",.5},{"thrust_min",.1},{"thrust_max",.8},{"thrust_slew_per_s",.5}
};}
void validateLanding(const LandingJson& j){
    const auto defaults=landingDefaults();
    if(!j.is_object())throw std::runtime_error("landing must be an object");
    for(auto it=j.begin();it!=j.end();++it)if(!defaults.contains(it.key()))throw std::runtime_error("Unknown landing key: "+it.key());
    auto n=[&](const LandingJson& v,double lo,double hi){if(!v.is_number()||!std::isfinite(v.get<double>())||v.get<double>()<lo||v.get<double>()>hi)throw std::runtime_error("landing numeric parameter out of range");};
    auto scalar=[&](const char* k,double lo,double hi){n(j.at(k),lo,hi);};
    auto vec=[&](const char* k,double lo,double hi){const auto& a=j.at(k);if(!a.is_array()||a.size()!=3)throw std::runtime_error(std::string(k)+" requires XYZ values");for(const auto& v:a)n(v,lo,hi);};
    for(const char* k:{"extrinsics_confirmed","ned_alignment_confirmed","serial_enabled","serial_rtscts","attitude_control_confirmed","thrust_model_confirmed","post_capture_enabled","post_capture_yaw_enabled"})if(!j.at(k).is_boolean())throw std::runtime_error(std::string(k)+" must be boolean");
    vec("camera_rpy_deg",-360,360);vec("camera_origin_pad_mm",-100000,100000);vec("cg_offset_pad_mm",-1000,1000);vec("target_pad_mm",-10000,10000);
    for(const char* k:{"kp","ki","kd"})vec(k,0,20);
    for(const char* k:{"velocity_kp","velocity_ki","velocity_kd"})vec(k,0,20);
    vec("velocity_integral_limit_m_s2",0,5);scalar("velocity_derivative_tau_s",.01,2);
    scalar("accel_xy_limit_m_s2",.01,5);scalar("accel_z_limit_m_s2",.01,5);scalar("jerk_limit_m_s3",.01,20);
    scalar("max_tilt_deg",1,35);scalar("yaw_target_deg",-180,180);
    if(!j.at("yaw_reference").is_string()||(j.at("yaw_reference")!="px4_fixed"&&j.at("yaw_reference")!="visual_hold"&&j.at("yaw_reference")!="visual_fixed"))throw std::runtime_error("yaw_reference must be px4_fixed, visual_hold or visual_fixed");
    scalar("attitude_timeout_s",.05,1);scalar("yaw_alignment_tau_s",0,2);scalar("yaw_alignment_max_jump_deg",1,90);
    scalar("hover_thrust",.05,.95);scalar("thrust_min",0,.9);scalar("thrust_max",.1,1);scalar("thrust_slew_per_s",.01,5);
    if(j.at("thrust_min").get<double>()>=j.at("hover_thrust").get<double>()||j.at("hover_thrust").get<double>()>=j.at("thrust_max").get<double>())throw std::runtime_error("Require thrust_min < hover_thrust < thrust_max");
    vec("integral_limit_m_s",0,1);vec("deadband_mm",0,100);
    scalar("pad_x_heading_deg",-360,360);scalar("max_speed_xy_m_s",.001,2);scalar("max_speed_z_m_s",.001,1);
    scalar("max_accel_m_s2",.01,5);scalar("filter_tau_s",0,2);scalar("warmup_s",1,10);scalar("max_age_ms",20,1000);
    scalar("capture_stable_s",.1,10);scalar("capture_edge_margin_percent",0,45);
    scalar("capture_max_speed_xy_m_s",.001,2);scalar("capture_max_speed_z_m_s",.001,1.5);
    scalar("capture_max_velocity_change_m_s",.001,1);
    scalar("post_capture_stable_s",.1,30);scalar("post_capture_height_mm",1,10000);
    scalar("post_capture_descent_mm_s",1,100);
    scalar("post_capture_yaw_target_deg",-180,180);scalar("post_capture_yaw_deg_s",1,30);
    scalar("min_margin",0,1000);scalar("max_reprojection_px",.01,20);scalar("max_position_jump_mm",1,1000);
    scalar("workspace_radius_mm",10,10000);scalar("min_height_mm",0,5000);scalar("max_height_mm",1,10000);scalar("heartbeat_timeout_s",.5,10);
    for(const char* k:{"control_hz","stable_frames","target_tag_id","max_hamming","serial_baud","source_system","source_component","target_system","target_component"})if(!j.at(k).is_number_integer())throw std::runtime_error(std::string(k)+" must be integer");
    scalar("control_hz",5,50);scalar("stable_frames",1,100);scalar("target_tag_id",0,586);scalar("max_hamming",0,2);
    for(const char* k:{"source_system","source_component","target_system","target_component"})scalar(k,1,255);
    if(j.at("source_system")==j.at("target_system"))throw std::runtime_error("MAVLink source and target system must differ");
    int baud=j.at("serial_baud");if(baud!=9600&&baud!=19200&&baud!=38400&&baud!=57600&&baud!=115200&&baud!=230400&&baud!=460800&&baud!=921600&&baud!=3000000)throw std::runtime_error("Unsupported serial baud");
    if((j.at("control_hz").get<int>()*51+21)*10>baud*.7)throw std::runtime_error("Serial baud too low for control rate (70% bandwidth limit)");
    std::string device=j.at("serial_device").get<std::string>();
    if(device.rfind("/dev/",0)!=0||device.size()>200||device.find("..")!=std::string::npos||device.find('\0')!=std::string::npos)throw std::runtime_error("serial_device must be an absolute /dev/ path");
    double lo=j.at("min_height_mm"),hi=j.at("max_height_mm");auto target=j.at("target_pad_mm").get<V3>();
    if(lo>=hi||target[2]<lo||target[2]>hi||std::hypot(target[0],target[1])>j.at("workspace_radius_mm").get<double>())throw std::runtime_error("Target outside landing workspace");
}
V3 cameraToPad(const LandingJson& j,const V3& p){
    const auto a=j.at("camera_rpy_deg").get<V3>(),t=j.at("camera_origin_pad_mm").get<V3>();
    constexpr double rad=3.14159265358979323846/180.;
    double cr=std::cos(a[0]*rad),sr=std::sin(a[0]*rad),cp=std::cos(a[1]*rad),sp=std::sin(a[1]*rad),cy=std::cos(a[2]*rad),sy=std::sin(a[2]*rad);
    // Active camera-to-pad rotation Rz(yaw) Ry(pitch) Rx(roll), right handed.
    V3 q{p[0],cr*p[1]-sr*p[2],sr*p[1]+cr*p[2]};
    V3 r{cp*q[0]+sp*q[2],q[1],-sp*q[0]+cp*q[2]};
    return {cy*r[0]-sy*r[1]+t[0],sy*r[0]+cy*r[1]+t[1],r[2]+t[2]};
}
V3 padToNed(const LandingJson& j,const V3& v){
    double a=j.at("pad_x_heading_deg").get<double>()*3.14159265358979323846/180.;
    // Pad Z up, right-handed XY. Heading clockwise from North to pad +X.
    return {std::cos(a)*v[0]+std::sin(a)*v[1],std::sin(a)*v[0]-std::cos(a)*v[1],-v[2]};
}
void PositionPid::reset(){integral_={};previous_={};velocity_={};output_={};tracking_={};initialized_=false;}
void PositionPid::rebaseMeasurement(const V3& mm){previous_=mm;velocity_={};}
V3 PositionPid::step(const LandingJson& j,const V3& mm,double dt,bool integrate){
    if(!std::isfinite(dt)||dt<=0||dt>1){reset();return {};}
    auto target=j.at("target_pad_mm").get<V3>(),kp=j.at("kp").get<V3>(),ki=j.at("ki").get<V3>(),kd=j.at("kd").get<V3>(),il=j.at("integral_limit_m_s").get<V3>(),db=j.at("deadband_mm").get<V3>();
    V3 out{},next=integral_;double tau=j.at("filter_tau_s"),alpha=dt/(tau+dt);
    for(int i=0;i<3;++i){
        if(!std::isfinite(mm[i])){reset();return {};}
        double error=(target[i]-mm[i])/1000.;if(std::abs(target[i]-mm[i])<db[i])error=0;
        double measured=initialized_?(mm[i]-previous_[i])/1000./dt:0;velocity_[i]+=alpha*(measured-velocity_[i]);
        if(integrate)next[i]=std::clamp(integral_[i]+ki[i]*error*dt,-il[i],il[i]);else next[i]=0;
        tracking_.p[i]=kp[i]*error;
        tracking_.i[i]=next[i];
        tracking_.d[i]=-kd[i]*velocity_[i];
        out[i]=tracking_.p[i]+tracking_.i[i]+tracking_.d[i];previous_[i]=mm[i];
    }
    initialized_=true;V3 raw=out;
    double xy=std::hypot(out[0],out[1]),limit=j.at("max_speed_xy_m_s");if(xy>limit){out[0]*=limit/xy;out[1]*=limit/xy;}
    double z=j.at("max_speed_z_m_s");out[2]=std::clamp(out[2],-z,z);
    tracking_.raw=raw;tracking_.limited=out;
    V3 delta{};double norm=0;for(int i=0;i<3;++i){delta[i]=out[i]-output_[i];norm+=delta[i]*delta[i];}norm=std::sqrt(norm);
    double step=j.at("max_accel_m_s2").get<double>()*dt;
    for(int i=0;i<3;++i){out[i]=output_[i]+delta[i]*(norm>step?step/norm:1.);if(std::abs(out[i]-raw[i])<1e-9)integral_[i]=next[i];}
    output_=out;return out;
}
static uint16_t crc(const uint8_t* b,size_t n,uint8_t extra){uint16_t c=0xffff;auto add=[&](uint8_t v){uint8_t t=v^(c&0xff);t^=t<<4;c=(c>>8)^(uint16_t(t)<<8)^(uint16_t(t)<<3)^(t>>4);};for(size_t i=0;i<n;++i)add(b[i]);add(extra);return c;}
static std::vector<uint8_t> packet(uint32_t id,uint8_t extra,uint8_t seq,uint8_t sys,uint8_t comp,std::vector<uint8_t> payload){
    std::vector<uint8_t> b(10+payload.size());
    b[0]=0xfd;b[1]=uint8_t(payload.size());b[4]=seq;b[5]=sys;b[6]=comp;
    for(int k=0;k<3;++k)b[7+k]=(id>>(8*k))&255;
    std::copy(payload.begin(),payload.end(),b.begin()+10);
    auto c=crc(b.data()+1,b.size()-1,extra);b.push_back(c&255);b.push_back(c>>8);return b;
}
static void u32(std::vector<uint8_t>& b,int i,uint32_t v){for(int k=0;k<4;++k)b[i+k]=(v>>(8*k))&255;}
static void f32(std::vector<uint8_t>& b,int i,double d){float v=float(d);uint32_t bits;std::memcpy(&bits,&v,4);u32(b,i,bits);}
std::vector<uint8_t> mavHeartbeat(uint8_t seq,uint8_t sys,uint8_t comp){std::vector<uint8_t> b(9);b[4]=18;b[5]=8;b[7]=4;b[8]=3;return packet(0,50,seq,sys,comp,b);}
std::vector<uint8_t> mavAttitude(const LandingJson& j,uint8_t seq,uint32_t ms,const AttitudeSetpoint& target){
    double norm=0;for(double v:target.q){if(!std::isfinite(v))throw std::runtime_error("Nonfinite attitude quaternion");norm+=v*v;}
    if(std::abs(norm-1)>1e-5||!std::isfinite(target.thrust)||target.thrust<0||target.thrust>1)throw std::runtime_error("Invalid attitude/thrust setpoint");
    // Common SET_ATTITUDE_TARGET base payload (no thrust_body extension).
    // Ignore all body rates, use quaternion and scalar collective thrust.
    std::vector<uint8_t> b(39);u32(b,0,ms);for(int i=0;i<4;++i)f32(b,4+4*i,target.q[i]);
    f32(b,32,target.thrust);b[36]=j.at("target_system");b[37]=j.at("target_component");b[38]=7;
    return packet(82,49,seq,j.at("source_system"),j.at("source_component"),b);
}
std::vector<uint8_t> mavCaptureBeep(const LandingJson& j,uint8_t seq){
    // PLAY_TUNE in QBasic format, one eighth note (250 ms at 120 bpm).
    constexpr char tune[]="MFT120L8O5C";
    std::vector<uint8_t> payload(2+sizeof(tune)-1);
    payload[0]=j.at("target_system");payload[1]=j.at("target_component");
    std::copy_n(tune,sizeof(tune)-1,payload.begin()+2);
    return packet(258,187,seq,j.at("source_system"),j.at("source_component"),payload);
}
std::vector<uint8_t> mavRequestOffboard(const LandingJson& j,uint8_t seq){
    // COMMAND_LONG / MAV_CMD_DO_SET_MODE: custom mode enabled, PX4 OFFBOARD.
    std::vector<uint8_t> payload(32);
    f32(payload,0,1);f32(payload,4,6);
    payload[28]=176;
    payload[30]=j.at("target_system");payload[31]=j.at("target_component");
    return packet(76,152,seq,j.at("source_system"),j.at("source_component"),payload);
}
bool HeartbeatParser::canCapture()const{
    if(!armed()||!hasFlightMode()||system_status_!=4)return false;
    // Pilot-controlled modes only, excluding autonomous missions, return and landing.
    return main_mode_==1||main_mode_==2||(main_mode_==3&&(sub_mode_==0||sub_mode_==2))
        ||main_mode_==5||main_mode_==7||main_mode_==8;
}
const char* HeartbeatParser::flightMode()const{
    if(!hasFlightMode())return nullptr;
    // Mode IDs are the wire values from PX4's px4_custom_mode.h.
    static constexpr const char* main_modes[]{
        "CUSTOM","MANUAL","ALTCTL","POSCTL","AUTO","ACRO","OFFBOARD","STABILIZED",
        "RATTITUDE","SIMPLE","TERMINATION","ALTITUDE_CRUISE","MANUAL_PARKING"
    };
    static constexpr const char* auto_modes[]{
        "AUTO","AUTO.READY","AUTO.TAKEOFF","AUTO.LOITER","AUTO.MISSION","AUTO.RTL","AUTO.LAND","AUTO",
        "AUTO.FOLLOW_TARGET","AUTO.PRECLAND","AUTO.VTOL_TAKEOFF"
    };
    if(main_mode_==4&&sub_mode_<sizeof(auto_modes)/sizeof(*auto_modes))return auto_modes[sub_mode_];
    if(main_mode_==3&&sub_mode_==1)return "POSCTL.ORBIT";
    if(main_mode_==3&&sub_mode_==2)return "POSCTL.SLOW";
    return main_mode_<sizeof(main_modes)/sizeof(*main_modes)?main_modes[main_mode_]:"CUSTOM";
}
bool HeartbeatParser::feed(const uint8_t* data,size_t size,int sys,int comp){
    buffer_.insert(buffer_.end(),data,data+size);bool got=false;
    while(buffer_.size()>=2){
        if(buffer_[0]!=0xfd&&buffer_[0]!=0xfe){buffer_.erase(buffer_.begin());continue;}
        bool v2=buffer_[0]==0xfd;size_t head=v2?10:6;if(buffer_.size()<head)break;
        bool signedFrame=v2&&(buffer_[2]&1);size_t n=head+buffer_[1]+2+(signedFrame?13:0);if(buffer_.size()<n)break;
        size_t p=head;unsigned id=v2?(unsigned(buffer_[7])|(unsigned(buffer_[8])<<8)|(unsigned(buffer_[9])<<16)):buffer_[5];bool heartbeat=id==0;
        if(heartbeat&&buffer_[1]==9&&!signedFrame&&(!v2||buffer_[2]==0)){
            auto c=crc(buffer_.data()+1,head-1+9,50);bool valid=buffer_[p+9]==(c&255)&&buffer_[p+10]==(c>>8);
            if(valid&&buffer_[v2?5:3]==sys&&buffer_[v2?6:4]==comp&&buffer_[p+5]==12&&buffer_[p+8]==3){
                got=true;
                main_mode_=buffer_[p+2];sub_mode_=buffer_[p+3];base_mode_=buffer_[p+6];system_status_=buffer_[p+7];
            }
            if(!valid){buffer_.erase(buffer_.begin());continue;}
        }
        if(id==30&&!signedFrame&&(!v2||buffer_[2]==0)&&buffer_[1]>0&&buffer_[1]<=28&&(v2||buffer_[1]==28)){
            auto c=crc(buffer_.data()+1,head-1+buffer_[1],39);
            bool valid=buffer_[p+buffer_[1]]==(c&255)&&buffer_[p+buffer_[1]+1]==(c>>8);
            if(!valid){buffer_.erase(buffer_.begin());continue;}
            if(buffer_[v2?5:3]==sys&&buffer_[v2?6:4]==comp){
                uint8_t payload[28]{};
                std::copy_n(buffer_.data()+p,buffer_[1],payload);
                auto readFloat=[&](int offset){
                    uint32_t bits=0;
                    for(int k=0;k<4;++k)bits|=uint32_t(payload[offset+k])<<(8*k);
                    float value;std::memcpy(&value,&bits,4);return value;
                };
                V3 rpy{},rates{};
                bool finite=true,rates_valid=true;
                for(int i=0;i<3;++i){
                    rpy[i]=readFloat(4+4*i);
                    rates[i]=readFloat(16+4*i);
                    finite=finite&&std::isfinite(rpy[i])&&std::abs(rpy[i])<=3.141593;
                    rates_valid=rates_valid&&std::isfinite(rates[i]);
                }
                if(finite){
                    attitude_rad_=rpy;body_rates_rad_s_=rates;body_rates_valid_=rates_valid;
                    ++attitude_sequence_;
                }
            }
        }
        if(id==245&&!signedFrame&&(!v2||buffer_[2]==0)&&buffer_[1]>0&&buffer_[1]<=2&&(v2||buffer_[1]==2)){
            auto c=crc(buffer_.data()+1,head-1+buffer_[1],130);
            bool valid=buffer_[p+buffer_[1]]==(c&255)&&buffer_[p+buffer_[1]+1]==(c>>8);
            if(!valid){buffer_.erase(buffer_.begin());continue;}
            if(buffer_[v2?5:3]==sys&&buffer_[v2?6:4]==comp){
                landed_state_=buffer_[1]==2?buffer_[p+1]:0;
                ++landed_state_sequence_;
            }
        }
        buffer_.erase(buffer_.begin(),buffer_.begin()+n);
    }
    if(buffer_.size()>1024)buffer_.clear();
    return got;
}
}
