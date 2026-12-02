#include "landing.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

namespace apt {
static uint64_t clockNs(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
static double wrapDeg(double angle){return std::remainder(angle,360.);}
static V3 toDegrees(V3 radians){for(double& value:radians)value*=180./3.14159265358979323846;return radians;}
static LandingJson pidTrackingJson(const PidTracking& sample){
    return {{"p",sample.p},{"i",sample.i},{"d",sample.d},{"raw",sample.raw},{"limited",sample.limited}};
}
static speed_t baudRate(int b){switch(b){case 9600:return B9600;case 19200:return B19200;case 38400:return B38400;case 57600:return B57600;case 115200:return B115200;case 230400:return B230400;case 460800:return B460800;case 921600:return B921600;case 3000000:return B3000000;}throw std::runtime_error("Unsupported baud");}
struct LandingControl::Impl {
    LandingJson cfg,status_;
    std::mutex mu;std::thread worker;std::atomic<bool> quit{false};
    LandingObservation observation;
    AttitudeController pid;HeartbeatParser parser;
    PostCaptureFlow post_capture;
    int fd=-1;uint8_t sequence=0;uint64_t heartbeat=0,heartbeat_tx=0,last_frame=0,last_sample=0,tx_frames=0,stable=0;
    bool enabled=false,active=false,holding=false;V3 previous{};AttitudeSetpoint command;
    std::string message="控制未启用",serial_error;
    uint64_t attitude_rx=0,attitude_sequence=0;
    uint64_t landed_rx=0,landed_sequence=0;
    double yaw_offset=0,visual_yaw_target=0;
    double commanded_visual_yaw=0;
    V3 commanded_position{};
    static constexpr uint64_t capture_delay_ns=300000000ULL;
    static constexpr uint64_t capture_confirmation_ns=3000000000ULL;
    uint64_t capture_sample=0,capture_since=0,capture_beep=0,capture_request=0;
    uint64_t setpoint_since=0,last_setpoint=0;
    uint16_t capture_mode=0;
    V3 capture_position{},capture_velocity{},capture_start_velocity{};
    bool flight_observed_disarmed=false,capture_confirmed=false;
    bool post_capture_pending=false;
    double capture_height_mm=0;
    bool visualYaw()const{return cfg.at("yaw_reference")!="px4_fixed";}
    bool postCaptureReady()const{
        const double height=cfg.at("post_capture_height_mm");
        return cfg.at("post_capture_enabled").get<bool>()&&visualYaw()
            &&height>=cfg.at("min_height_mm").get<double>()&&height<=cfg.at("max_height_mm").get<double>();
    }
    bool attitudeFresh(uint64_t now)const{return attitude_rx&&now>=attitude_rx&&(now-attitude_rx)/1e9<=cfg.at("attitude_timeout_s").get<double>();}
    double px4Yaw()const{return parser.attitudeRad()[2]*180./3.14159265358979323846;}
    explicit Impl(const LandingJson& full):cfg(full.at("landing")){
        status_["calibrated"]=full.at("calibrated");
        commanded_position=cfg.at("target_pad_mm").get<V3>();
        if(cfg.at("serial_enabled").get<bool>())try{openPort();}catch(const std::exception& e){serial_error=e.what();}
        worker=std::thread([this]{loop();});
    }
    ~Impl(){quit=true;if(worker.joinable())worker.join();if(fd>=0){tcflush(fd,TCOFLUSH);::close(fd);}}
    void openPort(){
        std::string path=cfg.at("serial_device");fd=::open(path.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
        if(fd<0)throw std::runtime_error("串口打开失败："+std::string(std::strerror(errno)));
        try{
            if(flock(fd,LOCK_EX|LOCK_NB)<0)throw std::runtime_error("串口已被其他程序占用");
            termios t{};if(tcgetattr(fd,&t)<0)throw std::runtime_error("读取串口参数失败");cfmakeraw(&t);
            auto speed=baudRate(cfg.at("serial_baud"));cfsetispeed(&t,speed);cfsetospeed(&t,speed);
            t.c_cflag|=CLOCAL|CREAD;t.c_cflag&=~(PARENB|CSTOPB|CSIZE|CRTSCTS);t.c_cflag|=CS8;
            if(cfg.at("serial_rtscts").get<bool>())t.c_cflag|=CRTSCTS;
            t.c_cc[VMIN]=0;t.c_cc[VTIME]=0;
            if(tcsetattr(fd,TCSANOW,&t)<0)throw std::runtime_error("设置串口参数失败");
            termios applied{};
            if(tcgetattr(fd,&applied)<0||cfgetispeed(&applied)!=speed||cfgetospeed(&applied)!=speed)throw std::runtime_error("串口波特率回读不匹配");
            tcflush(fd,TCIOFLUSH);
        }catch(...){::close(fd);fd=-1;throw;}
    }
    void halt(const std::string& reason){
        enabled=false;active=false;holding=false;command={};
        pid.reset();
        post_capture_pending=false;
        post_capture.cancel();
        commanded_position=cfg.at("target_pad_mm").get<V3>();
        message=reason;
        if(fd>=0)tcflush(fd,TCOFLUSH);
    }
    void send(const std::vector<uint8_t>& b){
        size_t offset=0;uint64_t deadline=clockNs()+5000000ULL;
        while(offset<b.size()){
            ssize_t n=::write(fd,b.data()+offset,b.size()-offset);
            if(n>0){offset+=size_t(n);continue;}
            if(n<0&&errno==EINTR)continue;
            if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK)&&clockNs()<deadline){pollfd p{fd,POLLOUT,0};poll(&p,1,1);continue;}
            throw std::runtime_error("串口写入失败或发送拥塞");
        }++tx_frames;
    }
    bool fresh(uint64_t now)const{return observation.valid&&observation.stamp&&now>=observation.stamp&&(now-observation.stamp)/1e6<=cfg.at("max_age_ms").get<double>();}
    bool usableVision(uint64_t now)const{return fresh(now)&&(!visualYaw()||observation.visual_attitude_valid);}
    bool heartbeatFresh(uint64_t now)const{return heartbeat&&now>=heartbeat&&(now-heartbeat)/1e9<=cfg.at("heartbeat_timeout_s").get<double>();}
    bool eligibleForCapture(uint64_t now)const{
        return flight_observed_disarmed&&parser.canCapture()&&parser.inAir()
            &&landed_rx&&now-landed_rx<=2000000000ULL;
    }
    uint64_t captureGapNs()const{
        return uint64_t(std::min(150.,cfg.at("max_age_ms").get<double>())*1e6);
    }
    void resetCaptureWindow(){
        capture_sample=capture_since=capture_beep=0;
        capture_velocity={};
    }
    void updateCaptureObservation(uint64_t now){
        if(!enabled||capture_request||capture_confirmed)return;
        if(!usableVision(now)||!observation.inside_capture_area||!eligibleForCapture(now)
            ||(capture_sample&&parser.customMode()!=capture_mode)){
            resetCaptureWindow();
            return;
        }
        const uint64_t stamp=observation.stamp;
        if(capture_sample&&(stamp<=capture_sample||stamp-capture_sample>captureGapNs()))resetCaptureWindow();
        const uint64_t previous_stamp=capture_sample;
        capture_sample=stamp;
        capture_mode=parser.customMode();
        const auto previous_position=capture_position;
        capture_position=observation.cg_mm;
        if(!previous_stamp)return;

        const double dt=(stamp-previous_stamp)/1e9;
        const double alpha=dt/(dt+cfg.at("filter_tau_s").get<double>());
        // Inspect every published frame, including those between serial control ticks.
        V3 velocity_change{};
        for(int i=0;i<3;++i){
            const double speed=(capture_position[i]-previous_position[i])/(1000.*dt);
            capture_velocity[i]+=alpha*(speed-capture_velocity[i]);
            velocity_change[i]=capture_velocity[i]-capture_start_velocity[i];
        }
        if(std::hypot(capture_velocity[0],capture_velocity[1])>cfg.at("capture_max_speed_xy_m_s").get<double>()
            ||std::abs(capture_velocity[2])>cfg.at("capture_max_speed_z_m_s").get<double>()){
            capture_since=capture_beep=0;
            return;
        }
        if(!capture_since||std::hypot(velocity_change[0],velocity_change[1],velocity_change[2])
            >cfg.at("capture_max_velocity_change_m_s").get<double>()){
            capture_since=stamp;
            capture_start_velocity=capture_velocity;
            capture_beep=0;
        }
    }
    void tickCapture(uint64_t now){
        if(capture_request||capture_confirmed)return;
        if(!eligibleForCapture(now)||parser.customMode()!=capture_mode||!usableVision(now)
            ||!capture_sample||now-capture_sample>captureGapNs()){
            resetCaptureWindow();
            return;
        }
        const auto stable_ns=uint64_t(cfg.at("capture_stable_s").get<double>()*1e9);
        if(!capture_since||capture_sample-capture_since<=stable_ns)return;
        const auto warmup_ns=uint64_t(cfg.at("warmup_s").get<double>()*1e9);
        if(!capture_beep&&now-setpoint_since>=warmup_ns-capture_delay_ns){
            send(mavCaptureBeep(cfg,sequence++));
            capture_beep=clockNs();
        }else if(capture_beep&&now-capture_beep>=capture_delay_ns&&now-setpoint_since>=warmup_ns){
            // Keep the last streamed height through handoff and the stabilization wait.
            capture_height_mm=commanded_position[2];
            capture_request=clockNs();
            send(mavRequestOffboard(cfg,sequence++));
            post_capture_pending=postCaptureReady();
        }
    }
    const char* captureState(uint64_t now)const{
        if(!enabled)return "disabled";
        if(capture_confirmed)return parser.armedOffboard()?"offboard":"offboard_exited";
        if(capture_request)return now-capture_request>=capture_confirmation_ns?"unconfirmed":"requested";
        if(!flight_observed_disarmed)return "flight_untracked";
        if(capture_beep)return "beep_sent";
        return "waiting";
    }
    void tick(uint64_t now){
        if(post_capture_pending&&now-capture_request>=capture_confirmation_ns)
            post_capture_pending=false;
        if(fd>=0){
            uint8_t b[512];for(int i=0;i<8;++i){ssize_t n=::read(fd,b,sizeof(b));if(n>0){if(parser.feed(b,size_t(n),cfg.at("target_system"),cfg.at("target_component")))heartbeat=now;}
                else if(n<0&&errno!=EAGAIN&&errno!=EWOULDBLOCK&&errno!=EINTR)throw std::runtime_error("串口接收失败");else break;}
            if(parser.attitudeSequence()!=attitude_sequence){attitude_sequence=parser.attitudeSequence();attitude_rx=now;}
            if(parser.landedStateSequence()!=landed_sequence){landed_sequence=parser.landedStateSequence();landed_rx=now;}
            if(heartbeat==now&&!parser.armed()){
                flight_observed_disarmed=true;
                capture_request=0;
                capture_confirmed=false;
                post_capture_pending=false;
                landed_rx=0;
                resetCaptureWindow();
            }
            if(heartbeat==now&&parser.armedOffboard()){
                if(post_capture_pending)post_capture.begin(now,capture_height_mm);
                post_capture_pending=false;
                capture_confirmed=true;
                resetCaptureWindow();
            }
            if(!heartbeat_tx||now-heartbeat_tx>=1000000000ULL){send(mavHeartbeat(sequence++,cfg.at("source_system"),cfg.at("source_component")));heartbeat_tx=now;}
        }
        if(!enabled)return;
        if(!heartbeatFresh(now)){halt("PX4 心跳超时；已停止设定值，需要重新启用");return;}
        if(visualYaw()&&!attitudeFresh(now)){halt("PX4 姿态遥测超时；已停止设定值，需要重新启用");return;}
        if(post_capture.running()&&!parser.armedOffboard()){halt("PX4 已退出 Offboard；捕获后流程已结束");return;}
        if(!usableVision(now)){
            resetCaptureWindow();
            post_capture.interruptVision();
            pid.pauseHoverObservation();
            if(!active)return;
            holding=true;
            message="视觉观测不可用；保持上一组姿态和推力";
        }else if(!active||observation.frame!=last_frame){
            const double sample_dt=last_sample&&observation.stamp>last_sample?(observation.stamp-last_sample)/1e9:0.;
            const double period=1./cfg.at("control_hz").get<double>();
            const bool resumed=holding||sample_dt>1.||sample_dt>period+cfg.at("max_age_ms").get<double>()/1000.;
            if(resumed&&last_sample){
                // Reinitialize the derivative history across unknown motion while keeping the output limits continuous.
                pid.rebaseMeasurement(observation.cg_mm);
            }else if(last_sample){
                double distance=0;for(int i=0;i<3;++i)distance+=std::pow(observation.cg_mm[i]-previous[i],2);
                if(std::sqrt(distance)>cfg.at("max_position_jump_mm").get<double>()){halt("位置跳变超限；已停止设定值");return;}}
            previous=observation.cg_mm;
            ++stable;
            const double dt=!resumed&&sample_dt>0.?sample_dt:period;
            auto effective=cfg;
            commanded_position=cfg.at("target_pad_mm").get<V3>();
            if(visualYaw()){
                double offset=wrapDeg(px4Yaw()-observation.visual_rpy_deg[2]);
                if(!active){
                    yaw_offset=offset;
                    visual_yaw_target=cfg.at("yaw_reference")=="visual_hold"?observation.visual_rpy_deg[2]:cfg.at("yaw_target_deg").get<double>();
                }else{
                    double change=wrapDeg(offset-yaw_offset);
                    if(std::abs(change)>cfg.at("yaw_alignment_max_jump_deg").get<double>()){halt("视觉/PX4 航向参考跳变；已停止设定值，需要重新启用");return;}
                    yaw_offset=wrapDeg(yaw_offset+dt/(cfg.at("yaw_alignment_tau_s").get<double>()+dt)*change);
                }
                commanded_visual_yaw=visual_yaw_target;
                if(post_capture.hasReference()){
                    post_capture.advance(cfg,observation);
                    commanded_position[2]=post_capture.heightMm();
                    commanded_visual_yaw=post_capture.yawDeg();
                }else if(post_capture.running()||post_capture_pending||(capture_beep&&postCaptureReady())){
                    commanded_position[2]=(post_capture.running()||post_capture_pending)
                        ? capture_height_mm : observation.cg_mm[2];
                    commanded_visual_yaw=observation.visual_rpy_deg[2];
                }
                effective["pad_x_heading_deg"]=cfg.at("pad_x_heading_deg").get<double>()+yaw_offset;
                effective["yaw_target_deg"]=wrapDeg(commanded_visual_yaw+yaw_offset);
            }
            effective["target_pad_mm"]=commanded_position;
            double vertical_projection=0;
            if(parser.armedOffboard()&&attitudeFresh(now)&&now-heartbeat<=1500000000ULL&&!resumed){
                const auto& attitude=parser.attitudeRad();
                vertical_projection=std::cos(attitude[0])*std::cos(attitude[1]);
            }
            command=pid.step(effective,observation.cg_mm,dt,true,vertical_projection);last_sample=observation.stamp;
            last_frame=observation.frame;active=true;holding=false;
            message="姿态与推力设定值流发送中";
        }
        send(mavAttitude(cfg,sequence++,uint32_t(now/1000000ULL),command));
        if(!last_setpoint||now-last_setpoint>400000000ULL){
            setpoint_since=now;
            if(last_setpoint)resetCaptureWindow();
        }
        last_setpoint=now;
        tickCapture(now);
    }
    void loop(){
        pthread_setname_np(pthread_self(),"apt-mavlink");
        using Clock=std::chrono::steady_clock;auto next=Clock::now();
        while(!quit){
            {std::lock_guard<std::mutex> lock(mu);try{tick(clockNs());}catch(const std::exception& e){serial_error=e.what();halt(serial_error);if(fd>=0){tcflush(fd,TCOFLUSH);::close(fd);fd=-1;}}}
            next+=std::chrono::microseconds(1000000/cfg.at("control_hz").get<int>());
            if(next<Clock::now())next=Clock::now();
            std::this_thread::sleep_until(next);
        }
    }
};
LandingControl::LandingControl(const LandingJson& cfg):impl_(std::make_unique<Impl>(cfg)){}
LandingControl::~LandingControl()=default;
void LandingControl::observe(const LandingObservation& o){std::lock_guard<std::mutex> l(impl_->mu);impl_->observation=o;
    if(o.fault&&impl_->active)impl_->halt(o.reason+"；已停止设定值，需要重新启用");
    const auto now=clockNs();
    if(impl_->usableVision(now))impl_->post_capture.observe(impl_->cfg,o);
    else impl_->post_capture.interruptVision();
    impl_->updateCaptureObservation(now);
}
void LandingControl::enable(bool value){auto& s=*impl_;std::lock_guard<std::mutex> l(s.mu);
    if(!value){s.halt("用户停止；设定值流已停止，飞控按 Offboard 丢失策略处理");return;}
    if(s.enabled)return;
    if(!s.status_.at("calibrated").get<bool>())throw std::runtime_error("必须先完成相机内参标定");
    for(const char* k:{"extrinsics_confirmed","attitude_control_confirmed","thrust_model_confirmed"})if(!s.cfg.at(k).get<bool>())throw std::runtime_error(std::string("请先核实并勾选：")+k);
    if(!s.visualYaw()&&!s.cfg.at("ned_alignment_confirmed").get<bool>())throw std::runtime_error("请先核实并勾选：ned_alignment_confirmed");
    if(s.fd<0)throw std::runtime_error("串口未启用或打开失败："+s.serial_error);
    auto now=clockNs();
    if(!s.heartbeatFresh(now))throw std::runtime_error("未收到目标 PX4 的有效心跳；需要双向无线链路");
    if(s.visualYaw()&&!s.attitudeFresh(now))throw std::runtime_error("视觉航向模式需要新鲜的 PX4 ATTITUDE 遥测");
    s.pid.reset();s.enabled=true;s.active=false;s.holding=false;s.stable=0;s.last_frame=0;s.last_sample=0;
    s.setpoint_since=s.last_setpoint=0;s.resetCaptureWindow();
    s.post_capture={};
    s.message="已启用；等待首个有效目标";
}
LandingJson LandingControl::status(){auto& s=*impl_;std::lock_guard<std::mutex> l(s.mu);auto now=clockNs();
    const bool fresh=s.fresh(now);
    const bool vision=s.usableVision(now);
    const bool attitude_fresh=s.attitudeFresh(now);
    const bool heartbeat_fresh=s.heartbeatFresh(now);
    const char* flight_mode=heartbeat_fresh?s.parser.flightMode():nullptr;
    std::string reason=s.observation.reason;
    if(s.observation.valid&&!fresh)reason="图像过期";
    else if(fresh&&!vision)reason="视觉航向不可用";
    LandingJson out={{"enabled",s.enabled},{"active",s.active},{"holding",s.holding},{"message",s.message},{"serial_open",s.fd>=0},{"serial_error",s.serial_error},
        {"capture_state",s.captureState(now)},
        {"post_capture_state",s.postCaptureReady()?s.post_capture.stageName():
            (s.cfg.at("post_capture_enabled").get<bool>()?"unavailable":"disabled")},
        {"post_capture_stable_s",s.post_capture.stableSeconds()},
        {"post_capture_yaw_enabled",s.cfg.at("post_capture_yaw_enabled")},
        {"post_capture_paused",s.post_capture.running()&&(!vision||!s.observation.inside_capture_area)},
        {"px4_heartbeat_valid",heartbeat_fresh},{"heartbeat_age_ms",s.heartbeat?LandingJson((now-s.heartbeat)/1e6):LandingJson(nullptr)},
        {"px4_flight_mode",flight_mode?LandingJson(flight_mode):LandingJson(nullptr)},
        {"px4_offboard",flight_mode?LandingJson(s.parser.offboard()):LandingJson(nullptr)},
        {"px4_armed",heartbeat_fresh?LandingJson(s.parser.armed()):LandingJson(nullptr)},
        {"valid",vision},{"observation_reason",reason},{"frame_id",s.observation.frame},
        {"age_ms",s.observation.stamp&&now>=s.observation.stamp?LandingJson((now-s.observation.stamp)/1e6):LandingJson(nullptr)},
        {"tag_pad_mm",fresh?LandingJson(s.observation.tag_mm):LandingJson(nullptr)},
        {"cg_pad_mm",fresh?LandingJson(s.observation.cg_mm):LandingJson(nullptr)},
        {"target_pad_mm",s.commanded_position},{"velocity_target_pad_m_s",s.pid.velocity_target},{"velocity_measured_pad_m_s",s.pid.velocity_measured},
        {"acceleration_target_pad_m_s2",s.command.acceleration_pad_m_s2},{"attitude_rpy_deg",s.command.rpy_deg},{"attitude_quaternion_wxyz",s.command.q},
        {"thrust",s.command.thrust},{"saturated",s.command.saturated},{"output_mode","attitude_thrust"},{"control_schema_version",3},
        {"hover_thrust_estimate",s.pid.hoverThrust()>0?s.pid.hoverThrust():s.cfg.at("hover_thrust").get<double>()},
        {"hover_thrust_observing",s.pid.observingHover()},
        {"yaw_reference",s.cfg.at("yaw_reference")},{"px4_attitude_valid",attitude_fresh},
        {"px4_yaw_deg",attitude_fresh?LandingJson(s.px4Yaw()):LandingJson(nullptr)},
        {"px4_attitude_rpy_deg",attitude_fresh?LandingJson(toDegrees(s.parser.attitudeRad())):LandingJson(nullptr)},
        {"px4_body_rates_deg_s",attitude_fresh&&s.parser.bodyRatesValid()?LandingJson(toDegrees(s.parser.bodyRatesRadS())):LandingJson(nullptr)},
        {"px4_attitude_age_ms",s.attitude_rx?LandingJson((now-s.attitude_rx)/1e6):LandingJson(nullptr)},
        {"visual_attitude_rpy_deg",fresh&&s.observation.visual_attitude_valid?LandingJson(s.observation.visual_rpy_deg):LandingJson(nullptr)},
        {"visual_yaw_target_deg",s.active&&s.visualYaw()?LandingJson(s.commanded_visual_yaw):LandingJson(nullptr)},
        {"visual_to_px4_yaw_offset_deg",s.active&&s.visualYaw()?LandingJson(s.yaw_offset):LandingJson(nullptr)},
        {"stable_frames",s.stable},{"tx_frames",s.tx_frames},{"mavlink_version",2},{"message_id",82},{"attitude_reference","LOCAL_NED / BODY_FRD"},{"type_mask",7},
        {"control_hz",s.cfg.at("control_hz")},{"serial_device",s.cfg.at("serial_device")},{"serial_baud",s.cfg.at("serial_baud")}};
    if(fresh){V3 error{};for(int i=0;i<3;++i)error[i]=s.commanded_position[i]-s.observation.cg_mm[i];out["error_mm"]=error;}else out["error_mm"]=nullptr;
    if(s.active&&vision&&!s.holding){
        out["tracking"]={{"position_pid_m_s",pidTrackingJson(s.pid.positionTracking())},
                         {"velocity_pid_m_s2",pidTrackingJson(s.pid.velocityTracking())},
                         {"acceleration_estimate_pad_m_s2",s.pid.filteredAcceleration()}};
    }
    return out;
}
}
