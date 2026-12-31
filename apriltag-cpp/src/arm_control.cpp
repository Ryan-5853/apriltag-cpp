#include <map>
#include "arm_control.hpp"
#include "pad.hpp"
#include "grasp_log.hpp"
#include <asm/ioctls.h>
#include <asm/termbits.h>
#include <cerrno>
#include <deque>
#include <cmath>
#include <fcntl.h>
#include <filesystem>
#include <functional>
#include <poll.h>
#include <regex>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <cstdio>

namespace apt {
namespace {
constexpr int Read=2, Write=3, Broadcast=0xfe, SyncWrite=0x83;
constexpr int Torque=40, Acceleration=41, GoalPosition=42, PresentPosition=56;
constexpr int GripperId=6, MaxSpeed=2400, MaxAcceleration=254;
constexpr int ManualSpeed=300, ManualAcceleration=10;
constexpr uint64_t Millisecond=1000000;
constexpr uint64_t HomePoll=100*Millisecond, HomeSettle=1500*Millisecond;
constexpr int HomeTolerance=12;
constexpr uint64_t LevelPeriod=20*Millisecond;
constexpr int MaxWaypointStep=24;
using HomeTicks=ArmPose;

int poseDistance(const ArmPose& a,const ArmPose& b) {
    int distance=0;
    for (size_t i=0;i<a.size();++i) distance=std::max(distance,std::abs(a[i]-b[i]));
    return distance;
}

std::vector<uint8_t> packet(int id,int instruction,const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> data(payload.size()+6);
    data[0]=data[1]=0xff;
    data[2]=uint8_t(id);
    data[3]=uint8_t(payload.size()+2);
    data[4]=uint8_t(instruction);
    std::copy(payload.begin(),payload.end(),data.begin()+5);
    unsigned sum=0;
    for (size_t i=2;i+1<data.size();++i) sum+=data[i];
    data.back()=uint8_t(~sum);
    return data;
}

int word(const std::vector<uint8_t>& bytes,size_t offset) {
    return bytes[offset]|(bytes[offset+1]<<8);
}

std::vector<uint8_t> positionWrite(int id,int ticks,int speed,int acceleration) {
    return packet(id,Write,{Acceleration,uint8_t(acceleration),
        uint8_t(ticks),uint8_t(ticks>>8),0,0,uint8_t(speed),uint8_t(speed>>8)});
}

std::vector<uint8_t> levelGoals(const ArmPose& previous,const ArmPose& waypoint,int speed,int acceleration,bool all_axes) {
    const int distance=poseDistance(previous,waypoint);
    std::vector<uint8_t> goals{Acceleration,7};
    for (size_t i=0;i<waypoint.size();++i) {
        const int delta=std::abs(waypoint[i]-previous[i]);
        if (!delta&&!all_axes) continue;
        const int axis_speed=delta?std::max(1,(speed*delta+distance/2)/distance):speed;
        const int axis_acceleration=delta?std::max(1,(acceleration*delta+distance/2)/distance):acceleration;
        const int target=waypoint[i];
        goals.insert(goals.end(),{uint8_t(i+1),uint8_t(axis_acceleration),uint8_t(target),
            uint8_t(target>>8),0,0,uint8_t(axis_speed),uint8_t(axis_speed>>8)});
    }
    return packet(Broadcast,SyncWrite,goals);
}

bool serialName(const std::string& name) {
    static const std::regex pattern("^/dev/(ttyS[1-9][0-9]?|ttyUSB[0-9]{1,2}|ttyACM[0-9]{1,2})$");
    return std::regex_match(name,pattern);
}

bool availablePort(const std::string& path,const std::string& mavlink) {
    struct stat port{},other{};
    if (!serialName(path)||path==mavlink||stat(path.c_str(),&port)||!S_ISCHR(port.st_mode)) return false;
    return stat(mavlink.c_str(),&other)||port.st_rdev!=other.st_rdev;
}

int intParam(const json& j,const char* name,int low,int high) {
    if (!j.at(name).is_number_integer()) throw std::runtime_error(std::string(name)+" 必须是整数");
    const auto value=j.at(name).get<int64_t>();
    if (value<low||value>high) throw std::runtime_error(std::string(name)+" 超出允许范围");
    return int(value);
}

json asJson(ArmPoint p) {return {p[0],p[1],p[2]};}
json asJson(const std::optional<ArmPoint>& p) {return p?asJson(*p):json(nullptr);}

class Serial {
    int fd_=-1;
    int failedWrites=0;

    void send(const std::vector<uint8_t>& data) {
        ssize_t size;
        do {size=write(fd_,data.data(),data.size());} while (size<0&&errno==EINTR);
        if (size!=static_cast<ssize_t>(data.size())) {
            ioctl(fd_,TCFLSH,TCOFLUSH);
            throw std::runtime_error("舵机串口写入失败或不完整");
        }
    }

    std::optional<std::vector<uint8_t>> exchange(const std::vector<uint8_t>& request,int size,
                                                  const std::function<bool()>& active) {
        if (!active()) throw std::runtime_error("追踪已停止");
        if (ioctl(fd_,TCFLSH,TCIFLUSH)<0) throw std::runtime_error("清理舵机串口接收队列失败");
        const int id=request[2];
        send(request);
        std::vector<uint8_t> receive;
        const uint64_t end=nowNs()+35*Millisecond;
        while (active()&&nowNs()<end) {
            pollfd p{fd_,POLLIN,0};
            auto ready=poll(&p,1,3);
            if (ready<0&&errno==EINTR) continue;
            if (ready<0||(p.revents&(POLLERR|POLLHUP|POLLNVAL))) throw std::runtime_error("舵机串口读取失败");
            if (!(p.revents&POLLIN)) continue;
            uint8_t buffer[64];
            auto count=read(fd_,buffer,sizeof buffer);
            if (count<=0) continue;
            receive.insert(receive.end(),buffer,buffer+count);
            while (receive.size()>=4) {
                if (receive[0]!=0xff||receive[1]!=0xff||receive[3]<2||receive[3]>32) {
                    receive.erase(receive.begin());continue;
                }
                const size_t length=receive[3]+4;
                if (receive.size()<length) break;
                unsigned sum=0;
                for (size_t i=2;i<length;++i) sum+=receive[i];
                if (uint8_t(sum)!=0xff) {receive.erase(receive.begin());continue;}
                const bool echo=length==request.size()&&std::equal(request.begin(),request.end(),receive.begin());
                if (!echo&&receive[2]==id) {
                    if (receive[4]) throw std::runtime_error("舵机 ID "+std::to_string(id)+
                        " 返回错误状态 "+std::to_string(receive[4]));
                    if (receive[3]==size+2)
                        return std::vector<uint8_t>(receive.begin()+5,receive.begin()+length-1);
                }
                receive.erase(receive.begin(),receive.begin()+length);
            }
        }
        return std::nullopt;
    }

    std::vector<uint8_t> readRegister(int id,int address,int size,
                                       const std::function<bool()>& active=[]{return true;}) {
        // Retry only idempotent reads, never replay a jaw or torque write.
        for(int attempt=0;attempt<2;++attempt)
            if (auto data=exchange(packet(id,Read,{uint8_t(address),uint8_t(size)}),size,active)) return std::move(*data);
        throw std::runtime_error("舵机 ID "+std::to_string(id)+" 读取超时，检查串口、波特率和总线");
    }

    void writeServo(const std::vector<uint8_t>& request) {
        // A configured write ACK can arrive before the verification read.
        // Some servos suppress write ACKs, so the register read confirms the write.
        exchange(request,0,[]{return true;});
    }

    void verifyGoal(int id,int ticks,int speed,int acceleration) {
        const auto state=readRegister(id,Torque,8);
        const int goal=word(state,2),actual_speed=word(state,6);
        if (state[0]!=1 || goal!=ticks || actual_speed!=speed || state[1]!=acceleration)
            throw std::runtime_error("ID "+std::to_string(id)+" 指令回读不符，目标 "+std::to_string(goal)+
                " ticks、速度 "+std::to_string(actual_speed)+"、加速度 "+std::to_string(state[1])+
                "、扭矩 "+std::to_string(state[0]));
    }
public:
    Serial(const std::string& device,int baud) {
        fd_=open(device.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
        if (fd_<0) throw std::runtime_error("无法打开机械臂串口 "+device);
        try {
            termios2 term{};
            if (flock(fd_,LOCK_EX|LOCK_NB)<0) throw std::runtime_error("机械臂串口正被其他服务占用");
            if (ioctl(fd_,TCGETS2,&term)<0) throw std::runtime_error("无法读取机械臂串口设置");
            term.c_iflag=0;term.c_oflag=0;term.c_lflag=0;
            term.c_cflag=CLOCAL|CREAD|CS8|BOTHER;
            term.c_cc[VMIN]=term.c_cc[VTIME]=0;
            term.c_ispeed=term.c_ospeed=baud;
            if (ioctl(fd_,TCSETS2,&term)<0||ioctl(fd_,TCGETS2,&term)<0||
                term.c_ispeed!=unsigned(baud)||term.c_ospeed!=unsigned(baud)||
                ioctl(fd_,TCFLSH,TCIOFLUSH)<0) throw std::runtime_error("无法应用机械臂串口波特率");
        } catch (...) {close(fd_);throw;}
    }
    ~Serial() {close(fd_);}

    json writeProtection(const json& req) {
        const auto& axis=req.at("axis");
        if(!axis.is_number_integer() || axis<1 || axis>6) throw std::runtime_error("轴号无效");
        const int id=axis.get<int>();
        const auto& changes=req.at("changes");
        if(!changes.is_object() || changes.empty()) throw std::runtime_error("没有修改项");
        auto row=protectionSnapshot(id).at("axes").at(0);
        if(row.contains("error")) throw std::runtime_error(row.at("error").get<std::string>());
        if(row.at("torque")!=0 || row.at("live").at("status")!=0)
            throw std::runtime_error("请先支撑机械臂，关闭目标轴扭矩并排除报警");
        json limits=row.at("limits");
        if(req.at("expected")!=limits) throw std::runtime_error("保护参数已变化，请重新读取");
        struct Field { uint8_t addr; double unit; int min,max; };
        static const std::map<std::string,Field> fields={
            {"temp",{13,1,1,100}},{"high",{14,0.1,1,255}},{"low",{15,0.1,1,255}},
            {"unload",{19,1,1,47}},{"current",{28,6.5,1,1000}},{"hold",{34,1,0,100}},
            {"overloadMs",{35,10,1,255}},{"load",{36,1,1,100}},{"currentMs",{38,10,1,255}}
        };
        std::vector<std::vector<uint8_t>> writes;
        for(auto it=changes.begin();it!=changes.end();++it){
            auto f=fields.find(it.key());
            if(f==fields.end() || !it.value().is_number()) throw std::runtime_error("参数名或类型无效");
            auto spec=f->second;
            double raw=it.value().get<double>()/spec.unit;
            if(!std::isfinite(raw)||std::round(raw)<spec.min||std::round(raw)>spec.max||
               std::abs(raw-std::round(raw))>1e-8)
                throw std::runtime_error(it.key()+" 超出范围或步长错误");
            int value=int(std::round(raw));
            if(spec.addr==19 && (value&~47)) throw std::runtime_error("卸载条件含未知位");
            if(limits.at(it.key())==it.value()) continue;
            limits[it.key()]=it.value();
            writes.push_back({spec.addr,uint8_t(value)});
            if(spec.addr==28) writes.back().push_back(uint8_t(value>>8));
        }
        if(writes.empty()) throw std::runtime_error("参数未改变");
        const auto& live=row.at("live");
        if(limits["low"]>=live.at("voltage") || limits["high"]<=live.at("voltage") ||
           limits["temp"]<=live.at("temp") || limits["current"]<=live.at("current") ||
           limits["load"]<=live.at("load"))
            throw std::runtime_error("当前电压、温度、电流或负载已达到拟设阈值");
        constexpr uint8_t Lock=55;
        auto setLock=[&](uint8_t state){
            writeServo(packet(id,Write,{Lock,state}));
            if(readRegister(id,Lock,1)[0]!=state) throw std::runtime_error("写锁校验失败");
        };
        auto locked=readRegister(id,Lock,1)[0];
        if(locked>1) throw std::runtime_error("写锁状态异常");
        try {
            if(locked) setLock(0);
            for(const auto& data:writes){
                writeServo(packet(id,Write,data));
                usleep(20000);
                if(readRegister(id,data.front(),data.size()-1)!=std::vector<uint8_t>(data.begin()+1,data.end()))
                    throw std::runtime_error("寄存器 "+std::to_string(data.front())+" 回读不符");
            }
        } catch(const std::exception& e) {
            try { setLock(1); } catch(...) { throw std::runtime_error("无法确认重新上锁，可能部分写入，请停机检查"); }
            throw std::runtime_error(std::string(e.what())+"，可能部分写入，请重新读取");
        }
        try { setLock(1); } catch(...) { throw std::runtime_error("写入后无法确认上锁，请停机检查"); }
        auto result=protectionSnapshot(id);
        const auto& after=result.at("axes").at(0);
        if(after.contains("error")||after.at("limits")!=limits)
            throw std::runtime_error("写入后完整校验失败，请重新读取");
        result["verified"]=true;
        return result;
    }

    json protectionSnapshot(int single=0) {
        json rows=json::array();
        for(int id=single?single:1;id<=(single?single:6);++id) {
            json row={{"axis",id}};
            try {
                const auto model=word(readRegister(id,3,2),0);
                row["model"]=model;
                if(model!=777) throw std::runtime_error("型号与工作流不匹配");
                const auto limits=readRegister(id,13,7);
                const auto cfg=readRegister(id,28,11);
                row["limits"]={{"temp",limits[0]},{"high",limits[1]/10.0},{"low",limits[2]/10.0},
                    {"unload",limits[6]},{"current",word(cfg,0)*6.5},{"hold",cfg[6]},
                    {"overloadMs",cfg[7]*10},{"load",cfg[8]},{"currentMs",cfg[10]*10}};
                row["torque"]=readRegister(id,Torque,1)[0];
                const auto live=readRegister(id,60,11);
                row["live"]={{"load",(word(live,0)&1023)/10.0},{"voltage",live[2]/10.0},
                    {"temp",live[3]},{"status",live[5]},{"current",(word(live,9)&32767)*6.5}};
            } catch(const std::exception& e) {row["error"]=e.what();}
            rows.push_back(std::move(row));
        }
        return {{"axes",rows}};
    }

    void prepareAxis(int id,const json& servo) {
        const auto torque=readRegister(id,Torque,1)[0];
        if (torque==1) return;
        const auto axis="ID "+std::to_string(id)+" ";
        if (torque!=0) throw std::runtime_error(axis+"扭矩状态无效");
        const int current=word(readRegister(id,PresentPosition,2),0);
        if (current<servo.at("min_ticks")||current>servo.at("max_ticks"))
            throw std::runtime_error(axis+"当前位置超出舵机限位");
        writeServo(positionWrite(id,current,ManualSpeed,ManualAcceleration));
        if (word(readRegister(id,GoalPosition,2),0)!=current)
            throw std::runtime_error(axis+"当前位置写入未确认");
        writeServo(packet(id,Write,{Torque,1}));
        if (readRegister(id,Torque,1)[0]!=1)
            throw std::runtime_error(axis+"扭矩启用未确认");
    }

    void openImmediately(int ticks) {send(armGripperGoal(ticks,false));}

    void moveGripper(int ticks,bool close,bool already_sent=false,bool independent=false,
                     int speed=MaxSpeed,int acceleration=MaxAcceleration) {
        // Send the open target before any read. A stalled jaw may reject
        // reads or report a fault while still accepting a new goal.
        if (!already_sent) writeServo(positionWrite(GripperId,ticks,speed,acceleration));
        if (!close||independent) {
            const auto state=readRegister(GripperId,Torque,8);
            if (state[0]==0 && word(state,2)==ticks && state[1]==acceleration && word(state,6)==speed)
                writeServo(packet(GripperId,Write,{Torque,1}));
        }
        verifyGoal(GripperId,ticks,speed,acceleration);
    }

    std::array<int,3> readGrip(){
        // One read for torque, goal and measured position. Do not retry stale data.
        auto raw=exchange(packet(GripperId,Read,{Torque,18}),18,[]{return true;});
        if(!raw)throw std::runtime_error("回读超时");
        return {(*raw)[0],word(*raw,2),word(*raw,16)};
    }
    void repeatGrip(int q,int speed,int acc){
        // ID 6 only. Sync write has no ACK and never re-enables torque.
        send(packet(Broadcast,SyncWrite,{Acceleration,7,GripperId,uint8_t(acc),
            uint8_t(q),uint8_t(q>>8),0,0,uint8_t(speed),uint8_t(speed>>8)}));
    }

    json jawState() {
        const auto state=readRegister(GripperId,Torque,4);
        return {{"torque",int(state[0])},{"goal",word(state,2)},
                {"actual",word(readRegister(GripperId,PresentPosition,2),0)}};
    }

    void relax(int id) {
        writeServo(packet(id,Write,{Torque,0}));
        if(readRegister(id,Torque,1)[0]) throw std::runtime_error("卸力未确认，请托稳机械臂");
    }
    json torqueStates() {
        json values=json::array();
        for(int id=1;id<=5;++id) values.push_back(int(readRegister(id,Torque,1)[0]));
        return values;
    }
    HomeTicks goals() {
        HomeTicks q{};
        for(int i=0;i<5;++i) {
            auto data=readRegister(i+1,Torque,4);
            if(data[0]!=1) throw std::runtime_error("J"+std::to_string(i+1)+" 未上力，请先锁定五轴");
            q[i]=word(data,2);
        }
        return q;
    }

    HomeTicks homePositions() {
        HomeTicks positions{};
        for (size_t i=0;i<positions.size();++i) positions[i]=word(readRegister(int(i)+1,PresentPosition,2),0);
        return positions;
    }

    void returnHome(const HomeTicks& ticks,const json& servos,int speed,int acceleration) {
        for (size_t i=0;i<ticks.size();++i) prepareAxis(int(i)+1,servos.at(i));
        for (size_t i=0;i<ticks.size();++i) {
            const int id=int(i)+1;
            writeServo(positionWrite(id,ticks[i],speed,acceleration));
            verifyGoal(id,ticks[i],speed,acceleration);
        }
    }

    void verify(const json& servos,const std::function<bool()>& active,int first=1) {
        for (int id=first;id<=6;++id) {
            const auto& servo=servos.at(id-1);
            const auto model=readRegister(id,3,2,active);
            const auto limits=readRegister(id,9,4,active);
            const auto offset=readRegister(id,31,3,active);
            if (word(model,0)!=777||word(model,0)!=servo.at("model")||offset[2]!=0||offset[2]!=servo.at("mode")
                ||word(limits,0)!=servo.at("min_ticks")||word(limits,2)!=servo.at("max_ticks")
                ||word(offset,0)!=servo.at("offset_register"))
                throw std::runtime_error("舵机 ID "+std::to_string(id)+" 的型号、模式、限位或偏置与工作流不一致");
        }
    }

    bool trySend(const std::vector<uint8_t>& data) {
        int waiting=0;
        try {
            if (ioctl(fd_,TIOCOUTQ,&waiting)<0) throw std::runtime_error("无法读取舵机串口发送队列");
            if (waiting) return false;
            send(data);
        } catch(const std::runtime_error&) {
            if(++failedWrites>=3) throw;
            return false;
        }
        failedWrites=0;
        return true;
    }
    void checkAxis(int id,const ArmPose* anchor=nullptr) {
        if(readRegister(id,Torque,1)[0]!=1)
            throw std::runtime_error("J"+std::to_string(id)+" 扭矩未启用");
        if(anchor && std::abs(word(readRegister(id,PresentPosition,2),0)-(*anchor)[id-1])>HomeTolerance)
            throw std::runtime_error("J"+std::to_string(id)+" 偏离暂停位置");
    }
};

#include "recovery.hpp"

struct Observation {
    uint64_t frame=0,stamp=0,published=0;
    int id=-1,matches=0;
    bool posed=false,approximate=true;
    double margin=0,error=0;
    ArmPoint tag,forward,right;
};

// Clockwise positive about down. Apply mounting correction in the aircraft
// plane before horizontal projection so pitch/roll do not bias the offset.
bool yawGate(const Observation& obs,const ArmLookup& model,const json& cfg,json* out=nullptr) {
    if (!obs.frame||obs.matches!=1||obs.id!=cfg.at("target_tag_id").get<int>()||
        !obs.posed||obs.approximate||!std::isfinite(cv::norm(obs.tag))) return false;
    const auto ray=model.radial(obs.tag);
    const double a=cfg.at("yaw_offset_deg").get<double>()*CV_PI/180.;
    const auto nose=model.aligned(obs.forward*std::cos(a)+obs.right*std::sin(a));
    if (!(std::hypot(ray[0],ray[1])>1e-6&&std::hypot(nose[0],nose[1])>1e-6)) return false;
    const auto heading=[](ArmPoint v){return std::atan2(-v[1],v[0])*180./CV_PI;};
    const double arm=heading(ray),plane=heading(nose),error=std::remainder(plane-arm,360.);
    if (!std::isfinite(error)) return false;
    if (out) {
        (*out)["arm_yaw_deg"]=arm;
        (*out)["aircraft_yaw_deg"]=plane;
        (*out)["yaw_error_deg"]=error;
    }
    return std::abs(error)<=cfg.at("yaw_tolerance_deg").get<double>();
}

struct HomeMotion {
    HomeTicks target,actual;
    uint64_t deadline;
    bool reached=false;
    std::string pending_axes;

    void update(HomeTicks positions) {
        actual=positions;
        pending_axes.clear();
        for (size_t i=0;i<target.size();++i)
            if (std::abs(target[i]-actual[i])>HomeTolerance) {
                if (!pending_axes.empty()) pending_axes+="、";
                pending_axes+=std::to_string(i+1);
            }
        reached=pending_axes.empty();
    }
};
}

int ArmLevelModel::wrist(int shoulder,int elbow) const {
    return wrist_zero-signs[0]*(shoulder-reference[0])-signs[1]*(elbow-reference[1]);
}

int ArmLevelModel::errorTicks(const ArmPose& pose) const {
    return pose[3]-wrist(pose[1],pose[2]);
}

std::optional<ArmPose> armLevelStep(const ArmLevelModel& model,const ArmPose& previous,
                                   ArmPose target,const std::array<int,2>& wrist_limits,int step) {
    target[3]=model.wrist(target[1],target[2]);
    if (target[3]<wrist_limits[0]||target[3]>wrist_limits[1]) return {};
    const int correction=-model.errorTicks(previous);
    const int roll=target[4]-previous[4];
    if (correction||roll) {
        auto waypoint=previous;
        waypoint[3]+=std::clamp(correction,-step,step);
        waypoint[4]+=std::clamp(roll,-step,step);
        if (waypoint[3]<wrist_limits[0]||waypoint[3]>wrist_limits[1]) return {};
        return waypoint;
    }
    const int distance=poseDistance(previous,target);
    if (distance<=step) return target;
    const double fraction=double(step)/distance;
    auto waypoint=previous;
    for (size_t i=0;i<waypoint.size();++i)
        waypoint[i]+=int(std::round(fraction*(target[i]-previous[i])));
    waypoint[3]=model.wrist(waypoint[1],waypoint[2]);
    // Rounding shoulder and elbow independently can add one tick to the wrist step.
    const int wrist_delta=waypoint[3]-previous[3];
    const int wrist_min=std::max(-step,wrist_limits[0]-previous[3]);
    const int wrist_max=std::min(step,wrist_limits[1]-previous[3]);
    if (wrist_min>wrist_max) return {};
    const int outside=wrist_delta-std::clamp(wrist_delta,wrist_min,wrist_max);
    if (outside) {
        for (size_t i=1;i<=2;++i) {
            const int delta=waypoint[i]-previous[i];
            if (delta*model.signs[i-1]*outside>=0) continue;
            waypoint[i]-=delta>0?1:-1;
            break;
        }
        waypoint[3]=model.wrist(waypoint[1],waypoint[2]);
    }
    if (waypoint[3]<wrist_limits[0]||waypoint[3]>wrist_limits[1]) return {};
    return waypoint;
}

json armDefaults() {
    return {{"serial_device","/dev/ttyS7"},{"serial_baud",1000000},{"target_tag_id",0},
            {"speed",300},{"acceleration",50},{"max_age_ms",100},{"min_margin",0},
            {"track_back_mm",40.},{"track_left_mm",0.},{"track_up_mm",0.},
            {"yaw_offset_deg",0.},{"yaw_tolerance_deg",5.},{"auto_grasp",0},{"xy_tolerance_mm",30},{"horizontal_mm_s",60},{"vertical_mm_s",40},{"stable_ms",200},
            {"auto_grasp_guard_ms",1000},
            {"min_height_mm",ArmLookup::DefaultMinHeight},{"max_height_mm",ArmLookup::DefaultMaxHeight},{"post_custom",0},{"post_wait_ms",1000},{"post_speed",1000},
            {"post_u_mm",0.},{"post_v_mm",0.},{"post_h_mm",300.},
            {"grip_tolerance_ticks",100},{"grasp_speed",2400},{"grasp_wrist_lift_ticks",0},{"extension_mm",125.84288393071735},{"extension_deg",0.},{"extension_z_mm",0.}};
}

void validateArm(const json& arm) {
    if (!arm.is_object()) throw std::runtime_error("机械臂参数必须为对象");
    const auto defaults=armDefaults();
    for (auto it=arm.begin();it!=arm.end();++it)
        if (!defaults.contains(it.key())) throw std::runtime_error("未知机械臂参数："+it.key());
    const auto path=arm.at("serial_device").get<std::string>();
    if (!serialName(path)) throw std::runtime_error("机械臂串口名称无效");
    intParam(arm,"serial_baud",38400,3000000);
    intParam(arm,"target_tag_id",0,586);
    intParam(arm,"speed",100,MaxSpeed);
    intParam(arm,"acceleration",1,MaxAcceleration);
    intParam(arm,"max_age_ms",10,250);
    intParam(arm,"min_margin",0,255);
    for (auto key:{"yaw_offset_deg","yaw_tolerance_deg"}) {
        const auto& v=arm.at(key);
        if (!v.is_number()||!std::isfinite(v.get<double>())||std::abs(v.get<double>())>180.||
            (std::string(key)=="yaw_tolerance_deg"&&v.get<double>()<0))
            throw std::runtime_error("安装补偿范围 ±180°，抓取门限范围 0–180°");
    }
    intParam(arm,"auto_grasp",0,1);
    intParam(arm,"xy_tolerance_mm",0,10000);
    intParam(arm,"horizontal_mm_s",0,10000);
    intParam(arm,"vertical_mm_s",0,10000);
    intParam(arm,"stable_ms",0,5000);
    intParam(arm,"auto_grasp_guard_ms",0,10000);
    intParam(arm,"post_custom",0,1);
    intParam(arm,"post_wait_ms",0,60000);
    intParam(arm,"post_speed",100,MaxSpeed);
    for(auto key:{"post_u_mm","post_v_mm","post_h_mm"}) {
        const auto& v=arm.at(key);
        if(!v.is_number()||!std::isfinite(v.get<double>())||std::abs(v.get<double>())>3000.)
            throw std::runtime_error("抓取后坐标无效");
    }
    const int min_height=intParam(arm,"min_height_mm",0,3000);
    const int max_height=intParam(arm,"max_height_mm",0,3000);
    if (max_height<min_height) throw std::runtime_error("跟踪高度上限不能低于下限");
    if (arm.at("post_custom").get<int>() && arm.at("post_h_mm").get<double>()<min_height)
        throw std::runtime_error("自定义回程 H 低于跟踪高度下限，请先调高回程 H 或改为回原点");
    intParam(arm,"grip_tolerance_ticks",0,500);
    intParam(arm,"grasp_speed",100,MaxSpeed);
    intParam(arm,"grasp_wrist_lift_ticks",-150,150);
    for (auto key:{"track_back_mm","track_left_mm","track_up_mm"}) {
        const auto& v=arm.at(key);
        if (!v.is_number()||!std::isfinite(v.get<double>())||std::abs(v.get<double>())>500||
            (std::string(key)=="track_back_mm"&&v.get<double>()<0))
            throw std::runtime_error("跟踪距离超出范围");
    }
    for (auto key:{"extension_mm","extension_deg","extension_z_mm"}) {
        const auto& v=arm.at(key);
        if (!v.is_number() || !std::isfinite(v.get<double>()) ||
            (std::string(key)=="extension_mm" && v.get<double>()<0.) ||
            (std::string(key)=="extension_deg" && std::abs(v.get<double>())>180.))
            throw std::runtime_error("飞机追踪偏移参数无效");
    }
}

std::vector<uint8_t> armGoals(const std::array<int,4>& ticks,
                              const std::optional<std::array<int,2>>& fixed,
                              int speed,int acceleration,bool include_gripper) {
    std::vector<uint8_t> goals{Acceleration,7};
    const int axes=fixed?(include_gripper?6:5):4;
    for (int i=0;i<axes;++i) {
        const int target=i<4?ticks[i]:(*fixed)[i-4];
        if (target<0||target>4095) throw std::runtime_error("舵机目标超出单圈位置范围");
        goals.insert(goals.end(),{uint8_t(i+1),uint8_t(acceleration),
            uint8_t(target),uint8_t(target>>8),0,0,uint8_t(speed),uint8_t(speed>>8)});
    }
    auto frame=packet(Broadcast,SyncWrite,goals);
    if (fixed) {
        std::vector<uint8_t> axes_torque{Torque,1};
        for (int id=1;id<=axes;++id) axes_torque.insert(axes_torque.end(),{uint8_t(id),1});
        auto torque=packet(Broadcast,SyncWrite,axes_torque);
        frame.insert(frame.end(),torque.begin(),torque.end());
    }
    return frame;
}

std::vector<uint8_t> armGripperGoal(int ticks,bool /*close*/) {
    return positionWrite(GripperId,ticks,MaxSpeed,MaxAcceleration);
}

struct ArmControl::Impl {
    const std::filesystem::path table_path;
    const std::string mavlink;
    const bool calibrated;
    const json landing;
    uint64_t xy_break=0;
    mutable std::mutex mutex;
    std::condition_variable changed;
    std::thread thread;
    std::atomic<uint64_t> lease{0};
    std::atomic<int> target_id{0};
    bool quit=false,enabled=false,verified=false;
    bool paused=false;
    bool gripper_commanded=false;
    ArmLookupResult frozen;
    uint64_t return_due=0;
    std::array<int,4> return_pose{};
    bool emergency=false,open_pending=false,open_sent=false;
    bool manual=false,grabbing=false,closed=false,auto_blocked=false;
    std::optional<HomeMotion> homing;
    bool startup_home=false;
    // Unset until the first successful tracking write of this session.
    std::optional<uint64_t> auto_ready_at;
    bool guardActive(uint64_t stamp) const {
        return enabled && !auto_blocked && !emergency && !launch.teaching && !recovery.teaching &&
               config.at("auto_grasp")==1 && config.at("auto_grasp_guard_ms")!=0 &&
               (!auto_ready_at || stamp<*auto_ready_at);
    }
    std::unique_ptr<Serial> bus;
    uint64_t generation=0,revision=0,not_before=0,tx=0,busy=0;
    Recovery recovery,launch;
    json jaw=nullptr;

    // Independent J6 command endpoints. Never edit the geometry or its workspace key.
    struct Endpoints { int close,open; };
    std::optional<Endpoints> jawOverride;
    std::string jawConfigError;
    int releaseDelayMs=200;
    std::string delayWarning;
    std::filesystem::path delayPath() const {return table_path.parent_path()/"arm-release-delay.json";}
    std::filesystem::path jawPath() const {return table_path.parent_path()/"arm-gripper.json";}

    std::optional<int> jawTarget(bool close) const {
        if(!model||!jawConfigError.empty()) return std::nullopt;
        if(jawOverride) return close?jawOverride->close:jawOverride->open;
        return close?model->gripperClose():model->gripperOpen();
    }

    json jawIdentity() const {
        auto axis=model->servos().at(GripperId-1);
        axis.erase("calibrated_limits");
        return axis;
    }

    Endpoints validateJaw(const json& body) const {
        const auto& axis=model->servos().at(GripperId-1);
        const auto get=[&](const char* key) {
            if(!body.contains(key)||!body.at(key).is_number_integer())
                throw std::runtime_error("请输入整数 ticks");
            const double v=body.at(key).get<double>();
            if(v<0||v>4095||v<axis.at("min_ticks").get<int>()||v>axis.at("max_ticks").get<int>())
                throw std::runtime_error("夹爪目标超出 J6 硬限位");
            return int(v);
        };
        Endpoints q{get("close_ticks"),get("open_ticks")};
        const auto c=model->gripperClose(),o=model->gripperOpen();
        Recovery::require(c&&o&&q.close!=q.open&&((q.close<q.open)==(*c<*o)),
                          "两端必须不同，并与原夹爪方向一致");
        return q;
    }

    void loadJaw() {
        jawOverride.reset();
        jawConfigError.clear();
        try {
            if(!model||!std::filesystem::exists(jawPath())) return;
            if(std::filesystem::file_size(jawPath())>4096) throw std::runtime_error("文件过大");
            const auto j=json::parse(readFile(jawPath().string()));
            Recovery::require(j.at("version")==1&&j.at("servo")==jawIdentity(),"J6 舵机配置不匹配");
            jawOverride=validateJaw(j);
        } catch(const std::exception& e) {
            jawConfigError=std::string("J6 独立设置无效，请重新保存或恢复默认值。")+e.what();
        }
    }

    json jawSettings() const {
        if(!model||!model->gripperClose()||!model->gripperOpen()) return nullptr;
        const auto& axis=model->servos().at(GripperId-1);
        return {{"key",model->workspace().at("key")},{"custom",bool(jawOverride)},
                {"error",jawConfigError},{"close_ticks",jawTarget(true).value_or(*model->gripperClose())},
                {"open_ticks",jawTarget(false).value_or(*model->gripperOpen())},
                {"default_close",*model->gripperClose()},{"default_open",*model->gripperOpen()},
                {"min",axis.at("min_ticks")},{"max",axis.at("max_ticks")}};
    }

    void saveJaw(const json& req,bool restore) {
        if(restore) {
            std::filesystem::remove(jawPath());
            jawOverride.reset();
        } else {
            const auto pair=validateJaw(req);
            json data={{"version",1},{"servo",jawIdentity()},
                       {"close_ticks",pair.close},{"open_ticks",pair.open}};
            atomicWrite(jawPath().string(),data.dump(2)+"\n");
            jawOverride=pair;
        }
        jawConfigError.clear();
    }
    Observation latest;
    json config;
    json result=json::object();
    std::shared_ptr<const ArmLookup> model;
    std::string serial_error,import_error,gripper_error;
    std::optional<std::array<int,4>> applied;
    std::optional<double> ready_to_write_ms,frame_to_write_ms;
    std::optional<double> level_command_pitch_deg;
    bool level_parking=false,level_home_target_sent=false;

    GraspLog log{table_path.parent_path()};
    std::atomic<uint64_t>* powerUntil=nullptr;
    struct Grip {
        std::string cycle,issue;
        int goal=0,actual=-1,hits=0,speed=MaxSpeed,acc=MaxAcceleration;
        uint64_t sampled=0,next=0,refresh=0,lastLog=0,started=0;
        bool monitor=false,repeat=false,allowed=false;
        unsigned writes=0;
    } grip;
    static constexpr uint64_t GripAge=180*Millisecond;
    int tolerance() const {return config.at("grip_tolerance_ticks").get<int>();}
    bool gripOK() const {
        return grip.monitor&&closed&&enabled&&verified&&!paused&&!emergency&&
            grip.hits>=3&&grip.issue.empty()&&nowNs()<grip.sampled+GripAge;
    }
    void record(const char* event,json info=json::object()) {
        info["event"]=event;info["cycle"]=grip.cycle;
        info["elapsed_ms"]=grip.started?(nowNs()-grip.started)/Millisecond:0;
        info["goal"]=grip.goal;info["tolerance"]=tolerance();
        info["actual"]=grip.actual<0?json(nullptr):json(grip.actual);
        info["position_ok"]=gripOK();info["issue"]=grip.issue;
        info["repeats"]=grip.writes;info["power_permitted"]=grip.allowed;
        if(applied)info["arm_command"]=*applied;
        if(latest.frame){info["frame"]=latest.frame;if(latest.posed)info["tag_mm"]=asJson(latest.tag);}
        log.push(std::move(info));
    }
    void revoke(){
        if(powerUntil) powerUntil->store(0);
        if(grip.allowed){grip.allowed=false;record("permission_revoked");}
    }
    void endGrip(const char* why){
        revoke();
        if(!grip.cycle.empty())record(why);
        grip=Grip{};
    }
    void invalidate(const std::string& reason){
        grip.hits=0;grip.actual=-1;grip.sampled=0;
        revoke();
        if(grip.issue!=reason){grip.issue=reason;record("read_invalid");}
    }
    std::string positionText() const {
        if(grip.cycle.empty())return "J6 等待抓取";
        if(!grip.issue.empty())return "J6 "+grip.issue+" · 禁止断电";
        if(!grip.sampled||nowNs()>=grip.sampled+GripAge)return "J6 无有效回读 · 禁止断电";
        return "J6 "+std::to_string(grip.actual)+" / "+std::to_string(grip.goal)+" ±"+
            std::to_string(tolerance())+(gripOK()?" · 位置达标，需目视确认":" · 位置未确认，禁止断电");
    }
    json gripState() const {
        return {{"cycle",grip.cycle},{"actual",grip.actual<0?json(nullptr):json(grip.actual)},
            {"goal",grip.cycle.empty()?json(nullptr):json(grip.goal)},{"tolerance",tolerance()},
            {"age_ms",grip.sampled?json((nowNs()-grip.sampled)/Millisecond):json(nullptr)},
            {"position_ok",gripOK()},{"message",positionText()},{"repeats",grip.writes},
            {"repeat_enabled",grip.repeat},{"log_error",log.failed.load()}};
    }
    bool sampleGrip(bool recheck=false){
        const uint64_t start=nowNs();
        if(grip.sampled&&start>=grip.sampled+GripAge)invalidate("回读过期");
        const bool before=gripOK();
        try {
            if(!bus||!grip.monitor||!closed||!enabled||!verified||paused||emergency)
                throw std::runtime_error("未在夹持");
            auto s=bus->readGrip();
            const auto& axis=model->servos().at(5);
            if(s[0]!=1||s[1]!=grip.goal)throw std::runtime_error("扭矩或目标不符");
            if(s[2]<axis.at("min_ticks").get<int>()||s[2]>axis.at("max_ticks").get<int>())
                throw std::runtime_error("位置超出硬限位");
            auto now=nowNs();
            if(now-start>40*Millisecond)throw std::runtime_error("回读超时");
            if(grip.sampled&&now>=grip.sampled+GripAge)invalidate("回读过期");
            auto open=jawTarget(false);
            if(!open||std::abs(*open-grip.goal)<=tolerance())
                throw std::runtime_error("容差包含张开位置");
            const bool inRange=std::abs(s[2]-grip.goal)<=tolerance();
            if(!inRange)grip.hits=0;
            else if(!grip.sampled||now-grip.sampled>=40*Millisecond)grip.hits=std::min(3,grip.hits+1);
            grip.sampled=now;grip.actual=s[2];grip.issue.clear();
            if(!gripOK())revoke();
            else if(grip.allowed&&powerUntil){
                if(powerUntil->load()<=now)revoke();
                else powerUntil->store(now+GripAge);
            }
            if(recheck||before!=gripOK()||now-grip.lastLog>=(now-grip.started<3000*Millisecond?40:1000)*Millisecond){
                record(recheck?"power_recheck":before!=gripOK()?(gripOK()?"position_ok":"position_lost"):"sample");
                grip.lastLog=now;
            }
        } catch(const std::exception& e){
            invalidate(e.what());
            if(recheck)record("power_read_failed");
        }
        grip.next=nowNs()+50*Millisecond;
        return gripOK();
    }
    void serviceGrip(){
        if(!grip.monitor||!closed||!enabled||!verified||emergency||paused||!bus)return;
        if(nowNs()<grip.next)return;
        sampleGrip();
        if(grip.repeat&&grip.issue.empty()&&nowNs()>=grip.refresh){
            try{
                bus->repeatGrip(grip.goal,grip.speed,grip.acc);
                ++grip.writes;
                grip.refresh=nowNs()+100*Millisecond;
            }catch(const std::exception& e){invalidate(e.what());}
        }
    }
    bool canRecover() const {
        return enabled&&verified&&!paused&&recovery.active&&!recovery.teaching&&!recovery.running()&&
            !recovery.forwardBlocked&&!emergency&&recovery.data.at("mode")=="semi"&&!recovery.semiPath().empty();
    }
    void allowPower(const json& req){
        auto deny=[&](const char* reason){
            record("power_denied",{{"reason",reason}});
            throw std::runtime_error(reason);
        };
        if(!powerUntil||!canRecover()||!gripOK()||grip.allowed)
            deny("禁止断电，请等待半自动回收和 J6 实测位置连续达标");
        if(req.value("grip_cycle","")!=grip.cycle||!req.value("visual_confirmed",false))
            deny("禁止断电，请在当前抓取轮次目视确认夹持后操作");
        if(!sampleGrip(true))deny("J6 复核失败，禁止子机断电");
        grip.repeat=false;grip.allowed=true;
        powerUntil->store(grip.sampled+GripAge);
        record("power_allowed",{{"visual_confirmed",true}});
    }

    bool xyGate(const Observation& obs,const json& settings,json* out=nullptr) const {
        if (!obs.frame||obs.matches!=1||!obs.posed||obs.approximate||
            obs.id!=settings.at("target_tag_id").get<int>()||!std::isfinite(cv::norm(obs.tag))) return false;
        const auto p=cameraToPad(landing,{obs.tag[0],obs.tag[1],obs.tag[2]});
        const auto target=landing.at("target_pad_mm").get<V3>();
        const double dx=p[0]-target[0],dy=p[1]-target[1];
        if (out) (*out)["xy_error_mm"]={dx,dy};
        const int limit=settings.at("xy_tolerance_mm");
        return std::abs(dx)<=limit&&std::abs(dy)<=limit;
    }

    Impl(const Config& cfg,const std::string& config_path,std::atomic<uint64_t>* power)
        : table_path(std::filesystem::path(config_path).parent_path()/"arm-runtime.json"),
          mavlink(cfg.j.at("landing").at("serial_device")),calibrated(cfg.calibrated),landing(cfg.j.at("landing")),config(cfg.j.at("arm")),powerUntil(power) {
        target_id=config.at("target_tag_id").get<int>();
        if (std::filesystem::exists(table_path)) try {model=load(table_path);}
        catch (const std::exception& e) {import_error=e.what();}
        loadJaw();
        try {
            if(std::filesystem::exists(delayPath()))
                releaseDelayMs=intParam(json::parse(readFile(delayPath().string())),"delay_ms",0,5000);
        } catch(const std::exception&) {
            delayWarning="保存的回程延时无效，已使用 200 ms，请重新保存";
        }
        launch.load(table_path.parent_path()/"arm-launch.json");
        recovery.load(table_path.parent_path()/"arm-recovery.json");
        thread=std::thread([this,cpu=cfg.control_cpu,bind=cfg.bind]{
            try {setupThread("apt-arm",cpu,bind,0);run();}
            catch (const std::exception& e) {
                std::lock_guard<std::mutex> lock(mutex);
                endGrip("worker_fault");serial_error=e.what();enabled=verified=false;quit=true;
            }
        });
    }

    ~Impl() {
        {std::lock_guard<std::mutex> lock(mutex);quit=true;++lease;}
        changed.notify_one();
        if (thread.joinable()) thread.join();
        endGrip("shutdown");
    }

    static std::shared_ptr<const ArmLookup> load(const std::filesystem::path& path) {
        if (std::filesystem::file_size(path)>64*1024*1024)
            throw std::runtime_error("生成的反向表过大");
        return std::make_shared<ArmLookup>(json::parse(readFile(path.string())));
    }

    ArmPose overviewHome() const {
        Recovery::require(model&&model->homeTicks()&&model->levelModel(),"工作流缺少水平标定原点");
        const auto& h=*model->homeTicks();
        const auto& axes=model->servos();
        ArmPose target{h[0],h[1],h[2],model->levelModel()->wrist(h[1],h[2]),model->fixed()[0]};
        const auto& bounds=axes.at(3).at("calibrated_limits");
        Recovery::require(target[3]>=bounds[0]&&target[3]<=bounds[1],"水平原点超出腕部标定范围");
        return Recovery::valid(target,axes);
    }

    void sendJaw(Serial& port,bool close,int speed=MaxSpeed,int acceleration=MaxAcceleration) {
        const auto q=jawTarget(close);
        if(!q) throw std::runtime_error("工作流缺少夹爪位置");
        const auto& axis=model->servos().at(GripperId-1);
        if(*q<axis.at("min_ticks")||*q>axis.at("max_ticks"))
            throw std::runtime_error("夹爪目标超出 J6 硬限位");
        jaw=nullptr;
        if(!close)endGrip("path_release");
        else if(grip.monitor){grip.speed=speed;grip.acc=acceleration;record("path_clamp");}
        port.moveGripper(*q,close,false,true,speed,acceleration);
        if(!launch.teaching&&!recovery.teaching&&recovery.active) closed=close;
        jaw=port.jawState();
    }

    void reset() {
        endGrip("reset");
        paused=false;
        recovery.reset();launch.reset();jaw=nullptr;
        ++generation;++lease;
        revision++;
        latest={};
        verified=false;
        gripper_commanded=false;
        frozen={};return_due=0;
        emergency=open_pending=open_sent=false;
        manual=grabbing=closed=auto_blocked=false;
        gripper_error.clear();
        homing.reset();startup_home=false;auto_ready_at.reset();
        level_command_pitch_deg.reset();
        level_parking=level_home_target_sent=false;
        result={{"stable_ms",0}};
        not_before=nowNs();
        changed.notify_one();
    }

    void run() {
        uint64_t consumed=0,state=std::numeric_limits<uint64_t>::max(),home_due=0;
        uint64_t level_due=0,valid_until=0;
        bool sent=false,level_sent=false,height_return=false;
        std::optional<ArmPose> level_command;
        uint64_t pausedAt=0,probeDue=0;
        int probeAxis=1,clean=0;
        std::string level_message;
        std::optional<ArmPoint> seed;
        std::optional<int> yaw;
        std::deque<std::pair<uint64_t,ArmPoint>> history;
        uint64_t stable_since=0,last_xy_break=0;
        std::optional<ArmPoint> last_request;
        ArmLookupResult boundary;
        std::unique_lock<std::mutex> lock(mutex);
        auto updated=[&]{return quit||state!=generation||revision!=consumed;};
        while (!quit) {
            const auto wake_at=level_due?level_due:home_due;
            if (wake_at) {
                const auto now=nowNs();
                if (now<wake_at) changed.wait_for(lock,std::chrono::nanoseconds(wake_at-now),updated);
            } else changed.wait(lock,updated);
            if (quit) break;
            if (state!=generation) {
                state=generation;bus.reset();seed.reset();yaw.reset();sent=false;home_due=0;
                level_due=valid_until=0;level_sent=height_return=false;
                pausedAt=probeDue=0;probeAxis=1;clean=0;
                history.clear();stable_since=0;last_request.reset();boundary={};
                level_command.reset();level_message.clear();
            }
            const bool retreat=emergency;
            const auto current=(startup_home||launch.teaching||retreat||frozen.ticks)?Observation{}:latest;
            consumed=revision;
            auto lookup=model;
            auto settings=config;
            bool drive=enabled;
            const auto serial_epoch=lease.load();
            const auto resume=not_before;
            lock.unlock();
            try {
                if (drive&&!bus) {
                    const auto device=settings.at("serial_device").get<std::string>();
                    if (!availablePort(device,mavlink)) throw std::runtime_error("所选机械臂串口不可用");
                    bus=std::make_unique<Serial>(device,settings.at("serial_baud"));
                    bus->verify(lookup->servos(),[&]{return lease.load()==serial_epoch;});
                    lock.lock();
                    if (state!=generation) continue;
                    verified=true;
                    lock.unlock();
                }
                if (!lookup) {lock.lock();continue;}
                const auto& home=lookup->homeTicks();
                const auto& level=lookup->levelModel();
                const int id=settings.at("target_tag_id");
                const uint64_t max_age=settings.at("max_age_ms").get<int>()*Millisecond;
                const uint64_t started=nowNs();
                const bool fresh=current.stamp<=started&&started-current.stamp<max_age;
                json next={{"in_range",nullptr}};
                if (current.frame) {
                    next["frame_id"]=current.frame;
                    next["frame_stamp_ns"]=current.stamp;
                }
                ArmLookupResult solution,exact;
                bool visible=false,can_grasp=false,limited=false,slow=false,blocked=false;
                const int min_height=settings.at("min_height_mm"),max_height=settings.at("max_height_mm");
                // Once triggered, finish sending the level home trajectory even
                // if the next frame is missing or crosses back above the limit.
                if (height_return&&!retreat) blocked=true;
                else if (!current.frame||current.id!=id||current.matches==0) next["message"]="等待目标 Tag "+std::to_string(id);
                else if (current.matches!=1) next["message"]="同一帧发现多个目标 Tag";
                else if (!fresh) next["message"]="视觉帧已过期";
                else if (!current.posed||current.approximate) next["message"]="目标缺少已标定的相机位姿";
                else if (!std::isfinite(current.margin)||current.margin<settings.at("min_margin").get<int>())
                    next["message"]="Tag 决策裕量低于设置值";
                else if (!std::isfinite(cv::norm(current.tag))||cv::norm(current.tag)>1e5)
                    next["message"]="无效目标坐标";
                else {
                    visible=true;
                    const auto begin=nowNs();
                    exact=lookup->query(current.tag,yaw,seed,ArmPoint(
                        settings.at("extension_mm").get<double>(),settings.at("extension_deg").get<double>(),
                        settings.at("extension_z_mm").get<double>()));
                    can_grasp=lookup->reachable(exact);
                    const ArmPoint gap(settings.at("track_back_mm").get<double>(),settings.at("track_left_mm").get<double>(),
                                       settings.at("track_up_mm").get<double>());
                    const auto target=lookup->trackingPoint(exact.target_camera.value_or(current.tag),gap);
                    if (exact.target_camera) solution=lookup->query(target,yaw,exact.offset?exact.offset:seed,ArmPoint(0,0,0));
                    const auto heightAllowed=[min_height,max_height](const ArmLookupResult& r){
                        return r.uvh && ArmLookup::trackingHeightAllowed((*r.uvh)[2],min_height,max_height);
                    };
                    blocked=!heightAllowed(exact)||!heightAllowed(solution);
                    if (blocked) {
                        visible=can_grasp=false;
                        solution.ticks.reset();
                        next["target_uvh_mm"]=asJson(solution.uvh);
                    } else if (!lookup->reachable(solution)) {
                        limited=true;
                        if (!last_request||cv::norm(*last_request-target)>2.) {
                            const auto prior=boundary.target_camera;
                            boundary=lookup->nearest(target,yaw,boundary,min_height,max_height);
                            last_request=target;
                            if (prior&&boundary.target_camera&&cv::norm(*prior-*boundary.target_camera)>1.)
                                last_request.reset();
                        }
                        solution=boundary;
                    } else {last_request.reset();boundary=solution;}

                    // Count distinct camera timestamps only, never servo timer ticks.
                    if (!history.empty()&&(current.stamp<history.back().first||current.stamp-history.back().first>=max_age)) {
                        history.clear();stable_since=0;
                    }
                    if (history.empty()||current.stamp!=history.back().first)
                        history.emplace_back(current.stamp,current.tag);
                    while (history.size()>2&&current.stamp-history[1].first>=100*Millisecond) history.pop_front();
                    auto dt=current.stamp-history.front().first;
                    if (dt>=80*Millisecond&&history.size()>=3) {
                        auto v=lookup->aligned(current.tag-history.front().second)*(1e9/dt);
                        double h=std::hypot(v[0],v[1]),z=std::abs(v[2]);
                        next["horizontal_mm_s"]=h;next["vertical_mm_s"]=z;
                        slow=h<=settings.at("horizontal_mm_s").get<int>()&&z<=settings.at("vertical_mm_s").get<int>();
                    }
                    next["lookup_ms"]=(nowNs()-begin)/1e6;
                    next["tag_xyz_mm"]=asJson(current.tag);
                    next["margin"]=current.margin;
                    next["reprojection_error_px"]=current.error;
                }
                lock.lock();
                if (state!=generation) continue;
                const auto now=nowNs();
                visible=visible&&current.published>=resume&&now-current.stamp<max_age;
                if (emergency!=retreat) continue;
                // A taught pose may not admit a level wrist. Send the tracking
                // origin directly before enabling the level planner or grasp logic.
                if (startup_home) {
                    if (now<home_due) continue;
                    const auto& axes=lookup->servos();
                    const auto target=overviewHome();
                    const auto actual=Recovery::current(bus->homePositions(),axes);
                    for(int i=0;i<5;++i)bus->prepareAxis(i+1,axes.at(i));
                    const int speed=settings.at("speed"),acc=settings.at("acceleration");
                    if(!bus->trySend(levelGoals(actual,target,speed,acc,true))){
                        ++busy;home_due=now+LevelPeriod;continue;
                    }
                    ++tx;applied=std::array<int,4>{target[0],target[1],target[2],target[3]};
                    ready_to_write_ms.reset();frame_to_write_ms.reset();
                    // Track from the commanded pose without polling for arrival.
                    level_command=target;
                    level_sent=true;yaw=target[0];seed.reset();
                    level_command_pitch_deg=0;
                    startup_home=false;home_due=0;
                    latest={};not_before=nowNs();level_due=not_before+max_age;
                    stable_since=0;history.clear();
                    result={{"stable_ms",0},{"message","已下发五轴原点，等待新目标"}};
                    continue;
                }
                // One read per cycle. On a fault suspend motion and timers. Never
                // enable torque here or resume a displaced arm from stale goals.
                auto& recovery=launch.teaching?launch:this->recovery;
                if(drive&&verified&&level_sent&&level_command&&!recovery.teaching) {
                    if(paused && now<probeDue) {level_due=probeDue;continue;}
                    if(paused && now-pausedAt>2000*Millisecond)
                        throw std::runtime_error("保护未安全恢复，请检查后重启追踪："+serial_error);
                    if(now>=probeDue) {
                        try {
                            if(paused) {
                                for(int i=1;i<=5;++i) bus->checkAxis(i,&*level_command);
                                if(++clean>=3) {
                                    auto delay=nowNs()-pausedAt;
                                    if(return_due) return_due+=delay;
                                    if(recovery.hold) recovery.hold+=delay;
                                    paused=false;serial_error.clear();
                                    std::fprintf(stderr,"arm: verified recovery after %llu ms\n",(unsigned long long)(delay/Millisecond));
                                }
                            } else {
                                bus->checkAxis(probeAxis);
                                probeAxis=probeAxis%5+1;
                            }
                        } catch(const std::runtime_error& e) {
                            if(!paused) {
                                if(grip.monitor)invalidate("五轴保护暂停");
                                pausedAt=now;paused=true;manual=false;stable_since=0;history.clear();
                                std::fprintf(stderr,"arm: paused: %s\n",e.what());
                            }
                            clean=0;serial_error=std::string("暂停运动，核对五轴：")+e.what();
                        }
                        probeDue=now+(paused?40:10)*Millisecond;
                        if(paused) {level_due=probeDue;continue;}
                    }
                }
                if (drive&&verified&&!retreat&&(recovery.active||recovery.teaching||
                    (closed&&return_due&&now>=return_due&&recovery.custom()))) {
                    if (!recovery.active) {
                        const auto requested=recovery.phase=="connecting"?recovery.slot:std::string{};
                        recovery.begin(lookup->servos());
                        if(grip.monitor) record("recovery",{{"mode",recovery.data.at("mode")}});
                        if(!requested.empty()) recovery.pickup(requested,lookup->servos(),*bus,true);
                    }
                    level_parking=level_home_target_sent=false;
                    level_due=home_due=0;
                    if(recovery.overview&&recovery.phase=="opening") {
                        if(now<recovery.due){level_due=recovery.due;continue;}
                        // Use the taught target latched at pickup. No second move to home.
                        const auto from=Recovery::current(bus->goals(),lookup->servos());
                        const auto frame=levelGoals(from,recovery.park,settings.at("speed"),
                                                    settings.at("acceleration"),true);
                        if(!bus->trySend(frame)){
                            if(nowNs()>recovery.due+100*Millisecond)
                                throw std::runtime_error("串口忙，未能下发释放后姿态");
                            level_due=nowNs()+Millisecond;
                            continue;
                        }
                        ++tx;
                        enabled=false;reset();
                        launch.message="已下发释放后姿态，请确认实际位置";
                        continue;
                    }
                    const bool repeat=!recovery.teaching&&!recovery.forwardBlocked&&
                        recovery.data.at("mode")!="manual"&&level_sent&&level_command;
                    if ((recovery.running()||repeat)&&now>=recovery.due) {
                        try {
                            if(repeat) recovery.sentPose=level_command;
                            if(recovery.running()) {
                                recovery.step(*bus,lookup->servos(),now,[&](bool close,int speed,int acceleration){
                                    sendJaw(*bus,close,speed,acceleration);
                                });
                                if(!recovery.teaching&&recovery.goal.is_array()) level_command=recovery.goal.get<ArmPose>();
                            } else {
                                bus->trySend(levelGoals(*level_command,*level_command,recovery.holdSpeed,recovery.holdAcceleration,true));
                            }
                            if(repeat&&!recovery.running()) recovery.due=now+LevelPeriod;
                        }
                        catch(const std::exception& e){endGrip("recovery_fault");recovery.forwardBlocked=true;recovery.cancel(e.what());}
                    }
                    if(recovery.running()||(repeat&&!recovery.forwardBlocked)) level_due=recovery.due;
                    serviceGrip();
                    result={{"message",recovery.message},{"post_state","recovery"}};
                    continue;
                }
                if (!visible) {history.clear();last_request.reset();boundary={};}
                if (retreat) {
                    settings["speed"]=MaxSpeed;
                    settings["acceleration"]=MaxAcceleration;
                }
                if (blocked&&drive&&level&&!height_return) {
                    level_due=0;
                    valid_until=0;
                    height_return=true;
                }
                next["height_blocked"]=blocked;
                const bool aligned_yaw=visible&&yawGate(current,*lookup,settings);
                // Invalidate the timer even if the worker skipped an out-of-window frame.
                const bool xy_ok=visible&&xyGate(current,settings)&&xyGate(latest,settings);
                if (last_xy_break!=xy_break) stable_since=0;
                last_xy_break=xy_break;
                // A frame captured during startup cannot count, even if processed later.
                const bool counting=drive&&verified&&level&&!retreat&&!paused&&!auto_blocked&&
                    !recovery.teaching&&!guardActive(current.stamp);
                if (!counting||!aligned_yaw||!can_grasp||!slow||!xy_ok) stable_since=0;
                else if (!stable_since) stable_since=current.stamp;
                const auto stable=stable_since?(current.stamp-stable_since)/Millisecond:0;
                next["stable_ms"]=stable;
                next["exact_reachable"]=visible&&can_grasp;
                if (!frozen.ticks&&(!visible||!can_grasp)) grabbing=false;
                const bool automatic=counting&&settings.at("auto_grasp").get<int>()&&stable_since&&
                    stable>=uint64_t(settings.at("stable_ms").get<int>());
                if (drive&&verified&&level&&visible&&can_grasp&&!frozen.ticks&&!closed&&gripper_error.empty()
                    &&jawTarget(true)&&aligned_yaw&&(manual||automatic)
                    &&(latest.frame==current.frame||yawGate(latest,*lookup,settings))) {
                    grabbing=auto_blocked=true;
                    frozen=exact;
                    endGrip("new_cycle");
                    grip.started=nowNs();
                    grip.cycle=std::to_string(grip.started);
                    grip.goal=*jawTarget(true);
                    record("trigger",{{"automatic",!manual},{"locked_frame",current.frame},{"locked_tag_mm",asJson(current.tag)},
                        {"target_ticks",*exact.ticks},{"stable_ms",stable},{"post_wait_ms",settings.at("post_wait_ms")}});
                }
                manual=false;
                const bool locked=frozen.ticks.has_value()&&!retreat;
                const bool returning=locked&&return_due&&now>=return_due;
                if (returning) {
                    settings["speed"]=settings.at("post_speed");
                } else if (locked) {
                    solution=frozen;limited=false;visible=true;
                    settings["speed"]=settings.at("grasp_speed");
                }
                if (visible) {
                    next["target_camera_mm"]=asJson(solution.target_camera);
                    next["target_arm_mm"]=asJson(solution.target_arm);
                    next["target_uvh_mm"]=asJson(solution.uvh);
                    next["in_range"]=bool(solution.ticks);
                    next["proposed_ticks"]=solution.ticks?json(*solution.ticks):json(nullptr);
                    next["message"]=solution.reason;
                }
                bool track=solution.ticks&&visible;
                bool issued=false,at_target=false;
                if (visible&&home) {
                    valid_until=current.stamp+max_age;
                    if (!level) home_due=valid_until;
                }
                if (drive&&verified&&level) {
                    const auto& wristAxis=lookup->servos().at(3);
                    const auto limits=returning
                        ?std::array<int,2>{wristAxis.at("min_ticks").get<int>(),wristAxis.at("max_ticks").get<int>()}
                        :wristAxis.at("calibrated_limits").get<std::array<int,2>>();
                    auto motion=*level;
                    if (locked&&!returning&&track) {
                        // ID4 decreases for upward pitch. Keep both ends inside calibrated travel.
                        const int end=(*solution.ticks)[3];
                        const int start=level_command?level->wrist((*level_command)[1],(*level_command)[2]):end;
                        const int lift=settings.at("grasp_wrist_lift_ticks");
                        const int room=lift>=0?std::min(start,end)-limits[0]:limits[1]-std::max(start,end);
                        motion.wrist_zero-=std::clamp(lift,-std::max(0,room),std::max(0,room));
                    }
                    if (track) {
                        const int wrist=motion.wrist((*solution.ticks)[1],(*solution.ticks)[2]);
                        if (wrist<limits[0]||wrist>limits[1]) {
                            track=false;
                            next["in_range"]=false;
                            next["message"]="目标超出水平腕部行程";
                        } else {
                            (*solution.ticks)[3]=wrist;
                            next["proposed_ticks"]=*solution.ticks;
                            valid_until=current.stamp+max_age;
                        }
                    }
                    const bool park=retreat||returning||blocked||(!track&&now>=std::max(resume+max_age,valid_until));
                    if (retreat&&!level_parking) level_due=0;
                    const bool send_home=park&&(retreat||returning||blocked||revision==consumed);
                    level_parking=park;
                    if (!park) level_home_target_sent=false;
                    if (now>=level_due) {
                        const int speed=settings.at("speed"),acceleration=settings.at("acceleration");
                        const int step=std::min(MaxWaypointStep,int(speed*LevelPeriod/(1000*Millisecond)));
                        const auto period=uint64_t(step)*1000*Millisecond/speed;
                        level_due=(now-level_due<period?level_due:now)+period;
                        if (!level_command&&(track||send_home)) {
                            for (size_t i=0;i<ArmPose{}.size();++i) bus->prepareAxis(int(i)+1,lookup->servos().at(i));
                            level_command=bus->homePositions();
                            if (std::any_of(level_command->begin(),level_command->end(),[](int q){return q>4095;}))
                                throw std::runtime_error("机械臂初始位置超出舵机单圈范围");
                        }
                        level_message.clear();
                        const bool fresh_target=track&&(locked||nowNs()-current.stamp<max_age);
                        if (level_command&&(fresh_target||send_home)) {
                            const auto ticks=fresh_target?*solution.ticks:(returning?return_pose:*home);
                            const ArmPose target{ticks[0],ticks[1],ticks[2],motion.wrist(ticks[1],ticks[2]),lookup->fixed()[0]};
                            const auto waypoint=armLevelStep(motion,*level_command,target,limits,step);
                            if (!waypoint) level_message="无法在腕部行程内保持末端水平";
                            else if (!retreat||!level_sent||*waypoint!=*level_command) {
                                const auto frame=levelGoals(*level_command,*waypoint,speed,acceleration,true);
                                if (bus->trySend(frame)) {
                                    const auto written=nowNs();
                                    if (!auto_ready_at&&fresh_target&&!park&&!locked&&!retreat)
                                        auto_ready_at=written+uint64_t(settings.at("auto_grasp_guard_ms").get<int>())*Millisecond;
                                    level_command=waypoint;level_sent=true;
                                    yaw=(*waypoint)[0];
                                    level_command_pitch_deg=level->errorTicks(*waypoint)*level->degrees_per_tick;
                                    ++tx;
                                    applied=std::array<int,4>{(*waypoint)[0],(*waypoint)[1],(*waypoint)[2],(*waypoint)[3]};
                                    if (park) {
                                        ready_to_write_ms.reset();frame_to_write_ms.reset();seed.reset();
                                    } else {
                                        seed=solution.offset;
                                        if(current.frame) {
                                            ready_to_write_ms=(written-current.published)/1e6;
                                            frame_to_write_ms=(written-current.stamp)/1e6;
                                        }
                                    }
                                } else ++busy;
                            }
                            issued=fresh_target&&waypoint&&level_sent&&*level_command==*waypoint;
                            at_target=issued&&*level_command==target;
                            if (park) level_home_target_sent=level_sent&&*level_command==target;
                        } else if(level_sent&&level_command&&!retreat&&!park) {
                            if(bus->trySend(levelGoals(*level_command,*level_command,speed,acceleration,true))) ++tx;
                            else ++busy;
                        }
                    }
                    if (!level_message.empty()) next["message"]=level_message;
                    else if (track) next["message"]="正在发送水平追踪目标";
                    else if (park) next["message"]=level_home_target_sent?"已发出原点目标，等待可追踪目标":"正在发送水平回程目标";
                } else if (drive&&verified&&track) {
                    if (home) home_due=current.stamp+max_age;
                    auto first=sent?std::nullopt:std::optional<std::array<int,2>>(lookup->fixed());
                    // Legacy tables without home send J6 once. Preserve the original
                    // open/close intent, leaving fixed_ticks untouched for IK checks.
                    if(first&&!home&&!gripper_commanded&&jawOverride) {
                        const int ref=(*first)[1];
                        const bool close=std::abs(ref-*lookup->gripperClose())<std::abs(ref-*lookup->gripperOpen());
                        (*first)[1]=*jawTarget(close);
                    }
                    auto frame=armGoals(*solution.ticks,first,settings.at("speed"),settings.at("acceleration"),
                                        !home&&!gripper_commanded);
                    if (bus->trySend(frame)) {
                        const auto written=nowNs();
                        issued=true;++tx;applied=solution.ticks;sent=true;homing.reset();
                        yaw=(*solution.ticks)[0];seed=solution.offset;
                        ready_to_write_ms=(written-current.published)/1e6;
                        frame_to_write_ms=(written-current.stamp)/1e6;
                        next["message"]="正在开环追踪";
                    } else {++busy;next["message"]="串口发送队列忙，跳过本帧";}
                } else if (drive&&verified&&home&&!visible) {
                    if (homing) {
                        if (home_due&&now>=home_due&&revision==consumed) {
                            homing->update(bus->homePositions());
                            home_due=homing->reached||now>=homing->deadline?0:now+HomePoll;
                        }
                    } else {
                        if (!home_due) home_due=resume+max_age;
                        // Let a newer observation take precedence over an expiring deadline.
                        if (now>=home_due&&revision==consumed) {
                            const HomeTicks target{(*home)[0],(*home)[1],(*home)[2],(*home)[3],lookup->fixed()[0]};
                            const auto actual=bus->homePositions();
                            const int speed=settings.at("speed").get<int>();
                            const int acceleration=settings.at("acceleration").get<int>();
                            bus->returnHome(target,lookup->servos(),speed,acceleration);
                            int distance=0;
                            for (size_t i=0;i<target.size();++i) distance=std::max(distance,std::abs(target[i]-actual[i]));
                            const auto start=nowNs();
                            const auto travel=uint64_t(distance)*1000*Millisecond/speed;
                            const auto ramp=uint64_t(speed)*1000*Millisecond/(100*acceleration);
                            homing=HomeMotion{target,actual,start+travel+ramp+HomeSettle,false,{}};
                            home_due=start+HomePoll;
                            ++tx;applied=home;sent=true;
                            ready_to_write_ms.reset();frame_to_write_ms.reset();
                            yaw=(*home)[0];seed.reset();
                        }
                    }
                    if (homing) {
                        if (homing->reached) next["message"]="已回原点，等待可追踪目标";
                        else if (!home_due) next["message"]="回原点未到位，检查 ID "+homing->pending_axes;
                        else next["message"]="正在回原点";
                    }
                } else if (!drive&&solution.ticks) {
                    yaw=(*solution.ticks)[0];seed=solution.offset;
                }
                if (retreat&&open_pending) {
                    open_pending=false;
                    try {
                        auto goal=jawTarget(false);
                        if (!goal) throw std::runtime_error("工作流缺少松开位置");
                        bus->moveGripper(*goal,false,open_sent);
                        gripper_error.clear();
                    } catch (const std::exception& e) {
                        gripper_error=std::string("急停开爪未确认，继续回程。")+e.what();
                    }
                }
                if (grabbing&&!closed&&issued&&locked) {
                    try {
                        if(!jawOverride) bus->prepareAxis(GripperId,lookup->servos().at(GripperId-1));
                        if (!emergency) {
                            bus->moveGripper(*jawTarget(true),true,false,bool(jawOverride));
                            closed=gripper_commanded=auto_blocked=true;
                            grip.monitor=grip.repeat=true;grip.refresh=nowNs()+100*Millisecond;
                            record("close_ack");
                        }
                    } catch (const std::exception& e) {
                        // A failed close may already have reached ID 6. Keep release available.
                        record("close_error",{{"error",e.what()}});
                        grabbing=false;return_due=nowNs();
                        auto_blocked=gripper_commanded=true;
                        gripper_error=std::string("收紧未确认，请点击松开。")+e.what();
                    }
                }
                next["boundary"]=limited;
                if (drive&&visible) {
                    if (grabbing&&closed) next["message"]="精确跟踪 · 夹爪收紧指令已确认";
                    else if (grabbing) next["message"]="正在伸向精确位置";
                    else if (limited) next["message"]=track?"目标越界，跟踪最近可达点":"目标越界，保持上次指令";
                    else if (!can_grasp) next["message"]="保持跟踪距离 · 精确点不可达";
                }
                if (locked) {
                    if (!return_due&&at_target&&closed){
                        return_due=nowNs()+uint64_t(settings.at("post_wait_ms").get<int>())*Millisecond;
                        record("extension_sent");
                    }
                    next["exact_reachable"]=false;
                    next["post_state"]=returning?(level_home_target_sent?"done":"returning"):(return_due?"holding":"extending");
                    next["message"]=returning?(level_home_target_sent?"已下发抓取后姿态，跟踪锁定":"正在水平返回设定姿态"):
                        (return_due?"精确点指令已发送，停留中":"抓取点已锁定，正在伸出");
                    if (return_due>now) next["remaining_ms"]=(return_due-now)/Millisecond;
                }
                if (blocked) {
                    if (level_home_target_sent) height_return=false;
                    next["message"]="高度保护（允许 "+std::to_string(min_height)+"–"+std::to_string(max_height)+" mm）"+
                        (!drive?" · 已禁止跟踪":level_home_target_sent?" · 已发送原点指令":" · 正在水平回原点");
                }
                if (retreat) next["message"]=level_home_target_sent?"急停锁定 · 已发送原点指令":"急停锁定 · 正在水平回程";
                serviceGrip();
                result=std::move(next);
            } catch (const std::exception& e) {
                if (!lock.owns_lock()) lock.lock();
                if (state==generation) {
                    if(!grip.cycle.empty())record("arm_fault",{{"error",e.what()}});
                    endGrip("stop_fault");
                    enabled=verified=paused=false;startup_home=false;homing.reset();recovery.reset();launch.reset();bus.reset();serial_error=e.what();
                    std::fprintf(stderr,"arm stopped: %s\n",e.what());
                    ++generation;++lease;
                }
            }
        }
    }
};

ArmControl::ArmControl(const Config& config,const std::string& path,std::atomic<uint64_t>* power):impl_(std::make_unique<Impl>(config,path,power)) {}
ArmControl::~ArmControl()=default;

static Observation observeTarget(const Result& r,uint64_t published,int id) {
    Observation sample;
    sample.id=id;
    sample.frame=r.meta.id;
    sample.stamp=r.meta.monotonic&&r.meta.driver_ns&&r.meta.driver_ns<=published?r.meta.driver_ns:r.meta.decoded_ns;
    sample.published=published;
    for (size_t i=0;i<r.count;++i) if (const auto& tag=r.tags[i];tag.id==sample.id) {
        ++sample.matches;
        sample.posed=tag.has_pose&&tag.translation[2]>0;
        sample.approximate=tag.approximate;
        sample.tag=tag.translation;
        const auto body=aircraftPose(tag).camera_body;
        sample.forward=body*ArmPoint(1,0,0);
        sample.right=body*ArmPoint(0,1,0);
        sample.margin=tag.margin;
        sample.error=tag.error;
    }
    return sample;
}

json ArmControl::targetPacket(const Result& r,uint64_t now,uint64_t& expires) const {
    const auto& d=*impl_;
    std::lock_guard<std::mutex> lock(d.mutex);
    const auto obs=observeTarget(r,now,d.config.at("target_tag_id").get<int>());
    expires=obs.stamp+uint64_t(d.config.at("max_age_ms").get<int>())*Millisecond;
    json out={{"frame_id",obs.frame},{"stamp_ns",obs.stamp},{"tag_id",obs.id},
              {"valid",false},{"tag_xyz_mm",nullptr},{"yaw_error_deg",nullptr},{"yaw_ok",false}};
    if (obs.matches!=1||!obs.posed||obs.approximate||!std::isfinite(cv::norm(obs.tag))||
        !obs.stamp||obs.stamp>now||now>=expires) return out;
    out["tag_xyz_mm"]=asJson(obs.tag);
    if (d.model) out["yaw_ok"]=yawGate(obs,*d.model,d.config,&out);
    out["valid"]=out["yaw_error_deg"].is_number();
    return out;
}

void ArmControl::submit(const Result& r,uint64_t published) {
    auto& d=*impl_;
    const auto sample=observeTarget(r,published,d.target_id.load(std::memory_order_relaxed));
    {std::lock_guard<std::mutex> lock(d.mutex);if (!d.model) return;
        if (!d.xyGate(sample,d.config)) ++d.xy_break;
        d.latest=sample;++d.revision;}
    d.changed.notify_one();
}

bool ArmControl::launchActive() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->launch.teaching;
}

json ArmControl::recovery(const json& req,std::atomic<bool>* ready) {
    auto& d=*impl_;
    std::lock_guard<std::mutex> lock(d.mutex);
    const bool launch=req.value("launch",false);
    auto& r=launch?d.launch:d.recovery;
    const auto op=req.at("op").get<std::string>();
    if(op!="status"&&d.enabled&&launch!=d.launch.teaching)
        throw std::runtime_error("其他模块正在控制机械臂，请先停止");
    if(!launch&&op=="park")throw std::runtime_error("仅子机释放可设置收回点");
    if(launch&&(op=="mode"||op=="forward"||op=="recover"))throw std::runtime_error("无效操作");
    if(op=="childPowerOff") {
        if(launch)throw std::runtime_error("断电仅用于回收");
        d.allowPower(req);
    }
    if(op=="saveReleaseDelay") {
        Recovery::require(launch&&!r.running()&&(r.phase=="idle"||(r.overview&&r.phase=="waiting")),
                          "请在待机或等待释放时保存延时");
        const int delay=intParam(req,"delay_ms",0,5000);
        atomicWrite(d.delayPath().string(),json{{"delay_ms",delay}}.dump()+"\n");
        d.releaseDelayMs=delay;
        d.delayWarning.clear();
    }
    if(launch&&r.phase!="idle"&&op!="saveReleaseDelay"&&op!="status"&&op!="cancel"&&op!="positioned"&&op!="fly"&&op!="releaseHome")
        throw std::runtime_error("放飞流程进行中，请先停止下发");
    if(op=="protectionSnapshot"||op=="writeProtection") {
        if(d.enabled||d.quit||d.bus||r.teaching||!d.model)
            throw std::runtime_error("请停止追踪和示教，等待串口释放并确认工作流已导入");
        const auto device=d.config.at("serial_device").get<std::string>();
        if(!availablePort(device,d.mavlink)) throw std::runtime_error("机械臂串口不可用");
        Serial port(device,d.config.at("serial_baud"));
        return op=="writeProtection"?port.writeProtection(req):port.protectionSnapshot();
    }
    const bool jawEdit=op=="jawSave"||op=="jawReset"||op=="jawTest";
    if(jawEdit) {
        Recovery::require(d.model&&!d.enabled&&!d.quit&&!d.recovery.teaching&&!d.launch.teaching
            &&!d.recovery.running()&&!d.launch.running(),"请先停止跟踪、示教和放飞，等待机械臂待机");
        Recovery::require(req.contains("expected")&&req.at("expected")==d.jawSettings()&&!req.at("expected").is_null(),
                          "夹爪设置或工作流已改变，请重新读取后操作");
        if(op!="jawTest") {
            d.saveJaw(req,op=="jawReset");
            return {{"jaw_settings",d.jawSettings()}};
        }
        d.validateJaw(req);
    }
    if((op=="teach"||op=="jaw")&&!d.jawConfigError.empty()) throw std::runtime_error(d.jawConfigError);
    if(op=="captureReleasePose"){
        Recovery::require(launch&&d.model&&d.enabled&&!d.quit&&r.teaching&&r.active&&
                          d.verified&&d.bus&&!d.paused&&!d.emergency&&!r.running()&&r.phase=="idle",
                          "请先进入释放控制，等待五轴就绪并停稳");
        r.captureReleasePose(d.model->workspace().at("key"),d.model->servos(),*d.bus);
    } else if(op=="overviewPickup") {
        Recovery::require(launch&&!d.quit&&d.model&&!r.running()&&r.phase=="idle"&&
            (!d.enabled||(r.teaching&&r.active&&d.verified&&d.bus&&!d.paused&&!d.emergency)),
            "请停止其他动作，确认放飞控制空闲");
        Recovery::require(d.jawTarget(false)&&d.jawTarget(true),"请检查夹爪设置");
        Recovery::require(!r.mismatch(d.model->workspace().at("key")),"工作流已变更，请检查放飞轨迹");
        Recovery::require(r.releaseReady(d.model->workspace().at("key"),d.model->servos()),
                          "请先在子机释放页采集有效的释放后姿态");
        const auto name=req.at("name").get<std::string>();
        Recovery::require(!name.empty()&&r.data.at("paths").contains(name),"请选择已保存的放飞轨迹");
        if(!d.enabled) {
            Recovery::require(availablePort(d.config.at("serial_device"),d.mavlink),"机械臂串口不可用");
            d.reset();r.signal=ready;d.serial_error.clear();r.teaching=true;d.enabled=true;
            r.slot=name;r.phase="connecting";r.overview=true;r.message="正在核对舵机";
        } else r.pickup(name,d.model->servos(),*d.bus,true);
        ++d.revision;d.changed.notify_one();
    } else if(op=="teach"){
        if(d.enabled||d.quit||!d.model||!availablePort(d.config.at("serial_device"),d.mavlink))
            throw std::runtime_error("请停止跟踪，确认工作流和串口");
        d.reset();if(launch)r.signal=ready;d.serial_error.clear();r.teaching=true;d.enabled=true;
    } else if(op!="status"&&op!="saveReleaseDelay"&&op!="childPowerOff"){
        if(!d.model) throw std::runtime_error("请先导入工作流");
        if(launch&&(op=="pickup"||op=="positioned"||op=="fly"||op=="releaseHome")){
            Recovery::require(r.teaching&&r.active&&d.verified&&d.bus&&!d.paused&&!d.emergency&&!r.running(),"请先进入释放控制并等待就绪");
            Recovery::require(r.data.at("key")==d.model->workspace().at("key"),"工作流已变更");
            if(op=="pickup"){
                Recovery::require(d.jawTarget(false)&&d.jawTarget(true),"缺少夹爪配置");
                r.pickup(req.at("name").get<std::string>(),d.model->servos(),*d.bus);
            }else if(op=="releaseHome") {
                const int delay=req.contains("delay_ms")?intParam(req,"delay_ms",0,5000):d.releaseDelayMs;
                // Retain the existing releaseHome wire operation for both web clients.
                r.releaseToPose(req,d.model->servos(),delay,[&]{
                    const int target=d.jawTarget(false).value();
                    d.jaw=nullptr;
                    d.bus->openImmediately(target);
                    const auto sent=nowNs();
                    // Verify the commanded registers only. No J6 arrival polling.
                    d.bus->moveGripper(target,false,true);
                    return sent;
                });
            }else r.confirmLaunch(req,[&]{d.sendJaw(*d.bus,false);});
        }else if(op=="jaw"||op=="jawRead"||op=="jawTest"){
            if(d.quit||d.emergency||r.running()||(d.enabled&&!r.teaching))
                throw std::runtime_error("跟踪或回程正在控制夹爪，请先停止跟踪");
            std::unique_ptr<Serial> idle;
            Serial* port=nullptr;
            if(d.enabled){
                if(!d.verified||!d.bus) throw std::runtime_error("示教串口尚未就绪");
                port=d.bus.get();
            } else {
                const auto device=d.config.at("serial_device").get<std::string>();
                if(!availablePort(device,d.mavlink)) throw std::runtime_error("机械臂串口不可用");
                idle=std::make_unique<Serial>(device,d.config.at("serial_baud"));
                idle->verify(d.model->servos(),[]{return true;},GripperId);
                port=idle.get();
            }
            d.jaw=nullptr;
            if(op=="jawTest"){
                const bool close=req.at("close").get<bool>();
                const int goal=req.at(close?"close_ticks":"open_ticks").get<int>();
                port->moveGripper(goal,close,false,true,ManualSpeed,ManualAcceleration);
                d.jaw=port->jawState();
            }else if(op=="jaw"){
                const bool close=req.at("close").get<bool>();
                d.sendJaw(*port,close);
                r.message=close?"已发送夹紧指令":"已发送张开指令";
            } else d.jaw=port->jawState();
        } else {
            if(op=="cancel")d.endGrip("cancel");
            r.command(req,d.model->workspace().at("key"),d.model->servos(),d.enabled,
                      d.verified&&!d.emergency&&!d.paused?d.bus.get():nullptr);
        }
        ++d.revision;d.changed.notify_one();
    }
    return {{"release_delay_ms",d.releaseDelayMs},{"delay_warning",d.delayWarning},
            {"release_pose_ready",launch&&d.model&&r.releaseReady(d.model->workspace().at("key"),d.model->servos())},
            {"home_speed",d.config.at("speed")},{"home_acceleration",d.config.at("acceleration")},
            {"overview",r.overview},{"phase",r.phase},{"cycle",r.cycle},{"slot",r.slot},{"launch_active",d.launch.teaching},{"library",r.data},{"semi_path",r.semiPath()},
            {"can_recover",!launch&&d.canRecover()},{"grip",d.gripState()},
            {"can_power_off",!launch&&d.powerUntil&&d.canRecover()&&d.gripOK()&&!d.grip.allowed},
            {"workspace_key",d.model?d.model->workspace().at("key"):json(nullptr)},
            {"library_mismatch",d.model&&r.mismatch(d.model->workspace().at("key"))},
            {"teaching",r.teaching},{"ready",d.verified&&r.active},
            {"enabled",d.enabled},{"running",r.running()},{"actual",r.actual},{"goal",r.goal},{"torque",r.torque},{"jaw",d.jaw},{"jaw_settings",d.jawSettings()},{"limits",d.model?d.model->servos():json(nullptr)},
            {"message",!d.serial_error.empty()?d.serial_error:r.message}};
}

void ArmControl::enable(bool value) {
    auto& d=*impl_;
    std::lock_guard<std::mutex> lock(d.mutex);
    if (value&&(!d.model||!d.calibrated||d.quit)) throw std::runtime_error("请导入工作流并启动已标定相机");
    if (value&&!availablePort(d.config.at("serial_device"),d.mavlink)) throw std::runtime_error("所选机械臂串口不可用");
    if (value&&(d.launch.teaching||d.recovery.teaching)) throw std::runtime_error("请先退出示教");
    if (d.enabled==value) return;
    if(value&&!d.jawConfigError.empty()) throw std::runtime_error(d.jawConfigError);
    if(value) d.recovery.check(d.model->workspace().at("key"));
    if (value&&d.model->levelModel()) d.return_pose=d.model->returnPose(d.config);
    d.enabled=value;
    d.serial_error.clear();
    d.reset();
    d.startup_home=value&&d.model->levelModel().has_value();
}

void ArmControl::checkReturn(const json& config) const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (config.at("post_custom").get<int>()) {
        if (!impl_->model) throw std::runtime_error("请先导入工作流");
        impl_->model->returnPose(config);
    }
}

void ArmControl::emergencyHome() {
    auto& d=*impl_;
    std::lock_guard<std::mutex> lock(d.mutex);
    if (!d.enabled||!d.model||!d.model->levelModel()||!d.model->homeTicks())
        throw std::runtime_error("请在水平跟踪启用时使用急停回程");
    if(d.launch.teaching||d.recovery.teaching) throw std::runtime_error("示教时请使用停止动作");
    d.endGrip("emergency");
    d.startup_home=false;d.homing.reset();
    d.recovery.reset();
    d.frozen={};d.return_due=0;
    d.emergency=d.auto_blocked=d.gripper_commanded=true;
    d.manual=d.grabbing=d.closed=false;
    d.level_parking=d.level_home_target_sent=false;
    d.result={{"message","急停锁定 · 正在开爪回程"}};
    ++d.revision;d.changed.notify_one();
    d.open_pending=true;d.open_sent=false;
    if (d.verified&&d.bus) {
        try {
            const auto goal=d.jawTarget(false);
            if (!goal) throw std::runtime_error("工作流缺少松开位置");
            d.bus->openImmediately(*goal);
            d.open_sent=true;
            d.gripper_error.clear();
        } catch (const std::exception& e) {
            d.gripper_error=std::string("急停开爪未确认，继续回程。")+e.what();
        }
    }
}

int ArmControl::moveGripper(bool close) {
    auto& d=*impl_;
    std::lock_guard<std::mutex> lock(d.mutex);
    const auto target=d.jawTarget(close);
    if (!target) throw std::runtime_error(close?"请导入包含夹爪零位的工作流":"请导入包含夹爪松开位置的工作流");
    if (!d.enabled||!d.verified||!d.bus) throw std::runtime_error("请先启动追踪并等待串口核对完成");
    if(d.launch.teaching||d.recovery.teaching) throw std::runtime_error("请使用示教夹爪按钮");
    if (close) {
        if(d.paused) throw std::runtime_error("保护暂停中");
        const auto stamp=d.result.value("frame_stamp_ns",uint64_t(0));
        if (d.frozen.ticks) throw std::runtime_error("本轮已抓取，请停止后重新启动跟踪");
        if (d.emergency) throw std::runtime_error("急停已锁定");
        if (d.closed||d.grabbing||!d.gripper_error.empty()) throw std::runtime_error("已触发抓取，请先松开");
        if (!d.result.value("exact_reachable",false)||!d.latest.matches||
            nowNs()-stamp>=uint64_t(d.config.at("max_age_ms").get<int>())*Millisecond)
            throw std::runtime_error("目标已丢失或精确位置不可达");
        if (!yawGate(d.latest,*d.model,d.config)) throw std::runtime_error("机头方向无效或偏差超出门限");
        d.manual=true;++d.revision;d.changed.notify_one();
        return *target;
    }
    d.endGrip("release");
    if(d.recovery.active) {d.recovery.forwardBlocked=true;d.recovery.cancel("已取消后续动作");}
    d.manual=d.grabbing=false;
    if (d.frozen.ticks&&!d.return_due) d.return_due=nowNs();
    d.auto_blocked=d.gripper_commanded=true;
    d.closed=false;
    ++d.revision;d.changed.notify_one();
    try {
        d.bus->moveGripper(*target,false);
        d.gripper_error.clear();
    } catch (const std::exception& e) {
        d.gripper_error=std::string("松开未确认，可重试。")+e.what();
        throw std::runtime_error(d.gripper_error);
    }
    return *target;
}

void ArmControl::configure(const json& config) {
    auto& d=*impl_;
    std::lock_guard<std::mutex> lock(d.mutex);
    if (d.enabled) throw std::runtime_error("请先停止机械臂追踪");
    d.config=config;
    d.target_id=config.at("target_tag_id").get<int>();
    d.serial_error.clear();
    d.reset();
}

void ArmControl::install(const std::string& staged_table) {
    auto& d=*impl_;
    {
        std::lock_guard<std::mutex> lock(d.mutex);
        if (d.enabled) throw std::runtime_error("导入前请先停止机械臂追踪");
    }
    if (std::filesystem::file_size(staged_table)>64*1024*1024)
        throw std::runtime_error("生成的反向表过大");
    const auto content=readFile(staged_table);
    auto next=std::make_shared<ArmLookup>(json::parse(content));
    atomicWrite(d.table_path.string(),content);
    std::lock_guard<std::mutex> lock(d.mutex);
    d.model=std::move(next);
    d.loadJaw();
    d.import_error.clear();
    d.reset();
}

void ArmControl::clear(const std::string& expected_key) {
    auto& d=*impl_;
    std::lock_guard<std::mutex> lock(d.mutex);
    if (d.enabled) throw std::runtime_error("请先停止机械臂追踪");
    const auto current_key=d.model?d.model->workspace().at("key").get<std::string>():std::string{};
    if (current_key!=expected_key) throw std::runtime_error("工作流已更换，请刷新后再清除");
    std::filesystem::remove(d.table_path);
    d.model.reset();
    d.loadJaw();
    d.import_error.clear();
    d.applied.reset();
    d.ready_to_write_ms.reset();
    d.frame_to_write_ms.reset();
    d.reset();
}

json ArmControl::status() const {
    const auto& d=*impl_;
    json result;
    {
        std::lock_guard<std::mutex> lock(d.mutex);
        result=d.result;
        const bool home_available=d.model&&d.model->homeTicks().has_value();
        const auto now=nowNs();
        const auto stamp=result.value("frame_stamp_ns",uint64_t(0));
        if (!d.homing&&!d.level_parking&&stamp&&now>stamp&&now-stamp>uint64_t(d.config.at("max_age_ms").get<int>())*Millisecond) {
            result={{"frame_id",result.value("frame_id",uint64_t(0))},{"in_range",nullptr},
                    {"message",d.enabled&&home_available?"未收到新视觉帧，等待回原点指令":"未收到新视觉帧，保持最后指令"}};
        }
        if (d.enabled&&!d.verified) result["message"]="正在核对六轴舵机配置";
        else if (!d.serial_error.empty()) result["message"]=d.serial_error;
        else if (!result.contains("message"))
            result["message"]=d.model?"等待视觉目标":"请导入 Windows 机械臂工作流";
        const bool fresh_yaw=d.model&&d.latest.stamp&&now>=d.latest.stamp&&
            now-d.latest.stamp<uint64_t(d.config.at("max_age_ms").get<int>())*Millisecond;
        result["xy_error_mm"]=nullptr;
        result["xy_ok"]=fresh_yaw&&d.xyGate(d.latest,d.config,&result);
        result["yaw_ok"]=fresh_yaw&&yawGate(d.latest,*d.model,d.config,&result);
        result["emergency"]=d.emergency;
        result["grabbing"]=d.grabbing;
        result["close_confirmed"]=d.closed;
        result["grip"]=d.gripState();
        result["startup_home"]=d.startup_home;
        const bool guarding=d.guardActive(now);
        result["auto_grasp_guard_waiting"]=guarding&&!d.auto_ready_at;
        result["auto_grasp_guard_remaining_ms"]=guarding&&d.auto_ready_at
            ?(*d.auto_ready_at-now+Millisecond-1)/Millisecond:0;
        if (!d.enabled||guarding||d.startup_home||d.paused||!result.contains("stable_ms"))result["stable_ms"]=0;
        result["auto_armed"]=d.enabled&&d.verified&&!d.paused&&!d.emergency&&!d.startup_home&&!guarding&&
            !d.launch.teaching&&!d.recovery.teaching&&!d.auto_blocked&&d.config.at("auto_grasp").get<int>()!=0;
        result["enabled"]=d.enabled;
        result["motion_paused"]=d.paused;
        result["serial_verified"]=d.verified;
        result["home_available"]=home_available;
        result["level_available"]=d.model&&d.model->levelModel().has_value();
        result["level_command_pitch_deg"]=d.level_command_pitch_deg?json(*d.level_command_pitch_deg):json(nullptr);
        result["home_commanded"]=d.homing.has_value()||d.level_parking;
        result["home_target_sent"]=d.level_home_target_sent;
        result["home_reached"]=d.homing&&d.homing->reached;
        result["home_actual_ticks"]=d.homing?json(d.homing->actual):json(nullptr);
        const bool gripper_online=d.enabled&&!d.launch.teaching&&!d.recovery.teaching&&d.verified&&d.model;
        result["gripper_error"]=d.jawConfigError.empty()?d.gripper_error:d.jawConfigError;
        result["gripper_ready"]=gripper_online&&!d.startup_home&&!d.frozen.ticks&&!d.emergency&&d.gripper_error.empty()&&d.jawTarget(true).has_value();
        result["gripper_release_ready"]=gripper_online&&d.jawTarget(false).has_value();
        result["serial_error"]=d.serial_error;
        result["import_error"]=d.import_error;
        result["workspace"]=d.model?d.model->workspace():json(nullptr);
        result["config"]=d.config;
        result["tx_frames"]=d.tx;
        result["busy_skips"]=d.busy;
        result["command_ticks"]=d.applied?json(*d.applied):json(nullptr);
        result["ready_to_write_ms"]=d.ready_to_write_ms?json(*d.ready_to_write_ms):json(nullptr);
        result["frame_to_write_ms"]=d.frame_to_write_ms?json(*d.frame_to_write_ms):json(nullptr);
    }
    result["serial_ports"]=json::array();
    for (const auto& entry:std::filesystem::directory_iterator("/dev")) {
        const auto path=entry.path().string();
        if (availablePort(path,d.mavlink)) result["serial_ports"].push_back(path);
    }
    std::sort(result["serial_ports"].begin(),result["serial_ports"].end());
    return result;
}

json ArmControl::slice(int index) const {
    const auto& d=*impl_;
    std::shared_ptr<const ArmLookup> model;
    {std::lock_guard<std::mutex> lock(d.mutex);model=d.model;}
    if (!model) throw std::runtime_error("请先导入工作流");
    return model->slice(index);
}
}
