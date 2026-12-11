#include "arm_control.hpp"
#include <asm/ioctls.h>
#include <asm/termbits.h>
#include <cerrno>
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

    void moveGripper(int ticks,bool close) {
        writeServo(armGripperGoal(ticks,close));
        verifyGoal(GripperId,ticks,close?MaxSpeed:ManualSpeed,close?MaxAcceleration:ManualAcceleration);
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

    void verify(const json& servos,const std::function<bool()>& active) {
        for (int id=1;id<=6;++id) {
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
        if (ioctl(fd_,TIOCOUTQ,&waiting)<0) throw std::runtime_error("无法读取舵机串口发送队列");
        if (waiting) return false;
        send(data);
        return true;
    }
};

struct Observation {
    uint64_t frame=0,stamp=0,published=0;
    int id=-1,matches=0;
    bool posed=false,approximate=true;
    double margin=0,error=0;
    ArmPoint tag;
};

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
            {"speed",300},{"acceleration",50},{"max_age_ms",100},{"min_margin",0}};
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

std::vector<uint8_t> armGripperGoal(int ticks,bool close) {
    return positionWrite(GripperId,ticks,close?MaxSpeed:ManualSpeed,close?MaxAcceleration:ManualAcceleration);
}

struct ArmControl::Impl {
    const std::filesystem::path table_path;
    const std::string mavlink;
    const bool calibrated;
    mutable std::mutex mutex;
    std::condition_variable changed;
    std::thread thread;
    std::atomic<uint64_t> lease{0};
    std::atomic<int> target_id{0};
    bool quit=false,enabled=false,verified=false;
    bool gripper_commanded=false;
    std::optional<HomeMotion> homing;
    std::unique_ptr<Serial> bus;
    uint64_t generation=0,revision=0,not_before=0,tx=0,busy=0;
    Observation latest;
    json config;
    json result=json::object();
    std::shared_ptr<const ArmLookup> model;
    std::string serial_error,import_error;
    std::optional<std::array<int,4>> applied;
    std::optional<double> ready_to_write_ms,frame_to_write_ms;
    std::optional<double> level_command_pitch_deg;
    bool level_parking=false,level_home_target_sent=false;

    Impl(const Config& cfg,const std::string& config_path)
        : table_path(std::filesystem::path(config_path).parent_path()/"arm-runtime.json"),
          mavlink(cfg.j.at("landing").at("serial_device")),calibrated(cfg.calibrated),config(cfg.j.at("arm")) {
        target_id=config.at("target_tag_id").get<int>();
        if (std::filesystem::exists(table_path)) try {model=load(table_path);}
        catch (const std::exception& e) {import_error=e.what();}
        thread=std::thread([this,cpu=cfg.control_cpu,bind=cfg.bind]{
            try {setupThread("apt-arm",cpu,bind,0);run();}
            catch (const std::exception& e) {
                std::lock_guard<std::mutex> lock(mutex);
                serial_error=e.what();enabled=verified=false;quit=true;
            }
        });
    }

    ~Impl() {
        {std::lock_guard<std::mutex> lock(mutex);quit=true;++lease;}
        changed.notify_one();
        if (thread.joinable()) thread.join();
    }

    static std::shared_ptr<const ArmLookup> load(const std::filesystem::path& path) {
        if (std::filesystem::file_size(path)>64*1024*1024)
            throw std::runtime_error("生成的反向表过大");
        return std::make_shared<ArmLookup>(json::parse(readFile(path.string())));
    }

    void reset() {
        ++generation;++lease;
        revision++;
        latest={};
        verified=false;
        gripper_commanded=false;
        homing.reset();
        level_command_pitch_deg.reset();
        level_parking=level_home_target_sent=false;
        result=json::object();
        not_before=nowNs();
        changed.notify_one();
    }

    void run() {
        uint64_t consumed=0,state=std::numeric_limits<uint64_t>::max(),home_due=0;
        uint64_t level_due=0,valid_until=0;
        bool sent=false,level_sent=false;
        std::optional<ArmPose> level_command;
        std::string level_message;
        std::optional<ArmPoint> seed;
        std::optional<int> yaw;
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
                level_due=valid_until=0;level_sent=false;
                level_command.reset();level_message.clear();
            }
            const auto current=latest;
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
                ArmLookupResult solution;
                if (!current.frame||current.id!=id||current.matches==0) next["message"]="等待目标 Tag "+std::to_string(id);
                else if (current.matches!=1) next["message"]="同一帧发现多个目标 Tag";
                else if (!fresh) next["message"]="视觉帧已过期";
                else if (!current.posed||current.approximate) next["message"]="目标缺少已标定的相机位姿";
                else if (!std::isfinite(current.margin)||current.margin<settings.at("min_margin").get<int>())
                    next["message"]="Tag 决策裕量低于设置值";
                else {
                    const auto begin=nowNs();
                    solution=lookup->query(current.tag,yaw,seed);
                    next["lookup_ms"]=(nowNs()-begin)/1e6;
                    next["tag_xyz_mm"]=asJson(current.tag);
                    next["margin"]=current.margin;
                    next["reprojection_error_px"]=current.error;
                    next["target_camera_mm"]=asJson(solution.target_camera);
                    next["target_arm_mm"]=asJson(solution.target_arm);
                    next["target_uvh_mm"]=asJson(solution.uvh);
                    next["in_range"]=bool(solution.ticks);
                    next["proposed_ticks"]=solution.ticks?json(*solution.ticks):json(nullptr);
                    next["message"]=solution.reason;
                }
                lock.lock();
                if (state!=generation) continue;
                const auto now=nowNs();
                bool track=solution.ticks&&current.published>=resume&&now-current.stamp<max_age;
                if (drive&&verified&&level) {
                    const auto limits=lookup->servos().at(3).at("calibrated_limits").get<std::array<int,2>>();
                    if (track) {
                        const int wrist=level->wrist((*solution.ticks)[1],(*solution.ticks)[2]);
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
                    const bool park=!track&&now>=std::max(resume+max_age,valid_until);
                    level_parking=park;
                    if (!park) level_home_target_sent=false;
                    if (now>=level_due) {
                        const int speed=settings.at("speed"),acceleration=settings.at("acceleration");
                        const int step=std::min(MaxWaypointStep,int(speed*LevelPeriod/(1000*Millisecond)));
                        const auto period=uint64_t(step)*1000*Millisecond/speed;
                        level_due=(now-level_due<period?level_due:now)+period;
                        if (!level_command&&(track||(park&&revision==consumed))) {
                            for (size_t i=0;i<ArmPose{}.size();++i) bus->prepareAxis(int(i)+1,lookup->servos().at(i));
                            level_command=bus->homePositions();
                            if (std::any_of(level_command->begin(),level_command->end(),[](int q){return q>4095;}))
                                throw std::runtime_error("机械臂初始位置超出舵机单圈范围");
                        }
                        level_message.clear();
                        const bool fresh_target=track&&nowNs()-current.stamp<max_age;
                        if (level_command&&(fresh_target||(park&&revision==consumed))) {
                            const auto ticks=fresh_target?*solution.ticks:*home;
                            const ArmPose target{ticks[0],ticks[1],ticks[2],level->wrist(ticks[1],ticks[2]),lookup->fixed()[0]};
                            const auto waypoint=armLevelStep(*level,*level_command,target,limits,step);
                            if (!waypoint) level_message="无法在腕部行程内保持末端水平";
                            else if (!level_sent||*waypoint!=*level_command) {
                                const auto frame=levelGoals(*level_command,*waypoint,speed,acceleration,!level_sent);
                                if (bus->trySend(frame)) {
                                    const auto written=nowNs();
                                    level_command=waypoint;level_sent=true;
                                    yaw=(*waypoint)[0];
                                    level_command_pitch_deg=level->errorTicks(*waypoint)*level->degrees_per_tick;
                                    ++tx;
                                    applied=std::array<int,4>{(*waypoint)[0],(*waypoint)[1],(*waypoint)[2],(*waypoint)[3]};
                                    if (park) {
                                        ready_to_write_ms.reset();frame_to_write_ms.reset();seed.reset();
                                    } else {
                                        seed=solution.offset;
                                        ready_to_write_ms=(written-current.published)/1e6;
                                        frame_to_write_ms=(written-current.stamp)/1e6;
                                    }
                                } else ++busy;
                            }
                            if (park) level_home_target_sent=level_sent&&*level_command==target;
                        }
                    }
                    if (!level_message.empty()) next["message"]=level_message;
                    else if (track) next["message"]="正在发送水平追踪目标";
                    else if (park) next["message"]=level_home_target_sent?"已发出原点目标，等待可追踪目标":"正在发送水平回程目标";
                } else if (drive&&verified&&track) {
                    if (home) home_due=current.stamp+max_age;
                    auto first=sent?std::nullopt:std::optional<std::array<int,2>>(lookup->fixed());
                    auto frame=armGoals(*solution.ticks,first,settings.at("speed"),settings.at("acceleration"),
                                        !home&&!gripper_commanded);
                    if (bus->trySend(frame)) {
                        const auto written=nowNs();
                        ++tx;applied=solution.ticks;sent=true;homing.reset();
                        yaw=(*solution.ticks)[0];seed=solution.offset;
                        ready_to_write_ms=(written-current.published)/1e6;
                        frame_to_write_ms=(written-current.stamp)/1e6;
                        next["message"]="正在开环追踪";
                    } else {++busy;next["message"]="串口发送队列忙，跳过本帧";}
                } else if (drive&&verified&&home) {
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
                result=std::move(next);
            } catch (const std::exception& e) {
                if (!lock.owns_lock()) lock.lock();
                if (state==generation) {
                    enabled=verified=false;serial_error=e.what();
                    ++generation;++lease;
                }
            }
        }
    }
};

ArmControl::ArmControl(const Config& config,const std::string& path):impl_(std::make_unique<Impl>(config,path)) {}
ArmControl::~ArmControl()=default;

void ArmControl::submit(const Result& r,uint64_t published) {
    auto& d=*impl_;
    Observation sample;
    sample.id=d.target_id.load(std::memory_order_relaxed);
    sample.frame=r.meta.id;
    sample.stamp=r.meta.monotonic&&r.meta.driver_ns&&r.meta.driver_ns<=published?r.meta.driver_ns:r.meta.decoded_ns;
    sample.published=published;
    for (size_t i=0;i<r.count;++i) if (const auto& tag=r.tags[i];tag.id==sample.id) {
        ++sample.matches;
        sample.posed=tag.has_pose&&tag.translation[2]>0;
        sample.approximate=tag.approximate;
        sample.tag=tag.translation;
        sample.margin=tag.margin;
        sample.error=tag.error;
    }
    {std::lock_guard<std::mutex> lock(d.mutex);if (!d.model) return;d.latest=sample;++d.revision;}
    d.changed.notify_one();
}

void ArmControl::enable(bool value) {
    auto& d=*impl_;
    std::lock_guard<std::mutex> lock(d.mutex);
    if (value&&(!d.model||!d.calibrated||d.quit)) throw std::runtime_error("请导入工作流并启动已标定相机");
    if (value&&!availablePort(d.config.at("serial_device"),d.mavlink)) throw std::runtime_error("所选机械臂串口不可用");
    if (d.enabled==value) return;
    d.enabled=value;
    d.serial_error.clear();
    d.reset();
}

int ArmControl::moveGripper(bool close) {
    auto& d=*impl_;
    std::lock_guard<std::mutex> lock(d.mutex);
    const auto target=d.model?(close?d.model->gripperClose():d.model->gripperOpen()):std::nullopt;
    if (!target) throw std::runtime_error(close?"请导入包含夹爪零位的工作流":"请导入包含夹爪松开位置的工作流");
    if (!d.enabled||!d.verified||!d.bus) throw std::runtime_error("请先启动追踪并等待串口核对完成");
    d.bus->prepareAxis(GripperId,d.model->servos().at(GripperId-1));
    d.gripper_commanded=true;
    try {d.bus->moveGripper(*target,close);}
    catch (const std::exception& e) {
        throw std::runtime_error(std::string(close?"夹爪收紧指令未确认。":"夹爪松开指令未确认。")+e.what());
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
        result["enabled"]=d.enabled;
        result["serial_verified"]=d.verified;
        result["home_available"]=home_available;
        result["level_available"]=d.model&&d.model->levelModel().has_value();
        result["level_command_pitch_deg"]=d.level_command_pitch_deg?json(*d.level_command_pitch_deg):json(nullptr);
        result["home_commanded"]=d.homing.has_value()||d.level_parking;
        result["home_target_sent"]=d.level_home_target_sent;
        result["home_reached"]=d.homing&&d.homing->reached;
        result["home_actual_ticks"]=d.homing?json(d.homing->actual):json(nullptr);
        const bool gripper_online=d.enabled&&d.verified&&d.model;
        result["gripper_ready"]=gripper_online&&d.model->gripperClose().has_value();
        result["gripper_release_ready"]=gripper_online&&d.model->gripperOpen().has_value();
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
