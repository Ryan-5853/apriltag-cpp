// Included inside arm_control.cpp alongside the private STS bus implementation.
// Commands and the periodic runner share ArmControl's mutex and serial lease.
struct Recovery {
    std::filesystem::path path;
    json data={{"mode","home"},{"auto",""},{"points",json::object()},{"paths",json::object()}};
    bool teaching=false,active=false,forwardBlocked=false;
    std::string message="待机";
    json torque=nullptr,actual=nullptr,goal=nullptr,queue=json::array();
    uint64_t due=0,hold=0,expiry=0;
    size_t index=0;
    std::optional<ArmPose> sentPose;
    // Hold packets must preserve the most recent five-axis motion limits.
    int holdSpeed=ManualSpeed,holdAcceleration=ManualAcceleration;
    static void require(bool ok,const std::string& why) {
        if(!ok) throw std::runtime_error(why);
    }
    std::string semiPath() const {
        const auto& paths=data.at("paths");
        const auto selected=data.value("semi_path","");
        if(paths.contains(selected))return selected;
        return paths.size()==1?paths.begin().key():std::string{};
    }
    bool custom() const {return data.at("mode")!="home";}
    bool running() const {return index<queue.size();}
    std::atomic<bool>* signal=nullptr;
    std::string phase="idle",slot,cycle;
    ArmPose park{};
    bool overview=false;
    void cancel(std::string why) {
        if(signal) signal->store(false);
        phase="idle";slot.clear();cycle.clear();overview=false;
        queue=json::array();index=0;due=hold=expiry=0;sentPose.reset();message=why;
    }
    void complete(const std::string& msg) {
        if(phase=="picking"){
            queue=json::array();index=0;due=hold=expiry=0;sentPose.reset();
            phase="waiting";message="轨迹已下发，请目视确认夹持和就位";
        } else cancel(phase=="returning"?"收回指令已下发，请检查实际位置":msg);
    }
    ArmPose releasePose(const json& servos) const {
        require(data.contains("release_pose"),"请先在子机释放页采集释放后姿态");
        return valid(data.at("release_pose"),servos);
    }
    bool releaseReady(const json& key,const json& servos) const {
        if(!data.contains("key")||mismatch(key)||!data.contains("release_pose"))return false;
        try { releasePose(servos);return true; }
        catch(const std::exception&){return false;}
    }
    void captureReleasePose(const json& key,const json& servos,Serial& bus) {
        require(teaching&&active&&!running()&&phase=="idle","请在释放示教待机时采集");
        require(!mismatch(key),"工作流已更换，请先备份并新建释放姿态库");
        auto db=data;
        const auto measured=current(bus.homePositions(),servos);
        db["key"]=key;
        db["release_pose"]=measured;
        save(db);
        actual=measured;
        message="已保存释放后姿态（J1–J5 实测位置）";
    }
    void pickup(const std::string& name,const json& servos,Serial& bus,bool fromOverview=false) {
        auto steps=resolve(data,data.at("paths").at(name),servos);
        bool clamped=false,lift=false;
        for(const auto& row:steps){
            auto event=row.value("event","");
            if(event=="release")require(!clamped,"夹紧后不能自动释放");
            if(event=="clamp"){require(!clamped,"请只夹紧一次");clamped=true;}
            if(clamped&&row.contains("q"))lift=true;
        }
        require(lift,"需要夹紧事件和后续放飞姿态");
        if(fromOverview) park=releasePose(servos);
        else {
            require(data.contains("park"),"请先设置收回点");
            park=valid(data.at("points").at(data.at("park").get<std::string>()).at("empty"),servos);
        }
        torque=bus.torqueStates();
        for(int i=0;i<5;i++)require(torque.at(i)==1,"请先锁定五轴");
        current(bus.goals(),servos);
        cancel("开始取机");
        overview=fromOverview;
        slot=name;cycle=std::to_string(nowNs());phase="picking";queue=std::move(steps);
    }
    void releaseToPose(const json& req,const json& servos,int delayMs,const std::function<uint64_t()>& open) {
        require(overview&&phase=="waiting"&&!cycle.empty()&&req.at("cycle")==cycle,
                "请等待主页取机完成并确认本轮夹持状态");
        require(park==releasePose(servos),"释放后姿态已改变，未开爪");
        try { due=open()+uint64_t(delayMs)*Millisecond; }
        catch(...) {cancel("开爪指令未确认，已停止回程，请检查夹爪");throw;}
        phase="opening";message="已下发开爪，延时 "+std::to_string(delayMs)+" ms 后移至释放后姿态";
    }
    void confirmLaunch(const json& req,const std::function<void()>& open) {
        require(!overview,"请在运行总览点击释放");
        require(!cycle.empty()&&req.at("cycle")==cycle,"本轮抓取已改变，请刷新");
        if(req.at("op")=="positioned"){
            require(phase=="waiting","请等待抓取轨迹完成");
            phase="ready";message="已通知机械臂就位，等待人工确认子机就绪";
            if(signal)signal->store(true);
        }else{
            require(phase=="ready","请先确认机械臂就位");
            auto back=json::array({json{{"q",park},{"wait",0}}});
            cancel("正在开爪");
            try { open(); }
            catch(...) {message="开爪状态不明，已停止，请检查夹爪";throw;}
            phase="returning";queue=std::move(back);message="已下发开爪，正在收回";
        }
    }
    void reset() {
        holdSpeed=ManualSpeed;holdAcceleration=ManualAcceleration;
        teaching=active=forwardBlocked=false;torque=actual=goal=nullptr;cancel("待机");
    }
    void load(std::filesystem::path p) {
        path=p;
        if(std::filesystem::exists(path)) data=json::parse(readFile(path.string()));
    }
    bool mismatch(const json& key) const {
        return data.contains("key") && data.at("key")!=key;
    }
    void check(const json& key) const {
        if(custom()) require(data.at("key")==key,"回收姿态库属于其他工作流，请切回默认回程");
        if(data.at("mode")=="auto") require(data.at("paths").contains(data.at("auto").get<std::string>()),"缺少自动轨迹");
    }
    static int number(const json& n,int lo,int hi) {
        require(n.is_number_integer()&&n>=lo&&n<=hi,"数值超出范围");
        return n.get<int>();
    }
    static ArmPose valid(const json& q,const json& servos) {
        require(q.is_array()&&q.size()==5,"需要五轴位置");
        ArmPose pose{};
        for(int i=0;i<5;++i) {
            const auto& axis=servos.at(i);
            const int lo=axis.at("min_ticks"),hi=axis.at("max_ticks");
            require(q[i].is_number_integer()&&q[i]>=lo&&q[i]<=hi,
                    "J"+std::to_string(i+1)+" ticks "+q[i].dump()+" 超出硬限位 "+std::to_string(lo)+"～"+std::to_string(hi));
            pose[i]=q[i].get<int>();
        }
        return pose;
    }
    static ArmPose current(const ArmPose& q,const json& servos) {
        for(int i=0;i<5;++i){
            const auto& s=servos.at(i);
            require(q[i]>=s.at("min_ticks")&&q[i]<=s.at("max_ticks"),
                    "J"+std::to_string(i+1)+" 读数超出硬限位");
        }
        return q;
    }
    static void motionLimits(json& step,const json& row,bool jaw) {
        step["speed"]=row.contains("speed")?number(row.at("speed"),100,MaxSpeed):(jaw?MaxSpeed:ManualSpeed);
        step["acceleration"]=row.contains("acceleration")?number(row.at("acceleration"),1,MaxAcceleration):(jaw?MaxAcceleration:ManualAcceleration);
    }
    static json resolve(const json& db,const json& list,const json& servos) {
        require(list.is_array()&&!list.empty()&&list.size()<=100,"轨迹需包含 1 至 100 个步骤");
        json out=json::array();
        for(auto& row:list) {
            if(row.contains("event")){
                const auto event=row.at("event").get<std::string>();
                require((event=="release"||event=="clamp"||event=="wait")&&
                        !row.contains("point")&&!row.contains("ticks"),"无效的轨迹事件");
                out.push_back({{"event",event},{"wait",number(row.at("wait"),0,60000)}});
                if(event!="wait") motionLimits(out.back(),row,true);
                else require(!row.contains("speed")&&!row.contains("acceleration"),"等待步骤不支持速度参数");
                continue;
            }
            auto& point=db.at("points").at(row.at("point").get<std::string>());
            bool loaded=row.at("loaded").get<bool>();
            require(!loaded||point.contains("loaded"),"该点尚未采集带载补偿");
            out.push_back({{"q",valid(row.contains("ticks")?row.at("ticks"):point.at(loaded?"loaded":"empty"),servos)},
                           {"wait",number(row.at("wait"),0,60000)}});
            motionLimits(out.back(),row,false);
        }
        return out;
    }
    void begin(const json& servos) {
        active=true;
        cancel(teaching?"示教就绪":"等待回收指令");
        if(!teaching&&data.at("mode")=="auto") {
            queue=resolve(data,data.at("paths").at(data.at("auto").get<std::string>()),servos);
            message="自动回收";
        }
    }

    void command(const json& req,const json& key,const json& servos,bool enabled,Serial* bus) {
        const auto op=req.at("op").get<std::string>();
        if(op=="cancel"){forwardBlocked=true;cancel("已停止下发，保持最后目标");return;}
        if(op=="mode"&&req.at("mode")=="home"){
            require(!enabled||teaching,"请先停止跟踪");
            auto db=data;db["mode"]="home";db["auto"]="";
            save(db);return;
        }
        if(op=="newLibrary"){
            require(!enabled&&!teaching&&!running()&&phase=="idle","请先停止控制");
            require(mismatch(key)&&req.at("previous")==data.at("key")&&req.at("workspace")==key,
                    "工作流或姿态库已改变，请刷新页面");
            const auto backup=path.string()+".backup-"+std::to_string(nowNs());
            require(!std::filesystem::exists(backup),"备份文件已存在，请重试");
            atomicWrite(backup,data.dump());
            auto fresh=Recovery{}.data;
            fresh["key"]=key;
            save(fresh);
            message="已新建姿态库，原库备份至 "+backup;
            return;
        }
        // Live commands use the verified bus and the current workflow's limits only.
        const bool liveOnly=op=="read"||op=="lock"||op=="relax"||op=="jog"||op=="recenter";
        require(liveOnly||!mismatch(key),"工作流已更换，旧姿态库只读。请停止控制并备份新建姿态库");
        const bool live=active&&bus;
        if(op=="forward"){
            require(live&&!forwardBlocked&&data.at("mode")=="manual"&&(!running()||expiry),"未进入手动接管");
            auto q=valid(req.at("ticks"),servos);
            auto start=valid(bus->goals(),servos);
            require(poseDistance(q,start)<=48,"请先对齐示教臂，单帧差不可超过 48 ticks");
            queue=json::array({json{{"q",q},{"wait",0}}});index=0;sentPose=start;
            expiry=nowNs()+250*Millisecond;hold=0;
            return;
        }
        require(!running(),"请先停止当前动作");
        if(op=="recenter"){
            require(live&&teaching,"请先进入示教");
            auto q=current(bus->goals(),servos);
            const auto before=q;
            for(int i=0;i<5;++i){
                const auto& lim=servos.at(i).at("calibrated_limits");
                q[i]=std::clamp(q[i],lim[0].get<int>(),lim[1].get<int>());
            }
            require(q!=before,"目标均在标定范围内，可按实测偏差微调");
            valid(q,servos);
            queue=json::array({json{{"q",q},{"wait",0}}});
            message="越界轴返回最近标定边界";return;
        }
        if(op=="recover"){
            require(live&&enabled&&!teaching&&data.at("mode")=="semi"&&!forwardBlocked,
                    "请等待半自动抓取及停留结束");
            const auto selected=semiPath();
            require(!selected.empty(),"请在抓取后行为中选择回收轨迹并保存模式");
            require(req.value("name","")==selected,"回收轨迹已改变，请刷新后重试");
            queue=resolve(data,data.at("paths").at(selected),servos);
            message="准备回收 · "+selected;
            return;
        }
        if(op=="run"||op=="goto"){
            require(live&&(teaching||data.at("mode")=="semi"),"仅在示教或半自动接管时执行");
            auto list=op=="run"?data.at("paths").at(req.at("name").get<std::string>()):json::array({req.at("row")});
            queue=resolve(data,list,servos);message="准备执行";return;
        }
        require(!enabled||teaching,"请先停止跟踪");
        if(op=="read"||op=="relax"||op=="lock"||op=="jog"||op=="empty"||op=="loaded"){
            require(live&&teaching,"请先进入示教并等待串口确认");
            if(op=="relax"){
                require(req.value("unloaded",false),"仅允许空载托稳后卸力");
                torque=goal=nullptr;
                for(int i=1;i<=5;++i) bus->relax(i);
                torque=bus->torqueStates();
                message="五轴卸力，请托稳";return;
            }
            if(op!="jog") actual=bus->homePositions();
            if(op=="read"){
                torque=bus->torqueStates();
                message="已读取五轴和扭矩";return;
            }
            if(op=="lock"){
                // Hold the present pose without commanding a return to calibration bounds.
                torque=goal=nullptr;
                message="锁定未完成，请托稳并读取五轴";
                for(int i=0;i<5;++i){
                    const auto& s=servos.at(i);
                    require(actual[i]>=s.at("min_ticks")&&actual[i]<=s.at("max_ticks"),
                            "J"+std::to_string(i+1)+" 超出舵机硬限位，未上力");
                }
                for(int i=1;i<=5;++i) bus->prepareAxis(i,servos.at(i-1));
                goal=bus->goals();
                torque=bus->torqueStates();
                for(int i=0;i<5;++i) require(torque[i]==1,"扭矩回读异常，请托稳并重新读取");
                message="五轴已上力，保持当前目标";return;
            }
            if(op!="jog") valid(actual,servos);
            if(op=="jog"||op=="loaded"){
                auto q=op=="jog"?current(bus->goals(),servos):valid(bus->goals(),servos);
                if(op=="jog"){
                    int i=number(req.at("axis"),1,5)-1;
                    const auto previous=q;
                    q[i]+=number(req.at("delta"),-12,12);
                    require(q!=previous,"微调步长不能为零");
                    current(q,servos);
                    require(bus->trySend(levelGoals(previous,q,100,5,false)),"串口忙");
                    message="已下发微调";
                }
                goal=q;
                if(op=="jog") return;
            }
        }
        require(!liveOnly,"实时操作不能修改姿态库");
        auto db=data;
        db["key"]=key;
        auto name=req.value("name","");
        auto& points=db["points"];
        auto& paths=db["paths"];
        if(op=="mode"){
            auto mode=req.at("mode").get<std::string>();
            require(mode=="manual"||mode=="semi"||mode=="auto","无效模式");
            if(mode=="auto"||(mode=="semi"&&!name.empty())){
                require(paths.contains(name),"请选择已保存的回收轨迹");
                resolve(db,paths.at(name),servos);
            }
            if(mode=="semi")db["semi_path"]=name;
            db["mode"]=mode;db["auto"]=mode=="auto"?name:"";
        } else {
            require(!name.empty()&&name.size()<=72,"名称为空或过长");
            if(db.at("mode")=="auto"&&op=="deletePath")
                require(name!=db.at("auto"),"请先切换自动轨迹再删除");
            if(op=="park"){
                valid(points.at(name).at("empty"),servos);db["park"]=name;
            } else if(op=="empty"){
                require(!points.contains(name),"姿态已存在，请另取名称");
                points[name]={{"empty",actual}};
            } else if(op=="loaded"){
                auto& p=points.at(name);p["loaded"]=goal;p["measured"]=actual;
            } else if(op=="path"){
                resolve(db,req.at("rows"),servos);paths[name]=req.at("rows");
            } else if(op=="deletePath"){
                paths.erase(name);
                if(db.value("semi_path","")==name)db.erase("semi_path");
            }
            else if(op=="deletePoint"){
                for(auto& list:paths) for(auto& row:list)
                    require(!row.contains("point")||row.at("point")!=name,"请先移除轨迹中的引用");
                require(db.value("park","")!=name,"请先更换收回点");points.erase(name);
            } else throw std::runtime_error("未知操作");
        }
        save(db);
    }
    void save(const json& db) {
        auto text=db.dump();
        require(text.size()<48000,"姿态库容量已满");
        atomicWrite(path.string(),text);data=db;message="已保存";
    }
    template<class Bus>
    void step(Bus& bus,const json& servos,uint64_t now,const std::function<void(bool,int,int)>& jawCommand={}) {
        due=now+LevelPeriod;
        if(expiry&&now>=expiry){cancel("示教信号超时");return;}
        if(hold) {
            if(now<hold) {
                if(!teaching&&sentPose&&!expiry)
                    bus.trySend(levelGoals(*sentPose,*sentPose,holdSpeed,holdAcceleration,true));
                return;
            }
            hold=0;
            if(++index==queue.size()){complete("指令已下发，停留结束");return;}
        }
        if(queue.at(index).contains("event")){
            if(!teaching&&sentPose&&!expiry)
                bus.trySend(levelGoals(*sentPose,*sentPose,holdSpeed,holdAcceleration,true));
            if(queue[index].at("event")=="wait"){
                const auto ms=queue[index].at("wait").get<int>();
                finishStep(now,"等待 "+std::to_string(ms)+" ms");
                return;
            }
            require(bool(jawCommand),"夹爪控制不可用");
            const bool close=queue[index].at("event")=="clamp";
            jawCommand(close,queue[index].at("speed").get<int>(),queue[index].at("acceleration").get<int>());
            finishStep(std::max(now,nowNs()),close?"夹紧指令已下发":"释放指令已下发");
            return;
        }
        const auto target=valid(queue.at(index).at("q"),servos);
        // Seed once from commanded positions, then advance on successful writes.
        if(!sentPose) sentPose=current(bus.goals(),servos);
        const auto from=*sentPose;
        const int distance=poseDistance(from,target);
        message="下发 "+std::to_string(index+1)+" / "+std::to_string(queue.size());
        auto next=target;
        // Match tracking's waypoint cap. Shorten the period at high speed.
        const int speed=queue[index].value("speed",ManualSpeed);
        const int acceleration=queue[index].value("acceleration",ManualAcceleration);
        const auto second=1000*Millisecond;
        const int stride=std::clamp(int(speed*LevelPeriod/second),1,MaxWaypointStep);
        if(distance>stride) for(int i=0;i<5;++i)
            next[i]=from[i]+int(std::lround((target[i]-from[i])*double(stride)/distance));
        if(!bus.trySend(levelGoals(from,next,speed,acceleration,!distance||(!teaching&&!expiry)))){
            message="串口忙，等待下发";return;
        }
        due=now+(uint64_t(stride)*second+speed-1)/speed;
        holdSpeed=speed;holdAcceleration=acceleration;
        sentPose=next;goal=next;
        if(next!=target)return;
        finishStep(now,"指令已下发");
    }
    void finishStep(uint64_t now,const std::string& sent) {
        message=sent;
        const auto delay=uint64_t(queue[index].at("wait").get<int>())*Millisecond;
        if(delay){
            hold=now+delay;
            message=queue[index].value("event","")=="wait"?sent:sent+"，按设定时间停留";
        } else if(++index==queue.size()) complete(sent);
    }
};
