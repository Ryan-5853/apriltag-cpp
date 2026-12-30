#include "service.hpp"
#include <httplib.h>
#include <algorithm>
#include <cerrno>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string_view>
#include <type_traits>
#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;

namespace apt {
static void reply(httplib::Response& r,const json& data,int status=200){r.status=status;r.set_header("Cache-Control","no-store");r.set_content(data.dump(),"application/json; charset=utf-8");}
static bool permitted(const httplib::Request& req,httplib::Response& res){
    if(req.has_header("Origin")){
        auto origin=req.get_header_value("Origin"),host=req.get_header_value("Host");
        if(origin!="http://"+host&&origin!="https://"+host){reply(res,{{"error","Cross-origin command denied"}},403);return false;}
    }return true;
}

namespace {
constexpr int calibration_port = 8765;
constexpr const char* calibration_unit = "aptag-arm-calibration.service";
constexpr std::string_view calibration_prefix = "/arm-calibration";

bool calibrationRunning() {
    httplib::Client client("127.0.0.1", calibration_port);
    client.set_connection_timeout(0, 200000);
    client.set_read_timeout(0, 500000);
    auto result = client.Get("/health");
    return result && result->status == 200;
}

bool setCalibrationService(const char* action) {
    std::string executable = "/usr/bin/systemctl";
    char* argv[] = {executable.data(), const_cast<char*>(action),
                    const_cast<char*>(calibration_unit), nullptr};
    pid_t worker;
    if (posix_spawn(&worker, executable.c_str(), nullptr, nullptr, argv, environ)) return false;
    int status;
    pid_t result;
    do { result = waitpid(worker, &status, 0); } while (result < 0 && errno == EINTR);
    return result == worker && WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

void proxyCalibration(const httplib::Request& req, httplib::Response& res) {
    if (!permitted(req, res)) return;
    if (req.target.compare(0, calibration_prefix.size()+1, "/arm-calibration/") != 0) {
        reply(res, {{"error", "标定页面地址无效"}}, 404);
        return;
    }
    httplib::Client client("127.0.0.1", calibration_port);
    client.set_connection_timeout(0, 500000);
    client.set_read_timeout(45);
    client.set_write_timeout(10);
    httplib::Headers headers;
    if (req.has_header("X-Workflow-Epoch")) {
        headers.emplace("X-Workflow-Epoch", req.get_header_value("X-Workflow-Epoch"));
    }
    const auto target = req.target.substr(calibration_prefix.size());
    auto result = req.method == "GET"
        ? client.Get(target.c_str(), headers)
        : client.Post(target.c_str(), headers, req.body, req.get_header_value("Content-Type").c_str());
    if (!result) {
        reply(res, {{"error", "机械臂标定服务未启动或暂不可用"}}, 503);
        return;
    }
    for (const char* name : {"Cache-Control", "Content-Disposition", "Content-Security-Policy",
                             "X-Content-Type-Options"}) {
        if (result->has_header(name)) res.set_header(name, result->get_header_value(name));
    }
    res.status = result->status;
    res.body = std::move(result->body);
    res.set_header("Content-Type", result->get_header_value("Content-Type"));
}
}

static json importArmWorkflow(const std::string& runtime,const std::string& web,const std::string& body) {
    auto state=rpc(runtime,{{"action","arm_status"}});
    if (state.contains("error")) return state;
    if (state.at("enabled").get<bool>()) throw std::runtime_error("导入前请先停止机械臂追踪");
    std::string directory=runtime+"/arm-import-XXXXXX";
    if (!mkdtemp(directory.data())) throw std::runtime_error("无法创建工作流导入目录");
    struct Cleanup {
        std::string directory;
        ~Cleanup(){std::error_code ignored;std::filesystem::remove_all(directory,ignored);}
    } cleanup{directory};
    auto source=directory+"/workflow.json",table=directory+"/runtime.json",log=directory+"/import.log";
    atomicWrite(source,body);
    auto script=(std::filesystem::path(web).parent_path()/"arm"/"workflow.py").string();
    std::vector<std::string> args{"/usr/bin/nice","-n","10","/usr/bin/python3","-I",script,source,table};
    std::vector<char*> argv;
    for(auto& arg:args)argv.push_back(arg.data());
    argv.push_back(nullptr);
    posix_spawn_file_actions_t actions;
    if(posix_spawn_file_actions_init(&actions))throw std::runtime_error("无法启动工作流解析器");
    int rc=posix_spawn_file_actions_addopen(&actions,STDERR_FILENO,log.c_str(),O_CREAT|O_TRUNC|O_WRONLY,0600);
    pid_t worker=-1;
    if(!rc)rc=posix_spawn(&worker,argv.front(),&actions,nullptr,argv.data(),environ);
    posix_spawn_file_actions_destroy(&actions);
    if(rc)throw std::runtime_error("无法启动工作流解析器");
    int status=0;
    pid_t pid;
    do {pid=waitpid(worker,&status,0);} while(pid<0&&errno==EINTR);
    if(pid<0||!WIFEXITED(status)||WEXITSTATUS(status)!=0){
        std::string reason="工作流解析未完成";
        if(std::filesystem::exists(log)){
            auto message=readFile(log);
            if(!message.empty())reason=message.substr(message.size()>1500?message.size()-1500:0);
        }
        throw std::runtime_error(reason);
    }
    return rpc(runtime,{{"action","arm_install"},{"staged_table",table}});
}
static void waitPacket(Shared& s,uint64_t sequence,bool preview,uint64_t timeout=1000000000ULL){
    uint64_t end=nowNs()+timeout;timespec until{time_t(end/1000000000ULL),long(end%1000000000ULL)};
    while(!s.shutdown&&(preview?s.preview_seq:s.coordinate_seq)==sequence){int rc=pthread_cond_timedwait(&s.packet_cv,&s.packet_mu,&until);if(rc==EOWNERDEAD)pthread_mutex_consistent(&s.packet_mu);else if(rc)break;}
}

static auto resultStream(Shared& shared, std::atomic<int>& clients, const char* event,bool target=false) {
    const std::string event_header = std::string("\nevent: ")+event+"\ndata: ";
    return [&shared,&clients,event,event_header,target](const httplib::Request&, httplib::Response& res) {
        constexpr int client_limit = 4;
        if (clients.fetch_add(1) >= client_limit) {
            --clients;
            reply(res,{{"error",std::string("Stream connection limit is 4: ")+event}},503);
            return;
        }
        res.set_header("Cache-Control","no-cache, no-transform");
        res.set_header("X-Accel-Buffering","no");
        // cpp-httplib 0.10.x disables compression for this exact MIME type.
        res.set_chunked_content_provider("text/event-stream",
            [&shared,event_header,target,seq=uint64_t{0},packet=std::string{},message=std::string{}]
            (size_t, httplib::DataSink& sink) mutable {
                {
                    PacketLock lock(shared);
                    waitPacket(shared,seq,false,target?100000000ULL:1000000000ULL);
                    if (!shared.shutdown && shared.coordinate_seq != seq) {
                        seq = shared.coordinate_seq;
                        if (!target) packet.assign(shared.coordinates,shared.coordinate_size);
                        else if (shared.target_size && nowNs()<shared.target_expires)
                            packet.assign(shared.target,shared.target_size);
                        else packet.clear();
                    } else {
                        packet.clear();
                    }
                }
                if (shared.shutdown) {
                    sink.done();
                    return true;
                }
                constexpr char heartbeat[] = ": heartbeat\n\n";
                if (target && packet.empty())
                    packet=R"({"valid":false,"frame_id":null,"stamp_ns":null,"tag_id":null,"tag_xyz_mm":null,"yaw_error_deg":null,"yaw_ok":false})";
                if (packet.empty()) return sink.write(heartbeat,sizeof(heartbeat)-1);
                message = "id: ";
                message += std::to_string(seq);
                message += event_header;
                if(target){
                    // Read the operator's latch at delivery time, independently of target validity.
                    message.append(packet,0,packet.size()-1);
                    message += shared.arm_ready.load() ? R"(,"arm_ready":true)" : R"(,"arm_ready":false)";
                    message += shared.child_power_until.load()>nowNs() ? R"(,"child_power_off":true})"
                                                            : R"(,"child_power_off":false})";
                } else message += packet;
                message += "\n\n";
                return sink.write(message.data(),message.size());
            },[&clients](bool){--clients;});
    };
}

class RuntimeDiagnostics {
    struct ThreadCounters { uint64_t ticks, started; };
    std::map<std::pair<int,int>,ThreadCounters> previous_threads;
    std::map<int,uint64_t> previous_idle_ticks;
    std::mutex mutex;
    uint64_t sampled_ns = 0;
    const long ticks_per_second = sysconf(_SC_CLK_TCK);
    json snapshot;

    static auto entries(const std::filesystem::path& path) {
        std::error_code error;
        std::vector<std::filesystem::path> paths;
        for (std::filesystem::directory_iterator i(path,error), end; !error && i != end; i.increment(error))
            paths.push_back(i->path());
        std::sort(paths.begin(),paths.end());
        return paths;
    }

    void sampleThreads(json& rows, int web_pid, int engine_pid, double elapsed) {
        decltype(previous_threads) current;
        for (int pid : {engine_pid,web_pid}) {
            for (const auto& task : entries("/proc/"+std::to_string(pid)+"/task")) {
                std::ifstream stat(task/"stat");
                std::string line;
                if (!std::getline(stat,line)) continue;
                // The comm field may contain spaces or closing parentheses.
                const auto open = line.find('('), close = line.rfind(')');
                if (open == std::string::npos || close == std::string::npos || close <= open) continue;
                const auto name = line.substr(open+1,close-open-1);
                std::istringstream id(line.substr(0,open)), fields(line.substr(close+1));
                int tid, core;
                uint64_t user, system, started;
                std::string field;
                if (!(id >> tid)) continue;
                for (int number=3; number<14; ++number) fields >> field;
                fields >> user >> system;
                for (int number=16; number<22; ++number) fields >> field;
                fields >> started;
                for (int number=23; number<39; ++number) fields >> field;
                if (!(fields >> core)) continue;

                std::ifstream status(task/"status");
                std::string mask;
                while (std::getline(status,line)) {
                    if (line.rfind("Cpus_allowed_list:",0) != 0) continue;
                    std::istringstream value(line.substr(18));
                    value >> mask;
                    break;
                }
                const auto key = std::make_pair(pid,tid);
                const auto ticks = user+system;
                current.emplace(key,ThreadCounters{ticks,started});
                json usage = nullptr;
                const auto old = previous_threads.find(key);
                if (ticks_per_second > 0 && elapsed > 0 && old != previous_threads.end()
                    && started == old->second.started && ticks >= old->second.ticks)
                    usage = std::min(100.0,100.0*(ticks-old->second.ticks)/(elapsed*ticks_per_second));
                rows.push_back({{"pid",pid},{"tid",tid},{"name",name},{"cpus",mask},
                                {"last_cpu",core},{"cpu_percent",usage}});
            }
        }
        previous_threads = std::move(current);
    }

    void sampleCores(json& rows, double elapsed) {
        decltype(previous_idle_ticks) current;
        std::ifstream stat("/proc/stat");
        std::string line;
        std::getline(stat,line);
        while (std::getline(stat,line) && line.rfind("cpu",0) == 0) {
            std::istringstream fields(line.substr(3));
            int core;
            uint64_t user,nice,system,idle,wait;
            if (!(fields >> core >> user >> nice >> system >> idle >> wait)) continue;
            const auto idle_ticks = idle+wait;
            current.emplace(core,idle_ticks);
            json usage = nullptr;
            const auto old = previous_idle_ticks.find(core);
            // Some kernels undercount busy ticks, so use monotonic elapsed time as core capacity.
            if (ticks_per_second > 0 && elapsed > 0 && old != previous_idle_ticks.end() && idle_ticks >= old->second)
                usage = std::max(0.0,100.0*(1.0-(idle_ticks-old->second)/(elapsed*ticks_per_second)));
            rows.push_back({{"cpu",core},{"cpu_percent",usage}});
        }
        previous_idle_ticks = std::move(current);
    }

public:
    json read(Shared& shared, int child) {
        std::lock_guard<std::mutex> lock(mutex);
        const auto now = nowNs();
        if (!sampled_ns || now-sampled_ns >= 1000000000ULL) {
            const auto elapsed = sampled_ns ? (now-sampled_ns)/1e9 : 0.0;
            sampled_ns = now;
            snapshot = {{"web_pid",getpid()},{"engine_pid",child},{"sample_interval_s",elapsed},
                        {"threads",json::array()},{"cores",json::array()},
                        {"temperatures",json::array()},{"frequency",json::array()}};
            sampleThreads(snapshot["threads"],getpid(),child,elapsed);
            sampleCores(snapshot["cores"],elapsed);
            for (const auto& zone : entries("/sys/class/thermal")) {
                const auto id = zone.filename().string();
                if (id.rfind("thermal_zone",0) != 0) continue;
                std::ifstream type(zone/"type"), temp(zone/"temp");
                std::string name;
                int milli_celsius;
                if (std::getline(type,name) && temp >> milli_celsius)
                    snapshot["temperatures"].push_back({{"zone",id},{"name",name},{"celsius",milli_celsius/1000.0}});
            }
            for (const auto& path : entries("/sys/devices/system/cpu/cpufreq")) {
                const auto name = path.filename().string();
                if (name.rfind("policy",0) != 0) continue;
                json policy = {{"policy",name}};
                for (const char* key : {"scaling_governor","scaling_min_freq","scaling_max_freq","scaling_cur_freq"}) {
                    std::ifstream input(path/key);
                    if (input) policy[key] = std::string(std::istreambuf_iterator<char>(input),{});
                }
                snapshot["frequency"].push_back(std::move(policy));
            }
        }
        auto data = snapshot;
        data["preview_clients"] = shared.preview_clients.load();
        data["coordinate_clients"] = shared.coordinate_clients.load();
        return data;
    }
};
int runWeb(Shared& shared,const std::string& runtime,const std::string& web,const std::string& host,int port,int child){
    RuntimeDiagnostics diagnostics;
    std::atomic<int> detection_clients{0};
    constexpr size_t workflow_limit=64*1024*1024;
    httplib::Server server;server.new_task_queue=[](){return new httplib::ThreadPool(18);};server.set_payload_max_length(workflow_limit);server.set_read_timeout(5);server.set_write_timeout(3);server.set_tcp_nodelay(true);
    std::mutex arm_import;
    std::mutex arm_mode;
    server.set_exception_handler([](const httplib::Request&,httplib::Response& res,auto&& error){
        if constexpr(std::is_same_v<std::decay_t<decltype(error)>,std::exception_ptr>){try{if(error)std::rethrow_exception(error);}catch(const std::exception& e){reply(res,{{"error",e.what()}},500);}}
        else reply(res,{{"error",error.what()}},500);
    });
    std::mutex cache_mu;json cache;
    auto report=[&](bool raw){
        Profiler profiler(shared);json progress=profiler.progress();if(progress.value("state","idle")=="idle"||!progress.value("stats_ready",false))return progress;
        std::lock_guard<std::mutex> lock(cache_mu);
        if(cache.is_null()||cache.value("id","")!=progress.value("id",""))cache=profiler.report(true);
        json value=cache;if(!raw)value.erase("samples");return value;
    };
    server.Get("/api/status",[&](const auto&,auto& res){res.set_header("Cache-Control","no-store");res.set_content(statusPacket(shared),"application/json; charset=utf-8");});
    server.Get("/api/coordinates",[&](const auto&,auto& res){res.set_header("Cache-Control","no-store");res.set_content(coordinatesPacket(shared),"application/json; charset=utf-8");});
    server.Get("/api/runtime",[&](const auto&,auto& res){
        auto data=diagnostics.read(shared,child);
        data["detection_clients"]=detection_clients.load();
        reply(res,data);
    });
    server.Get("/api/arm",[&](const auto&,auto& res){reply(res,rpc(runtime,{{"action","arm_status"}}));});
    server.Get("/api/arm/calibration", [](const auto&, auto& res) {
        reply(res, {{"running", calibrationRunning()}});
    });
    auto calibrationCommand = [&](bool start) {
        return [&, start](const httplib::Request& req, httplib::Response& res) {
            if (!permitted(req, res)) return;
            std::lock_guard<std::mutex> lock(arm_mode);
            if (start) {
                const auto state = rpc(runtime, {{"action", "arm_status"}});
                if (state.contains("error")) { reply(res, state, 503); return; }
                if (state.at("enabled").get<bool>()) {
                    reply(res, {{"error", "请先停止 aptag 机械臂追踪"}}, 409);
                    return;
                }
            }
            if (!setCalibrationService(start ? "start" : "stop")) {
                reply(res, {{"error", start ? "标定服务启动失败" : "标定服务停止失败"}}, 503);
                return;
            }
            reply(res, {{"running", start}});
        };
    };
    server.Post("/api/arm/calibration/start", calibrationCommand(true));
    server.Post("/api/arm/calibration/stop", calibrationCommand(false));
    server.Get("/arm-calibration", [](const auto&, auto& res) { res.set_redirect("/arm-calibration/"); });
    server.Get(R"(/arm-calibration/.*)", proxyCalibration);
    server.Post(R"(/arm-calibration/api/.*)", proxyCalibration);
    server.Get(R"(/api/arm/slice/([0-9]{1,2}))",[&](const httplib::Request& req,httplib::Response& res){
        auto data=rpc(runtime,{{"action","arm_slice"},{"index",std::stoi(req.matches[1].str())}});
        reply(res,data,data.contains("error")?400:200);
    });
    server.Post("/api/arm/import",[&](const httplib::Request& req,httplib::Response& res){
        if(!permitted(req,res))return;
        std::unique_lock<std::mutex> lock(arm_import,std::try_to_lock);
        if(!lock){reply(res,{{"error","已有机械臂工作流正在导入"}},409);return;}
        if(req.body.empty()||req.body.size()>workflow_limit){reply(res,{{"error","请选择不超过 64 MiB 的工作流 JSON"}},400);return;}
        try {
            const auto data=importArmWorkflow(runtime,web,req.body);
            reply(res,data,data.contains("error")?400:200);
        }catch(const std::exception& e){reply(res,{{"error",e.what()}},400);}
    });
    server.Get("/api/performance",[&](const auto&,auto& res){reply(res,report(false));});
    server.Get("/api/performance/report\\.(json|csv)",[&](const httplib::Request& req,httplib::Response& res){
        auto data=report(true);if(!data.value("stats_ready",false)){reply(res,{{"error","请结束测试后下载报告"}},409);return;}
        std::string kind=req.matches[1],name="performance-"+data.value("id","")+"."+kind;res.set_header("Content-Disposition","attachment; filename="+name);res.set_header("Cache-Control","no-store");
        if(kind=="json"){res.set_content(data.dump(2),"application/json; charset=utf-8");return;}
        std::ostringstream csv;csv<<"\xEF\xBB\xBFmetric,label,stream,unit,count,min,max,mean,p50,p90,p95,p99,p999,stddev\r\n";csv.precision(12);
        for(auto& spec:metricSpecs){auto metric=data["metrics"][spec.key];csv<<spec.key<<','<<'"'<<spec.label<<'"'<<','<<metric["stream"].get<std::string>()<<",ms";
            for(const char* key:{"count","min","max","mean","p50","p90","p95","p99","p999","stddev"}){csv<<',';if(!metric["statistics"].is_null())csv<<metric["statistics"][key];}csv<<"\r\n";}
        res.set_content(csv.str(),"text/csv; charset=utf-8");
    });
    auto command=[&](std::string action){return [&,action](const httplib::Request& req,httplib::Response& res){
        if(!permitted(req,res))return;
        if(req.body.size()>65536){reply(res,{{"error","请求过大"}},413);return;}
        try{json body=req.body.empty()?json::object():json::parse(req.body);if(!body.is_object())throw std::runtime_error("JSON object required");
            json request={{"action",action}};if(action=="config"||action=="arm_config")request["config"]=body;if(action=="test_start")request["duration_s"]=body.value("duration_s",30.);
            std::unique_lock<std::mutex> import_lock(arm_import,std::defer_lock);
            std::unique_lock<std::mutex> mode_lock(arm_mode,std::defer_lock);
            if(action=="arm_recovery") {
                if(!req.has_header("Content-Type")||req.get_header_value("Content-Type").find("application/json")!=0)
                    throw std::runtime_error("需要 JSON");
                request["body"]=body;
            }
            const auto op=action=="arm_recovery"?body.value("op",""):std::string{};
            if(action=="arm_start"||op=="teach"||op=="overviewPickup"||op=="writeProtection"||
               op=="jawSave"||op=="jawReset"||op=="jawTest"||op=="jawRead"||op=="jaw"){
                mode_lock.lock();
                if(calibrationRunning()){
                    reply(res,{{"error","请先停止机械臂标定服务"}},409);
                    return;
                }
            }
            if(action=="arm_clear"){
                if(!import_lock.try_lock()){reply(res,{{"error","已有机械臂工作流正在导入"}},409);return;}
                request["workflow_key"]=body.at("workflow_key");
            }
            auto result=rpc(runtime,request);if(result.contains("error")){reply(res,result,400);return;}
            if(action=="test_stop")result=report(false);reply(res,result);
        }catch(const std::exception& e){reply(res,{{"error",e.what()}},400);}
    };};
    server.Post("/api/config",command("config"));server.Post("/api/camera/start",command("camera_start"));server.Post("/api/camera/stop",command("camera_stop"));
    server.Post("/api/arm/recovery",command("arm_recovery"));
    server.Post("/api/arm/config",command("arm_config"));
    server.Post("/api/arm/clear",command("arm_clear"));
    server.Post("/api/arm/start",command("arm_start"));server.Post("/api/arm/stop",command("arm_stop"));
    server.Post("/api/arm/emergency",command("arm_emergency"));
    server.Post("/api/arm/grasp",command("arm_grasp"));
    server.Post("/api/arm/release",command("arm_release"));
    server.Post("/api/performance/start",command("test_start"));server.Post("/api/performance/stop",command("test_stop"));
    server.Get("/api/arm/target/stream",resultStream(shared,shared.target_clients,"target",true));
    server.Get("/api/coordinates/stream",resultStream(shared,shared.coordinate_clients,"coordinates"));
    server.Get("/api/detections/stream",resultStream(shared,detection_clients,"detections"));
    server.Get("/video_feed",[&](const httplib::Request& req,httplib::Response& res){
        if(shared.preview_clients.fetch_add(1)>=2){shared.preview_clients--;reply(res,{{"error","Preview stream limit is 2"}},503);return;}
        const bool demo=req.has_param("demo");
        if(demo)++shared.demo_preview_clients;
        auto seq=std::make_shared<uint64_t>(0);res.set_header("Cache-Control","no-store");
        res.set_chunked_content_provider("multipart/x-mixed-replace; boundary=frame",[&,seq](size_t,httplib::DataSink& sink){
            std::vector<uint8_t> jpeg;{PacketLock lock(shared);waitPacket(shared,*seq,true);if(shared.shutdown){sink.done();return false;}
                if(shared.preview_seq!=*seq&&shared.jpeg_size){*seq=shared.preview_seq;jpeg.assign(shared.jpeg,shared.jpeg+shared.jpeg_size);}else *seq=shared.preview_seq;}
            if(jpeg.empty())return sink.write("\r\n",2);
            std::string header="--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "+std::to_string(jpeg.size())+"\r\n\r\n";
            return sink.write(header.data(),header.size())&&sink.write(reinterpret_cast<char*>(jpeg.data()),jpeg.size())&&sink.write("\r\n",2);
        },[&,demo](bool){if(demo)--shared.demo_preview_clients;--shared.preview_clients;});
    });
    if(!server.set_mount_point("/",web))throw std::runtime_error("Web asset directory not found: "+web);
    bool engine_exited=false;std::atomic<bool> finished{false};
    std::thread monitor([&]{while(!finished){int status=0;pid_t result=waitpid(child,&status,WNOHANG);if(result==child){engine_exited=true;std::cerr<<"Engine exited: "<<status<<std::endl;}
        if(interrupted||engine_exited){shared.shutdown=true;pthread_cond_broadcast(&shared.packet_cv);server.stop();break;}std::this_thread::sleep_for(std::chrono::milliseconds(100));}});
    std::cout<<"AprilTag C++ listening on "<<host<<":"<<port<<std::endl;
    bool listened=server.listen(host.c_str(),port);finished=true;shared.shutdown=true;pthread_cond_broadcast(&shared.packet_cv);monitor.join();
    if(!engine_exited){kill(child,SIGTERM);waitpid(child,nullptr,0);}return listened&&!engine_exited?0:1;
}
}
