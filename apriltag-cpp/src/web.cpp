#include "service.hpp"
#include <httplib.h>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <type_traits>
#include <sys/wait.h>
#include <unistd.h>

namespace apt {
static void reply(httplib::Response& r,const json& data,int status=200){r.status=status;r.set_header("Cache-Control","no-store");r.set_content(data.dump(),"application/json; charset=utf-8");}
static bool permitted(const httplib::Request& req,httplib::Response& res){
    if(req.has_header("Origin")){
        auto origin=req.get_header_value("Origin"),host=req.get_header_value("Host");
        if(origin!="http://"+host&&origin!="https://"+host){reply(res,{{"error","Cross-origin command denied"}},403);return false;}
    }return true;
}
static void waitPacket(Shared& s,uint64_t sequence,bool preview){
    uint64_t end=nowNs()+1000000000ULL;timespec until{time_t(end/1000000000ULL),long(end%1000000000ULL)};
    while(!s.shutdown&&(preview?s.preview_seq:s.coordinate_seq)==sequence){int rc=pthread_cond_timedwait(&s.packet_cv,&s.packet_mu,&until);if(rc==EOWNERDEAD)pthread_mutex_consistent(&s.packet_mu);else if(rc)break;}
}
static json diagnostics(Shared& shared,int child){
    json data={{"web_pid",getpid()},{"engine_pid",child},{"threads",json::array()},{"frequency",json::array()}};
    auto tasks=[&](int pid){auto dir="/proc/"+std::to_string(pid)+"/task";if(!std::filesystem::exists(dir))return;
        for(const auto& entry:std::filesystem::directory_iterator(dir)){
            std::string status=readFile(entry.path().string()+"/status"),mask,name;std::istringstream lines(status);std::string line;
            while(std::getline(lines,line)){if(line.rfind("Name:",0)==0)name=line.substr(6);if(line.rfind("Cpus_allowed_list:",0)==0)mask=line.substr(19);}
            data["threads"].push_back({{"pid",pid},{"tid",std::stoi(entry.path().filename())},{"name",name},{"cpus",mask}});
        }};tasks(getpid());tasks(child);
    for(const auto& entry:std::filesystem::directory_iterator("/sys/devices/system/cpu/cpufreq")){
        if(!entry.is_directory()||entry.path().filename().string().rfind("policy",0)!=0)continue;
        json policy={{"policy",entry.path().filename().string()}};for(const char* key:{"scaling_governor","scaling_min_freq","scaling_max_freq","scaling_cur_freq"})try{policy[key]=readFile(entry.path().string()+"/"+key);}catch(...){}data["frequency"].push_back(policy);
    }
    data["preview_clients"]=shared.preview_clients.load();data["coordinate_clients"]=shared.coordinate_clients.load();return data;
}
int runWeb(Shared& shared,const std::string& runtime,const std::string& web,const std::string& host,int port,int child){
    httplib::Server server;server.new_task_queue=[](){return new httplib::ThreadPool(14);};server.set_payload_max_length(65536);server.set_read_timeout(5);server.set_write_timeout(3);server.set_tcp_nodelay(true);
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
    server.Get("/api/runtime",[&](const auto&,auto& res){reply(res,diagnostics(shared,child));});
    server.Get("/api/control",[&](const auto&,auto& res){reply(res,rpc(runtime,{{"action","control_status"}}));});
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
        try{json body=req.body.empty()?json::object():json::parse(req.body);if(!body.is_object())throw std::runtime_error("JSON object required");
            json request={{"action",action}};if(action=="config")request["config"]=body;if(action=="test_start")request["duration_s"]=body.value("duration_s",30.);
            auto result=rpc(runtime,request);if(result.contains("error")){reply(res,result,400);return;}
            if(action=="test_stop")result=report(false);reply(res,result);
        }catch(const std::exception& e){reply(res,{{"error",e.what()}},400);}
    };};
    server.Post("/api/config",command("config"));server.Post("/api/camera/start",command("camera_start"));server.Post("/api/camera/stop",command("camera_stop"));
    server.Post("/api/control/start",command("control_start"));server.Post("/api/control/stop",command("control_stop"));
    server.Post("/api/performance/start",command("test_start"));server.Post("/api/performance/stop",command("test_stop"));
    server.Get("/api/coordinates/stream",[&](const auto&,httplib::Response& res){
        if(shared.coordinate_clients.fetch_add(1)>=4){shared.coordinate_clients--;reply(res,{{"error","Coordinate stream limit is 4"}},503);return;}
        auto seq=std::make_shared<uint64_t>(0);res.set_header("Cache-Control","no-cache");res.set_header("X-Accel-Buffering","no");
        // cpp-httplib 0.10.x excludes this exact MIME type from compression.
        // Appending charset would enable gzip/Brotli buffering of live events.
        res.set_chunked_content_provider("text/event-stream",[&,seq](size_t,httplib::DataSink& sink){
            std::string data;{PacketLock lock(shared);waitPacket(shared,*seq,false);if(shared.shutdown){sink.done();return false;}
                if(shared.coordinate_seq!=*seq){*seq=shared.coordinate_seq;data="id: "+std::to_string(*seq)+"\nevent: coordinates\ndata: "+std::string(shared.coordinates,shared.coordinate_size)+"\n\n";}else data=": heartbeat\n\n";}
            return sink.write(data.data(),data.size());
        },[&](bool){shared.coordinate_clients--;});
    });
    server.Get("/video_feed",[&](const auto&,httplib::Response& res){
        if(shared.preview_clients.fetch_add(1)>=2){shared.preview_clients--;reply(res,{{"error","Preview stream limit is 2"}},503);return;}
        auto seq=std::make_shared<uint64_t>(0);res.set_header("Cache-Control","no-store");
        res.set_chunked_content_provider("multipart/x-mixed-replace; boundary=frame",[&,seq](size_t,httplib::DataSink& sink){
            std::vector<uint8_t> jpeg;{PacketLock lock(shared);waitPacket(shared,*seq,true);if(shared.shutdown){sink.done();return false;}
                if(shared.preview_seq!=*seq&&shared.jpeg_size){*seq=shared.preview_seq;jpeg.assign(shared.jpeg,shared.jpeg+shared.jpeg_size);}else *seq=shared.preview_seq;}
            if(jpeg.empty())return sink.write("\r\n",2);
            std::string header="--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "+std::to_string(jpeg.size())+"\r\n\r\n";
            return sink.write(header.data(),header.size())&&sink.write(reinterpret_cast<char*>(jpeg.data()),jpeg.size())&&sink.write("\r\n",2);
        },[&](bool){shared.preview_clients--;});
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
