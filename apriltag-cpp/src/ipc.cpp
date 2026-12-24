#include "ipc.hpp"
#include <cerrno>
#include <cmath>
#include <fcntl.h>
#include <filesystem>
#include <numeric>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace apt {
static constexpr uint64_t Magic=0x4150544147435054ULL;
SharedMap::SharedMap(const std::string& path,bool create){
    fd_=open(path.c_str(),O_RDWR|O_CLOEXEC|(create?O_CREAT:0),0600);if(fd_<0)throw std::runtime_error("Cannot open shared memory");
    if(create&&ftruncate(fd_,sizeof(Shared)))throw std::runtime_error("Cannot size shared memory");
    void* data=mmap(nullptr,sizeof(Shared),PROT_READ|PROT_WRITE,MAP_SHARED,fd_,0);if(data==MAP_FAILED)throw std::runtime_error("Cannot map shared memory");ptr=static_cast<Shared*>(data);
    if(create){new(ptr)Shared();pthread_mutexattr_t ma;pthread_mutexattr_init(&ma);pthread_mutexattr_setpshared(&ma,PTHREAD_PROCESS_SHARED);pthread_mutexattr_setrobust(&ma,PTHREAD_MUTEX_ROBUST);pthread_mutex_init(&ptr->packet_mu,&ma);pthread_mutexattr_destroy(&ma);
        pthread_condattr_t ca;pthread_condattr_init(&ca);pthread_condattr_setpshared(&ca,PTHREAD_PROCESS_SHARED);pthread_condattr_setclock(&ca,CLOCK_MONOTONIC);pthread_cond_init(&ptr->packet_cv,&ca);pthread_condattr_destroy(&ca);ptr->magic=Magic;
    }else if(ptr->magic!=Magic)throw std::runtime_error("Shared-memory version mismatch");
}
SharedMap::~SharedMap(){if(ptr)munmap(ptr,sizeof(Shared));if(fd_>=0)::close(fd_);}
PacketLock::PacketLock(Shared& s):s_(s){int rc=pthread_mutex_lock(&s.packet_mu);if(rc==EOWNERDEAD)pthread_mutex_consistent(&s.packet_mu);else if(rc)throw std::runtime_error("Shared packet lock failed");}
void publishPackets(Shared& s,const std::string& coordinates,const std::string& status,const std::string& target,uint64_t expires){
    if(coordinates.size()>CoordinatesCapacity||status.size()>StatusCapacity)throw std::runtime_error("Result packet exceeds fixed capacity");
    {PacketLock l(s);std::memcpy(s.coordinates,coordinates.data(),coordinates.size());s.coordinate_size=coordinates.size();++s.coordinate_seq;
     s.target_size=target.size()<=sizeof(s.target)?target.size():0;
     s.target_expires=expires;
     std::memcpy(s.target,target.data(),s.target_size);
     std::memcpy(s.status,status.data(),status.size());s.status_size=status.size();}pthread_cond_broadcast(&s.packet_cv);
}
void publishJpeg(Shared& s,const std::vector<uchar>& jpeg){if(jpeg.size()>JpegCapacity)return;{PacketLock l(s);std::memcpy(s.jpeg,jpeg.data(),jpeg.size());s.jpeg_size=jpeg.size();++s.preview_seq;}pthread_cond_broadcast(&s.packet_cv);}
std::string statusPacket(Shared& s){PacketLock l(s);return s.status_size<=StatusCapacity?std::string(s.status,s.status_size):"{}";}
std::string coordinatesPacket(Shared& s){PacketLock l(s);return s.coordinate_size<=CoordinatesCapacity?std::string(s.coordinates,s.coordinate_size):"{}";}

void Profiler::start(double duration,const json& cfg){
    if(!std::isfinite(duration)||duration<1||duration>120)throw std::runtime_error("Test duration must be 1..120 seconds");
    int state=s_.test_state.load();if(state!=Idle&&state!=Complete)throw std::runtime_error("A performance test is active");
    if(!s_.test_state.compare_exchange_strong(state,Preparing))throw std::runtime_error("Test state changed; retry");
    while(s_.test_readers.load())std::this_thread::sleep_for(std::chrono::milliseconds(1));
    std::string config=cfg.dump();if(config.size()>=sizeof(s_.test_config)){s_.test_state.store(state);throw std::runtime_error("Test configuration too large");}
    std::strcpy(s_.test_config,config.c_str());std::strncpy(s_.test_started_at,isoTime().c_str(),sizeof(s_.test_started_at)-1);
    uint64_t now=nowNs();s_.test_generation=now;s_.test_start_ns=now;s_.test_end_ns=now+uint64_t(duration*1e9);s_.test_finished_ns=0;s_.test_reason=0;
    for(size_t n=0;n<StreamCount;++n){s_.counts[n]=0;s_.overflows[n]=0;}s_.test_state.store(Collecting,std::memory_order_release);
}
void Profiler::finish(int reason){
    int expected=Collecting;if(!s_.test_state.compare_exchange_strong(expected,Finalizing))return;
    uint64_t now=nowNs();s_.test_reason=now>=s_.test_end_ns.load()?0:reason;
    while(s_.test_active_writers.load(std::memory_order_acquire))std::this_thread::sleep_for(std::chrono::microseconds(100));
    s_.test_finished_ns=std::min(now,s_.test_end_ns.load());s_.test_state.store(Complete,std::memory_order_release);
}
void Profiler::record(Stream stream,Sample sample,uint64_t stage_start){
    if(s_.test_state.load(std::memory_order_acquire)!=Collecting)return;
    s_.test_active_writers.fetch_add(1,std::memory_order_acq_rel);
    uint64_t now=nowNs();
    if(s_.test_state.load(std::memory_order_acquire)==Collecting&&now<s_.test_end_ns.load()&&stage_start>=s_.test_start_ns.load()){
        uint32_t index=s_.counts[stream].load(std::memory_order_relaxed);
        while(index<SampleLimit&&!s_.counts[stream].compare_exchange_weak(index,index+1,std::memory_order_acq_rel)){}
        if(index<SampleLimit){sample.at_ns=now;sample.generation=s_.test_generation;s_.samples[stream][index]=sample;}else s_.overflows[stream].fetch_add(1);
    }s_.test_active_writers.fetch_sub(1,std::memory_order_release);
}
static const char* streamName(size_t n){static const char* names[]={"capture","detection","output","preview","discovery"};return names[n];}
json Profiler::progress(){
    if(s_.test_state==Collecting&&nowNs()>=s_.test_end_ns.load())finish(0);
    s_.test_readers.fetch_add(1,std::memory_order_acq_rel);
    int state=s_.test_state.load(std::memory_order_acquire);if(state==Idle||state==Preparing){s_.test_readers.fetch_sub(1);return {{"state","idle"}};}
    double elapsed=(std::min(s_.test_finished_ns.load()?s_.test_finished_ns.load():nowNs(),s_.test_end_ns.load())-s_.test_start_ns.load())/1e9;
    json counts=json::object(),fps=json::object(),overflow=json::object();for(size_t n=0;n<StreamCount;++n){uint32_t count=s_.counts[n];counts[streamName(n)]=count;fps[streamName(n)]=elapsed>0?count/elapsed:0;overflow[streamName(n)]=uint32_t(s_.overflows[n]);}
    int reason=s_.test_reason;const char* reasons[]={"completed","manual","camera_stopped","camera_error"};
    json result={{"id",std::to_string(s_.test_generation.load())},{"state",state==Complete?(reason?"stopped":"completed"):"running"},
        {"reason",state==Complete?json(reasons[std::clamp(reason,0,3)]):json(nullptr)},
        {"started_at",std::string(s_.test_started_at)},{"duration_s",(s_.test_end_ns.load()-s_.test_start_ns.load())/1e9},
        {"elapsed_s",elapsed},{"sample_counts",counts},{"observed_fps",fps},{"sample_overflows",overflow},
        {"stats_ready",state==Complete},{"metrics",json::object()},{"scan_counts",json::object()},
        {"roi_reason_counts",json::object()},{"timestamp_sources",json::object()},{"tagged_frames",0}};
    s_.test_readers.fetch_sub(1,std::memory_order_release);return result;
}
json distribution(std::vector<double> values){
    if(values.empty())return nullptr;
    std::sort(values.begin(),values.end());double mean=std::accumulate(values.begin(),values.end(),0.)/values.size(),variance=0;
    for(double v:values)variance+=(v-mean)*(v-mean);
    auto percentile=[&](double p){double at=(values.size()-1)*p;size_t lo=size_t(at),hi=std::min(lo+1,values.size()-1);return values[lo]+(values[hi]-values[lo])*(at-lo);};
    return {{"count",values.size()},{"min",values.front()},{"max",values.back()},{"mean",mean},{"stddev",std::sqrt(variance/values.size())},
        {"p50",percentile(.5)},{"p90",percentile(.9)},{"p95",percentile(.95)},{"p99",percentile(.99)},{"p999",percentile(.999)}};
}
json Profiler::report(bool include_samples){
    json out=progress();if(out["state"]=="idle"||!out["stats_ready"].get<bool>())return out;
    s_.test_readers.fetch_add(1,std::memory_order_acq_rel);
    if(s_.test_state.load(std::memory_order_acquire)!=Complete||std::to_string(s_.test_generation.load())!=out["id"].get<std::string>()){s_.test_readers.fetch_sub(1);return progress();}
    std::array<std::vector<Sample>,StreamCount> samples;
    json config;
    try{for(size_t n=0;n<StreamCount;++n){size_t count=std::min(size_t(s_.counts[n].load()),SampleLimit);samples[n].assign(s_.samples[n].begin(),s_.samples[n].begin()+count);}config=json::parse(s_.test_config);}
    catch(...){s_.test_readers.fetch_sub(1);throw;}s_.test_readers.fetch_sub(1,std::memory_order_release);
    out["config"]=config;json metrics=json::object(),scans=json::object(),reasons=json::object(),sources=json::object();size_t tagged=0;
    for(size_t k=0;k<MetricCount;++k){std::vector<double> values;for(const auto& v:samples[metricSpecs[k].stream])if(std::isfinite(v.values[k]))values.push_back(v.values[k]);
        metrics[metricSpecs[k].key]={{"label",metricSpecs[k].label},{"stream",streamName(metricSpecs[k].stream)},{"unit","ms"},{"statistics",distribution(std::move(values))}};}
    for(const auto& v:samples[DetectionStream]){std::string mode=scanName(v.scan),reason=reasonName(v.reason);scans[mode]=scans.value(mode,0)+1;reasons[reason]=reasons.value(reason,0)+1;tagged+=v.tags>0;}
    for(const auto& v:samples[CaptureStream]){std::string name=v.source==1?"start_of_exposure":v.source==0?"end_of_frame":"unknown";sources[name]=sources.value(name,0)+1;}
    out["metrics"]=metrics;out["scan_counts"]=scans;out["roi_reason_counts"]=reasons;out["timestamp_sources"]=sources;out["tagged_frames"]=tagged;
    json grouped=json::object();for(int mode=Full;mode<=Fallback;++mode){json group=json::object();
        for(Metric key:{DetectorMs,DetectMs,FrameAgeMs,DriverCoordinatesMs}){std::vector<double> values;for(const auto& s:samples[DetectionStream])if(s.scan==mode&&std::isfinite(s.values[key]))values.push_back(s.values[key]);group[metricSpecs[key].key]=distribution(std::move(values));}
        grouped[scanName(mode)]=group;
    }out["statistics_by_scan"]=grouped;
    out["percentile_method"]="linear interpolation at (N-1)*p";
    out["notes"]={"采样使用固定容量共享内存；统计在独立Web进程中仅于结束后计算并缓存。","驱动时间戳来源依相机标志，不含网络和客户端处理。","不同流水线样本数不同，异步阶段百分位不能直接相加。","discovery_ms 为独立后台搜索耗时，不属于当前坐标处理延迟；后台只提供位置提示，坐标始终来自当前帧。"};
    if(include_samples){json raw=json::object();for(size_t n=0;n<StreamCount;++n){json rows=json::array();for(const auto& s:samples[n]){
        json row={{"elapsed_s",(s.at_ns-uint64_t(std::stoull(out["id"].get<std::string>())))/1e9},{"camera_frame_id",s.frame_id}};
        for(size_t k=0;k<MetricCount;++k)if(std::isfinite(s.values[k]))row[metricSpecs[k].key]=s.values[k];
        if(n==DetectionStream){row["scan_mode"]=scanName(s.scan);row["roi_skip_reason"]=reasonName(s.reason);row["tag_count"]=s.tags;row["roi_area_ratio"]=s.area;row["roi_candidate_area_ratio"]=s.candidate_area;}
        if(n==DiscoveryStream)row["tag_count"]=s.tags;
        if(n==CaptureStream){row["driver_timestamp_ns"]=s.driver_ns;row["dequeued_monotonic_ns"]=s.dequeued_ns;row["decoded_monotonic_ns"]=s.decoded_ns;row["driver_timestamp_source"]=s.source==1?"start_of_exposure":s.source==0?"end_of_frame":"unknown";
            row["driver_sequence"]=s.sequence;row["driver_sequence_gaps"]=s.gaps;row["capture_skipped"]=s.skipped;row["encoded_bytes"]=s.encoded_bytes;
        }rows.push_back(row);}raw[streamName(n)]=rows;}out["samples"]=raw;}
    return out;
}
static sockaddr_un address(const std::string& runtime){sockaddr_un a{};a.sun_family=AF_UNIX;std::string path=runtime+"/control.sock";if(path.size()>=sizeof(a.sun_path))throw std::runtime_error("Runtime path too long");std::strcpy(a.sun_path,path.c_str());return a;}
json rpc(const std::string& runtime,const json& request){int fd=socket(AF_UNIX,SOCK_SEQPACKET|SOCK_CLOEXEC,0);if(fd<0)throw std::runtime_error("Cannot create control socket");
    timeval timeout{8,0};setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));setsockopt(fd,SOL_SOCKET,SO_SNDTIMEO,&timeout,sizeof(timeout));
    auto addr=address(runtime);if(connect(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))){::close(fd);throw std::runtime_error("Engine control unavailable");}
    auto payload=request.dump();ssize_t sent=send(fd,payload.data(),payload.size(),MSG_NOSIGNAL);std::array<char,65536> data{};ssize_t size=sent<0?-1:recv(fd,data.data(),data.size(),0);::close(fd);if(size<=0)throw std::runtime_error("Engine control timed out");return json::parse(data.data(),data.data()+size);
}
int controlListener(const std::string& runtime){auto addr=address(runtime);::unlink(addr.sun_path);int fd=socket(AF_UNIX,SOCK_SEQPACKET|SOCK_CLOEXEC,0);if(fd<0)throw std::runtime_error("Cannot create control listener");
    if(bind(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))||listen(fd,8)){::close(fd);throw std::runtime_error("Cannot bind control listener");}return fd;}
}
