#include "parallel_detection.hpp"
#include "object_pool.hpp"
#include "ipc.hpp"
#include "preview_selection.hpp"
#include <filesystem>
#include <iostream>
#include <unistd.h>
using namespace apt;
static void require(bool ok,const char* text){if(!ok)throw std::runtime_error(text);}
static std::shared_ptr<Frame> frame(uint64_t id,uint64_t ms){auto f=std::make_shared<Frame>();f->meta.id=id;f->meta.monotonic=true;f->meta.driver_ns=ms*1000000;f->meta.dequeued_ns=f->meta.driver_ns;return f;}
static std::shared_ptr<Result> result(const ParallelDetection::Job& j){auto r=std::make_shared<Result>();r->meta=j.frame->meta;r->frame=j.frame;return r;}
int main(){try{
    auto camera=frame(100,10);auto older=frame(99,5);auto marked=std::make_shared<Result>();marked->meta=older->meta;marked->frame=older;marked->count=1;
    auto live=selectPreview(camera,{},0,15000000,30);require(live.frame==camera&&!live.overlay,"No-target preview depended on detection output");
    live=selectPreview(camera,marked,98,15000000,30);require(live.frame==older&&live.overlay==marked,"Fresh annotation lost its corresponding image");
    live=selectPreview(camera,marked,98,40000000,30);require(live.frame==camera&&!live.overlay,"Expired detection blocked live preview or drew stale tags");
    live=selectPreview(camera,marked,98,40000000,100);require(live.overlay==marked&&live.frame==older,"Preview incorrectly inherited the 30 ms coordinate deadline");
    live=selectPreview(camera,marked,98,106000000,100);require(live.frame==camera&&!live.overlay,"Preview annotation outlived its separate 100 ms window");
    PreviewResults preview_results;preview_results.put(marked);auto late=std::make_shared<Result>();late->meta.id=98;preview_results.put(late);uint64_t preview_sequence=0;
    require(preview_results.peek(preview_sequence)==marked,"Late older detection replaced newer preview annotation");
    preview_results.clear();require(!preview_results.peek(preview_sequence),"Cleared preview retained annotations");
    live=selectPreview(camera,marked,99,15000000,30);require(live.frame==camera&&!live.overlay,"Preview moved backwards to an older detection");
    require(!selectPreview(camera,{},100,15000000,30).frame,"Preview repeated an old camera frame");
    ParallelDetection q(2,30);q.submit(frame(1,1),1000000);q.submit(frame(2,6),6000000);
    auto a=q.tryJob(0),b=q.tryJob(1);require(a&&b,"Round robin did not assign independent lanes");
    q.finish(1,2,result(*b),10000000);require(!q.poll(10000000),"Later frame bypassed unfinished predecessor");
    q.finish(0,1,result(*a),11000000);auto first=q.poll(11000000),second=q.poll(11000000);
    require(first&&second&&first->result->meta.id==1&&second->result->meta.id==2,"Results were not ordered");
    ParallelDetection timeout(2,30);timeout.submit(frame(10,1),1000000);timeout.submit(frame(11,6),6000000);
    auto slow=timeout.tryJob(0),fast=timeout.tryJob(1);timeout.finish(1,11,result(*fast),20000000);
    require(!timeout.poll(30000000),"Predecessor expired before its deadline");auto released=timeout.poll(32000000);
    require(released&&released->result->meta.id==11,"Expired predecessor blocked completed successor");
    timeout.finish(0,10,result(*slow),40000000);require(!timeout.poll(40000000),"Late result resurrected expired frame");
    require(timeout.stats()["expired_jobs"]==1&&timeout.stats()["late_results"]==1,"Timeout counters incorrect");
    ParallelDetection latest(1,30);latest.submit(frame(20,1),1000000);auto busy=latest.tryJob(0);
    latest.submit(frame(21,2),2000000);latest.submit(frame(22,3),3000000);latest.finish(0,20,result(*busy),4000000);
    auto fresh=latest.tryJob(0);require(fresh&&fresh->frame->meta.id==22,"Pending frames accumulated instead of replacing stale input");
    require(latest.stats()["pending_replaced"]==1,"Pending replacement not recorded");
    ObjectPool<Frame> frames;ObjectPool<Result> results;frames.reset(1);results.reset(1,{},[](Result& r){r.frame.reset();});
    auto lease=frames.acquire();auto alias=lease;lease.reset();require(!frames.acquire(),"Frame recycled while another consumer held it");
    auto r=results.acquire();r->frame=alias;alias.reset();require(!frames.acquire(),"Frame recycled while result held it");r.reset();
    require(bool(frames.acquire()),"Idle result retained frame and exhausted pool");
    std::string path="/tmp/aptag-parallel-tests-"+std::to_string(getpid());
    {SharedMap map(path,true);Profiler p(*map.ptr);p.start(5,json::object());std::vector<std::thread> writers;
        for(int lane=0;lane<4;++lane)writers.emplace_back([&,lane]{for(int i=0;i<1000;++i){Sample s;s.frame_id=lane*1000+i;p.record(DetectionStream,s,nowNs());}});
        for(auto& t:writers)t.join();p.finish();auto report=p.report(true);
        require(report["sample_counts"]["detection"]==4000,"Concurrent profiling lost samples");
        std::vector<bool> ids(4000,false);for(auto& row:report["samples"]["detection"]){size_t id=row["camera_frame_id"];require(id<ids.size()&&!ids[id],"Concurrent profiling duplicated samples");ids[id]=true;}
    }std::filesystem::remove(path);
    std::cout<<"PASS: parallel dispatch, ordered completion, deadline skip, late discard, latest pending, pool ownership, concurrent profiling\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}}
