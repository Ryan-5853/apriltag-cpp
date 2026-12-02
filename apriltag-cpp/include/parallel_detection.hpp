#pragma once
#include "common.hpp"
#include <deque>
#include <optional>

namespace apt {
class ParallelDetection {
public:
    struct Job {std::shared_ptr<Frame> frame;uint64_t deadline=0;};
    struct Completed {std::shared_ptr<Result> result;uint64_t deadline=0;};
private:
    struct Entry {Job job;std::shared_ptr<Result> result;bool done=false;};
    std::mutex mutex_;std::condition_variable changed_;
    std::vector<std::optional<Job>> jobs_;std::vector<bool> busy_;
    std::deque<Entry> order_;std::shared_ptr<Frame> pending_;
    size_t cursor_=0,capacity_;uint64_t budget_,last_input_=0;
    uint64_t submitted_=0,dispatched_=0,replaced_=0,expired_pending_=0,expired_jobs_=0,late_=0,released_=0;
    uint64_t deadline(const Frame& f)const{
        auto ref=f.meta.monotonic&&f.meta.driver_ns&&f.meta.driver_ns<=f.meta.dequeued_ns?f.meta.driver_ns:f.meta.dequeued_ns;
        return ref+budget_;
    }
    void dispatch(uint64_t now){
        if(!pending_)return;
        if(now>=deadline(*pending_)){pending_.reset();++expired_pending_;return;}
        if(order_.size()>=capacity_)return;
        for(size_t n=0;n<jobs_.size();++n){size_t lane=(cursor_+n)%jobs_.size();if(busy_[lane])continue;
            Job job{pending_,deadline(*pending_)};pending_.reset();busy_[lane]=true;jobs_[lane]=job;
            order_.push_back({std::move(job),{},false});cursor_=(lane+1)%jobs_.size();++dispatched_;changed_.notify_all();break;
        }
    }
    std::optional<Completed> pollLocked(uint64_t now){
        while(!order_.empty()){
            auto& e=order_.front();
            if(now>=e.job.deadline||(e.done&&!e.result)){order_.pop_front();++expired_jobs_;dispatch(now);continue;}
            if(!e.done)break;
            Completed out{std::move(e.result),e.job.deadline};order_.pop_front();++released_;dispatch(now);return out;
        }
        dispatch(now);return {};
    }
public:
    ParallelDetection(size_t lanes,double timeout_ms):jobs_(lanes),busy_(lanes,false),capacity_(lanes*2),budget_(uint64_t(timeout_ms*1e6)){
        if(!lanes||lanes>4||!budget_)throw std::runtime_error("Invalid parallel detection policy");
    }
    void submit(std::shared_ptr<Frame> frame,uint64_t now){
        std::lock_guard<std::mutex> lock(mutex_);
        if(frame->meta.id<=last_input_)throw std::runtime_error("Detection input frames must increase");
        last_input_=frame->meta.id;++submitted_;if(pending_)++replaced_;pending_=std::move(frame);dispatch(now);changed_.notify_all();
    }
    std::optional<Job> tryJob(size_t lane){std::lock_guard<std::mutex> lock(mutex_);auto out=std::move(jobs_.at(lane));jobs_[lane].reset();return out;}
    std::optional<Job> waitJob(size_t lane,const std::atomic<bool>& stop){
        std::unique_lock<std::mutex> lock(mutex_);changed_.wait_for(lock,std::chrono::milliseconds(50),[&]{return stop.load()||jobs_.at(lane).has_value();});
        if(stop)return {};
        auto out=std::move(jobs_[lane]);jobs_[lane].reset();return out;
    }
    void finish(size_t lane,uint64_t frame_id,std::shared_ptr<Result> result,uint64_t now){
        std::lock_guard<std::mutex> lock(mutex_);busy_.at(lane)=false;bool found=false;
        for(auto& e:order_)if(e.job.frame->meta.id==frame_id){e.done=true;if(now<e.job.deadline)e.result=std::move(result);found=true;break;}
        if(!found)++late_;
        dispatch(now);changed_.notify_all();
    }
    std::optional<Completed> poll(uint64_t now){std::lock_guard<std::mutex> lock(mutex_);return pollLocked(now);}
    std::optional<Completed> waitResult(const std::atomic<bool>& stop){
        std::unique_lock<std::mutex> lock(mutex_);
        while(!stop){auto now=nowNs();if(auto result=pollLocked(now))return result;
            uint64_t wait=50000000;if(!order_.empty())wait=std::min(wait,order_.front().job.deadline>now?order_.front().job.deadline-now:1);
            changed_.wait_for(lock,std::chrono::nanoseconds(wait));
        }return {};
    }
    void wake(){changed_.notify_all();}
    json stats(){std::lock_guard<std::mutex> lock(mutex_);return {{"submitted",submitted_},{"dispatched",dispatched_},{"pending_replaced",replaced_},{"expired_pending",expired_pending_},{"expired_jobs",expired_jobs_},{"late_results",late_},{"ordered_ready",released_},{"in_flight_or_ready",order_.size()},{"pending",bool(pending_)}};}
};
}
