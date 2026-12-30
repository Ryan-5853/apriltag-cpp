#pragma once
#include "common.hpp"
#include <filesystem>
#include <deque>
#include <cstdio>
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>

namespace apt {
// The control loop only enqueues records. Slow storage cannot block the servo bus.
class GraspLog {
    std::string path;
    std::mutex mu;
    std::condition_variable cv;
    std::deque<json> entries;
    bool stopping=false;
    std::thread writer;
    void append(const json& record) {
        auto line=record.dump()+"\n";
        struct stat info{};
        if(!::stat(path.c_str(),&info) && info.st_size>=8*1024*1024) {
            if(::rename(path.c_str(),(path+".1").c_str())<0) throw std::runtime_error("rotation");
        }
        int fd=::open(path.c_str(),O_WRONLY|O_CREAT|O_APPEND|O_CLOEXEC|O_NOFOLLOW,0600);
        if(fd<0) throw std::runtime_error("open");
        size_t written=0;
        while(written<line.size()) {
            auto n=::write(fd,line.data()+written,line.size()-written);
            if(n<0&&errno==EINTR) continue;
            if(n<=0) break;
            written+=size_t(n);
        }
        bool ok=written==line.size();
        if(record.at("event")!="sample" && ::fdatasync(fd)) ok=false;
        if(::close(fd)||!ok) throw std::runtime_error("write");
    }
    void run(){
        for(;;){
            json rec;
            {
                std::unique_lock<std::mutex> lock(mu);
                cv.wait(lock,[&]{return stopping||!entries.empty();});
                if(entries.empty())return;
                rec=std::move(entries.front());
                entries.pop_front();
            }
            try{append(rec);}
            catch(const std::exception& e){
                if(!failed.exchange(true)) std::fprintf(stderr,"grasp log: %s failed\n",e.what());
            }
        }
    }
public:
    std::atomic<bool> failed{false};
    explicit GraspLog(const std::filesystem::path& dir):path((dir/"grasp-events.jsonl").string()){
        writer=std::thread([this]{run();});
    }
    ~GraspLog(){
        {std::lock_guard<std::mutex> lock(mu);stopping=true;}
        cv.notify_one();
        writer.join();
    }
    void push(json rec){
        rec["utc"]=isoTime();
        rec["monotonic_ms"]=nowNs()/1000000;
        {
            std::lock_guard<std::mutex> lock(mu);
            if(entries.size()>=512){failed=true;return;}
            entries.push_back(std::move(rec));
        }
        cv.notify_one();
    }
};
}
