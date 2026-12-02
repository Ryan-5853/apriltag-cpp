#include "service.hpp"
#include <filesystem>
#include <fcntl.h>
#include <iostream>
#include <sys/file.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

namespace apt {volatile sig_atomic_t interrupted=0;}
static void onSignal(int){apt::interrupted=1;}
int main(int argc,char** argv){
    using namespace apt;
    try{
        std::string config="config.json",runtime="/tmp/apriltag-cpp",web="web",host="0.0.0.0",import,output;int port=5001;bool engine=false;
        for(int n=1;n<argc;++n){std::string arg=argv[n];if(arg=="--engine"){engine=true;continue;}
            if(arg=="--help"){std::cout<<"apriltag-cpp --config FILE --web-root DIR --runtime DIR --host IP --port PORT\n"
                "apriltag-cpp --import-config OLD_SETTINGS --output NEW_CONFIG\n";return 0;}
            if(n+1>=argc)throw std::runtime_error("Missing value for "+arg);std::string value=argv[++n];
            if(arg=="--config")config=value;else if(arg=="--runtime")runtime=value;else if(arg=="--web-root")web=value;
            else if(arg=="--host")host=value;else if(arg=="--port")port=std::stoi(value);else if(arg=="--import-config")import=value;else if(arg=="--output")output=value;else throw std::runtime_error("Unknown argument: "+arg);
        }
        if(!import.empty()){
            if(output.empty()||std::filesystem::exists(output))throw std::runtime_error("--output must name a new file");
            auto old=json::parse(readFile(import));Config defaults;json values=json::object();for(auto it=old.begin();it!=old.end();++it)if(defaults.j.contains(it.key()))values[it.key()]=it.value();
            values["detector_threads"]=3;values["worker_cpus"]={4,5,6};values["bind_cores"]=true;Config imported(values);atomicWrite(output,imported.j.dump(2)+"\n");std::cout<<"Imported calibration and camera configuration to "<<output<<std::endl;return 0;
        }
        if(port<1||port>65535)throw std::runtime_error("Invalid port");
        signal(SIGINT,onSignal);signal(SIGTERM,onSignal);signal(SIGPIPE,SIG_IGN);
        if(engine){prctl(PR_SET_PDEATHSIG,SIGTERM);if(getppid()==1)return 1;SharedMap map(runtime+"/shared.bin",false);return runEngine(*map.ptr,runtime,config);}
        Config cfg(json::parse(readFile(config)));if(cfg.bind)bindThread(0,cfg.web_cpus);
        std::filesystem::create_directories(runtime);chmod(runtime.c_str(),0700);
        int lock=open((runtime+"/lock").c_str(),O_CREAT|O_RDWR|O_CLOEXEC,0600);if(lock<0||flock(lock,LOCK_EX|LOCK_NB))throw std::runtime_error("Another instance owns runtime directory");
        SharedMap map(runtime+"/shared.bin",true);pid_t child=fork();if(child<0)throw std::runtime_error("Cannot fork engine");
        if(child==0){execl("/proc/self/exe","apriltag-cpp","--engine","--config",config.c_str(),"--runtime",runtime.c_str(),nullptr);_exit(127);}
        try{return runWeb(*map.ptr,runtime,web,host,port,child);}catch(...){map.ptr->shutdown=true;kill(child,SIGTERM);waitpid(child,nullptr,0);throw;}
    }catch(const std::exception& e){std::cerr<<"apriltag-cpp: "<<e.what()<<std::endl;return 1;}
}
