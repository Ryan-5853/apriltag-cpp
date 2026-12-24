#include "arm_control.hpp"
#include <fstream>
#include <iostream>
#include <chrono>
#include <random>
using namespace apt;
using Clock=std::chrono::steady_clock;

// Compare stdout byte-for-byte between builds. Timing goes to stderr.
static void dump(const ArmLookupResult& r) {
    std::cout<<std::hexfloat<<r.yaw_deg;
    for(auto p:{r.target_camera,r.target_arm,r.uvh,r.offset}) {
        if(p) for(double x:p->val) std::cout<<" "<<x;
        else std::cout<<" -";
    }
    if(r.ticks) for(int x:*r.ticks) std::cout<<" "<<x;
    std::cout<<" "<<r.reason<<"\n";
}
int main(int argc,char** argv) {
    if(argc!=2) return 1;
    std::ifstream file(argv[1]);
    ArmLookup table(json::parse(file));
    std::mt19937 rng(42);
    std::vector<double> hit,miss,edge;
    ArmLookupResult last;
    for(int i=0;i<1200;++i) {
        ArmPoint p{double(int(rng()%801)-400),double(int(rng()%601)-300),double(150+rng()%501)};
        if(i>=600) p={double(i-900),0.,370.};
        auto yaw=last.ticks?std::optional<int>((*last.ticks)[0]):std::nullopt;
        auto start=Clock::now();
        auto r=table.query(p,yaw,i%3?last.offset:std::nullopt,i%2?ArmPoint{150,-2,-50}:ArmPoint{0,0,0});
        (r.ticks?hit:miss).push_back(std::chrono::duration<double,std::micro>(Clock::now()-start).count());
        dump(r);
        if(table.reachable(r)) last=r;
        else if(i%4==0&&r.target_camera) {
            start=Clock::now();
            auto n=table.nearest(*r.target_camera,yaw,last,i%8?270:250);
            edge.push_back(std::chrono::duration<double,std::micro>(Clock::now()-start).count());
            dump(n);
            if(n.ticks) last=n;
        }
        dump(r);
    }
    std::vector<double> pair,limited;
    last={};
    for(int i=0;i<600;++i) {
        ArmPoint tag{double(i-300),0.,370.};
        auto yaw=last.ticks?std::optional<int>((*last.ticks)[0]):std::nullopt;
        auto start=Clock::now();
        auto exact=table.query(tag,yaw,last.offset,ArmPoint{150,-2,-50});
        table.reachable(exact);
        auto target=table.trackingPoint(exact.target_camera.value_or(tag),{20,0,-20});
        auto track=table.query(target,yaw,exact.offset?exact.offset:last.offset,ArmPoint{0,0,0});
        bool ok=table.reachable(track);
        (ok?pair:limited).push_back(std::chrono::duration<double,std::micro>(Clock::now()-start).count());
        dump(exact);
        dump(track);
        if(ok) last=track;
    }
    std::cerr<<"hit / miss / nearest / pair reachable / pair unreachable (nonempty only)\n";
    for(auto v:{hit,miss,edge,pair,limited}) if(!v.empty()) {
        std::sort(v.begin(),v.end());
        std::cerr<<v.size()<<" p50/p95 us "<<v[v.size()/2]<<" "<<v[v.size()*95/100]<<"\n";
    }
}
