#include "landing.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string_view>

using namespace apt;

static void check(bool condition,const char* message){
    if(!condition)throw std::runtime_error(message);
}

int main(){try{
    auto cfg=landingDefaults();
    check(cfg.at("post_capture_yaw_target_deg")==0.,"Default heading should point to the top of the image");
    check(cfg.at("post_capture_yaw_enabled")==false,"Post-capture turning should default to disabled");
    cfg["post_capture_yaw_enabled"]=true;
    PostCaptureFlow flow;
    LandingObservation sample;
    sample.stamp=1000000000ULL;
    sample.inside_capture_area=true;
    sample.cg_mm={0,0,560};
    sample.visual_rpy_deg[2]=-170.;
    const auto is=[&](std::string_view stage){return stage==flow.stageName();};
    const auto frames=[&](int count){
        for(int i=0;i<count;++i){
            sample.stamp+=50000000ULL;
            flow.observe(cfg,sample);
            flow.advance(cfg,sample);
        }
    };

    flow.begin(sample.stamp+1,560.);
    sample.cg_mm[2]=535.;
    flow.observe(cfg,sample);
    check(!flow.hasReference(),"Accepted a pre-confirmation frame");
    frames(30);
    check(is("stabilizing")&&flow.heightMm()==560.&&flow.yawDeg()==-170.,"Changed pose before two stable seconds");
    sample.cg_mm[0]=25.;
    frames(30);
    check(is("stabilizing"),"Position drift did not restart the stable window");
    sample.inside_capture_area=false;
    frames(1);
    check(flow.stableSeconds()==0.,"Image edge did not clear the stable window");
    sample.inside_capture_area=true;
    frames(30);
    sample.stamp+=200000000ULL;
    frames(40);
    check(is("stabilizing"),"A frame gap counted toward the stable window");
    frames(1);
    check(is("adjusting")&&flow.heightMm()==560.&&flow.yawDeg()==-170.,"Transition did not preserve the held pose");
    frames(1);
    check(std::abs(flow.heightMm()-558.5)<1e-9&&std::abs(flow.yawDeg()+169.5)<1e-9,"Adjustment used the wrong rates or signs");

    const double height_before_loss=flow.heightMm(),yaw_before_loss=flow.yawDeg();
    flow.interruptVision();
    sample.stamp+=10000000000ULL;
    frames(1);
    check(flow.heightMm()==height_before_loss&&flow.yawDeg()==yaw_before_loss,"Reacquisition made up motion during vision loss");
    double last_height=flow.heightMm();
    for(int i=0;i<400;++i){
        frames(1);
        check(flow.heightMm()>=500.&&flow.heightMm()<=last_height&&last_height-flow.heightMm()<=1.5+1e-9,
              "Height command did not descend monotonically within the slew limit");
        last_height=flow.heightMm();
    }
    check(is("adjusting")&&flow.heightMm()==500.&&flow.yawDeg()==0.,"Setpoints overshot or ignored unsettled measurements");
    sample.cg_mm[2]=500.;
    sample.visual_rpy_deg[2]=0.;
    frames(1);
    check(is("holding"),"Settled pose did not enter hold");
    flow.cancel();
    check(is("cancelled")&&!flow.hasReference(),"Cancelled flow retained its setpoint");

    flow.begin(sample.stamp+1,450.);
    sample.cg_mm[2]=450.;
    sample.visual_rpy_deg[2]=1.;
    frames(44);
    check(is("holding")&&flow.heightMm()==450.&&flow.yawDeg()==0.,"A capture below the descent target commanded a climb");
    cfg["post_capture_yaw_target_deg"]=-179.;
    validateLanding(cfg);
    flow.begin(sample.stamp+1,450.);
    sample.visual_rpy_deg[2]=179.;
    frames(42);
    check(is("adjusting")&&std::abs(flow.yawDeg()-179.5)<1e-9,"Heading did not start along the short path across 180 degrees");
    sample.visual_rpy_deg[2]=175.;
    frames(4);
    check(is("adjusting")&&flow.yawDeg()==-179.,"Heading completed outside the measured tolerance");
    sample.visual_rpy_deg[2]=179.;
    frames(1);
    check(is("holding")&&flow.yawDeg()==-179.,"Measured heading tolerance did not wrap across 180 degrees");

    cfg["post_capture_yaw_enabled"]=false;
    cfg["post_capture_yaw_target_deg"]=90.;
    flow.begin(sample.stamp+1,560.);
    sample.cg_mm[2]=560.;
    sample.visual_rpy_deg[2]=-110.;
    frames(82);
    check(is("adjusting")&&flow.heightMm()==500.&&flow.yawDeg()==-110.,
          "Descent-only flow changed the capture heading");
    sample.cg_mm[2]=500.;
    sample.visual_rpy_deg[2]=-85.;
    frames(1);
    check(is("holding")&&flow.yawDeg()==-110.,"Descent-only flow waited for heading alignment");

    cfg["post_capture_yaw_target_deg"]=181.;
    bool rejected=false;
    try{validateLanding(cfg);}catch(const std::runtime_error&){rejected=true;}
    check(rejected,"Out-of-range post-capture heading accepted");
    std::cout<<"PASS: post-capture stabilization, descent, yaw alignment and hold\n";
    return 0;
}catch(const std::exception& error){
    std::cerr<<error.what()<<'\n';
    return 1;
}}
