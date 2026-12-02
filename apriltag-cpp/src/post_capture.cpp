#include "landing.hpp"
#include <algorithm>
#include <cmath>

namespace apt {
namespace {
constexpr double HorizontalToleranceMm=20.;
constexpr double HeightToleranceMm=15.;
constexpr double YawToleranceDeg=5.;
}

void PostCaptureFlow::begin(uint64_t now,double height_mm){
    *this={};
    height_mm_=height_mm;
    confirmed_at_=now;
    stage_=Stage::Stabilize;
}

bool PostCaptureFlow::running()const{
    return stage_==Stage::Stabilize||stage_==Stage::Adjust||stage_==Stage::Hold;
}

void PostCaptureFlow::interruptVision(){
    last_stamp_=stable_since_=0;
    pending_s_=0;
}

void PostCaptureFlow::cancel(){
    if(!running())return;
    *this={};
    stage_=Stage::Cancelled;
}

void PostCaptureFlow::observe(const LandingJson& cfg,const LandingObservation& sample){
    if(!running()||stage_==Stage::Hold||sample.stamp<confirmed_at_)return;
    const auto& position=sample.cg_mm;
    if(!has_reference_){
        yaw_deg_=sample.visual_rpy_deg[2];
        goal_height_mm_=std::min(height_mm_,cfg.at("post_capture_height_mm").get<double>());
        has_reference_=true;
    }
    if(!sample.inside_capture_area){
        interruptVision();
        return;
    }
    const auto max_gap=uint64_t(std::min(150.,cfg.at("max_age_ms").get<double>())*1e6);
    if(last_stamp_&&(sample.stamp<=last_stamp_||sample.stamp-last_stamp_>max_gap))
        interruptVision();
    if(stage_==Stage::Adjust&&last_stamp_)pending_s_+=(sample.stamp-last_stamp_)/1e9;
    last_stamp_=sample.stamp;

    if(stage_!=Stage::Stabilize)return;
    if(!stable_since_||std::hypot(position[0]-stable_origin_[0],position[1]-stable_origin_[1])>HorizontalToleranceMm
        ||std::abs(position[2]-stable_origin_[2])>HeightToleranceMm){
        stable_origin_=position;
        stable_since_=sample.stamp;
    }
    if(stableSeconds()>=cfg.at("post_capture_stable_s").get<double>()){
        stage_=Stage::Adjust;
        stable_since_=0;
    }
}

void PostCaptureFlow::advance(const LandingJson& cfg,const LandingObservation& sample){
    if(stage_!=Stage::Adjust||!last_stamp_||sample.stamp!=last_stamp_)return;
    const double dt=std::min(pending_s_,1./cfg.at("control_hz").get<double>());
    pending_s_=0;
    const double descent_rate=std::min(cfg.at("post_capture_descent_mm_s").get<double>(),
                                       cfg.at("max_speed_z_m_s").get<double>()*1000.);
    height_mm_-=std::min(height_mm_-goal_height_mm_,descent_rate*dt);
    bool yaw_complete=true;
    if(cfg.at("post_capture_yaw_enabled").get<bool>()){
        const double yaw_goal=cfg.at("post_capture_yaw_target_deg").get<double>();
        const double yaw_error=std::remainder(yaw_goal-yaw_deg_,360.);
        const double yaw_step=cfg.at("post_capture_yaw_deg_s").get<double>()*dt;
        yaw_deg_=std::abs(yaw_error)<=yaw_step ? yaw_goal
            : std::remainder(yaw_deg_+std::copysign(yaw_step,yaw_error),360.);
        yaw_complete=yaw_deg_==yaw_goal
            &&std::abs(std::remainder(yaw_goal-sample.visual_rpy_deg[2],360.))<=YawToleranceDeg;
    }
    if(height_mm_==goal_height_mm_&&yaw_complete
        &&std::abs(sample.cg_mm[2]-goal_height_mm_)<=HeightToleranceMm)
        stage_=Stage::Hold;
}

double PostCaptureFlow::stableSeconds()const{
    return stable_since_?(last_stamp_-stable_since_)/1e9:0.;
}

const char* PostCaptureFlow::stageName()const{
    switch(stage_){
        case Stage::Idle:return "idle";
        case Stage::Stabilize:return "stabilizing";
        case Stage::Adjust:return "adjusting";
        case Stage::Hold:return "holding";
        case Stage::Cancelled:return "cancelled";
    }
    return "idle";
}
}
