#include "landing.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace apt {
constexpr double Gravity=9.80665,Rad=3.14159265358979323846/180.;
static AttitudeSetpoint accelerationToAttitude(const LandingJson& j,const V3& pad,double hover_thrust){
    for(double value:pad)if(!std::isfinite(value))throw std::runtime_error("Nonfinite attitude acceleration");
    AttitudeSetpoint out;out.acceleration_pad_m_s2=pad;
    const auto ned=padToNed(j,pad);
    // Required upward specific force in NED. Body +Z is opposite to rotor lift.
    double x=-ned[0],y=-ned[1],z=Gravity-ned[2];
    if(z<=0)throw std::runtime_error("Inverted thrust vector rejected");
    const double horizontal=std::hypot(x,y),limit=z*std::tan(j.at("max_tilt_deg").get<double>()*Rad);
    if(horizontal>limit){x*=limit/horizontal;y*=limit/horizontal;out.saturated=true;}
    double force=std::sqrt(x*x+y*y+z*z);x/=force;y/=force;z/=force;
    const double yaw=j.at("yaw_target_deg").get<double>()*Rad;
    // Invert Rz(yaw) Ry(pitch) Rx(roll)'s third column, preserving exact yaw.
    double roll=std::asin(std::clamp(std::sin(yaw)*x-std::cos(yaw)*y,-1.,1.));
    double pitch=std::atan2(std::cos(yaw)*x+std::sin(yaw)*y,z);
    out.rpy_deg={roll/Rad,pitch/Rad,yaw/Rad};
    double cr=std::cos(roll/2),sr=std::sin(roll/2),cp=std::cos(pitch/2),sp=std::sin(pitch/2),cy=std::cos(yaw/2),sy=std::sin(yaw/2);
    out.q={cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy};
    double requested=hover_thrust*force/Gravity;
    out.thrust=std::clamp(requested,j.at("thrust_min").get<double>(),j.at("thrust_max").get<double>());
    out.saturated=out.saturated||std::abs(requested-out.thrust)>1e-10;
    return out;
}
AttitudeSetpoint accelerationToAttitude(const LandingJson& j,const V3& pad){
    return accelerationToAttitude(j,pad,j.at("hover_thrust").get<double>());
}
void AttitudeController::pauseHoverObservation(){
    observing_hover_=false;
    window_time_=0;
    vertical_impulse_=0;
}
void AttitudeController::reset(){position_.reset();velocity_tracking_={};integral_={};previous_velocity_={};filtered_acceleration_={};acceleration_={};velocity_target={};velocity_measured={};initialized_=false;thrust_=0;hover_thrust_=0;pauseHoverObservation();}
void AttitudeController::rebaseMeasurement(const V3& mm){
    position_.rebaseMeasurement(mm);
    previous_velocity_={};
    filtered_acceleration_={};
    pauseHoverObservation();
}
void AttitudeController::updateHover(const LandingJson& cfg,double dt,double vertical_projection){
    if(!(vertical_projection>=0.8&&vertical_projection<=1)){
        pauseHoverObservation();
        return;
    }
    const double climb_rate=velocity_measured[2];
    if(!observing_hover_){
        observing_hover_=true;
        start_climb_rate_=climb_rate;
        return;
    }
    // Integrate the previous, slew-limited command over the observed interval.
    // Delta(v_z) = g * (integral(thrust * cos(tilt)) / hover_thrust - dt).
    window_time_+=dt;
    vertical_impulse_+=thrust_*vertical_projection*dt;
    if(window_time_<0.5)return;
    const double acceleration=(climb_rate-start_climb_rate_)/window_time_;
    if(std::abs(acceleration)<Gravity*0.5){
        const double observed=(vertical_impulse_/window_time_)/(1+acceleration/Gravity);
        const double blend=-std::expm1(-window_time_/1.5);
        const double max_change=0.03*window_time_;
        const double correction=std::clamp(blend*(observed-hover_thrust_),-max_change,max_change);
        hover_thrust_=std::clamp(hover_thrust_+correction,cfg.at("thrust_min").get<double>(),cfg.at("thrust_max").get<double>());
    }
    start_climb_rate_=climb_rate;
    vertical_impulse_=0;
    window_time_=0;
}
AttitudeSetpoint AttitudeController::step(const LandingJson& j,const V3& mm,double dt,bool active,double vertical_projection){
    if(!std::isfinite(dt)||dt<=0||dt>1)throw std::runtime_error("Invalid visual control sample interval");
    for(double p:mm)if(!std::isfinite(p))throw std::runtime_error("Nonfinite visual control position");
    const auto target=position_.step(j,mm,dt,active);velocity_measured=position_.measuredVelocity();velocity_target=active?target:V3{};
    const auto kp=j.at("velocity_kp").get<V3>(),ki=j.at("velocity_ki").get<V3>(),kd=j.at("velocity_kd").get<V3>(),il=j.at("velocity_integral_limit_m_s2").get<V3>();
    double alpha=dt/(j.at("velocity_derivative_tau_s").get<double>()+dt);V3 raw{},candidate=integral_;
    velocity_tracking_={};
    for(int i=0;i<3;++i){
        double a=initialized_?(velocity_measured[i]-previous_velocity_[i])/dt:0;
        filtered_acceleration_[i]+=alpha*(a-filtered_acceleration_[i]);previous_velocity_[i]=velocity_measured[i];
        if(active){
            const double error=target[i]-velocity_measured[i];
            candidate[i]=std::clamp(integral_[i]+ki[i]*error*dt,-il[i],il[i]);
            velocity_tracking_.p[i]=kp[i]*error;
            velocity_tracking_.i[i]=candidate[i];
            velocity_tracking_.d[i]=-kd[i]*filtered_acceleration_[i];
            raw[i]=velocity_tracking_.p[i]+velocity_tracking_.i[i]+velocity_tracking_.d[i];
        }
    }
    if(!initialized_)thrust_=hover_thrust_=j.at("hover_thrust").get<double>();
    updateHover(j,dt,active?vertical_projection:0);
    initialized_=true;
    V3 desired=raw;double horizontal=std::hypot(desired[0],desired[1]),limit=j.at("accel_xy_limit_m_s2");
    if(horizontal>limit){desired[0]*=limit/horizontal;desired[1]*=limit/horizontal;}
    double vertical=j.at("accel_z_limit_m_s2");desired[2]=std::clamp(desired[2],-vertical,vertical);
    velocity_tracking_.raw=raw;velocity_tracking_.limited=desired;
    V3 delta{};double length=0;for(int i=0;i<3;++i){delta[i]=desired[i]-acceleration_[i];length+=delta[i]*delta[i];}length=std::sqrt(length);
    double change=j.at("jerk_limit_m_s3").get<double>()*dt;
    for(int i=0;i<3;++i)acceleration_[i]+=delta[i]*(length>change?change/length:1.);
    if(!active){integral_={};acceleration_={};}
    auto out=accelerationToAttitude(j,acceleration_,hover_thrust_);
    double requested=out.thrust,max_change=j.at("thrust_slew_per_s").get<double>()*dt;
    out.thrust=std::clamp(requested,thrust_-max_change,thrust_+max_change);thrust_=out.thrust;
    out.saturated=out.saturated||std::abs(requested-out.thrust)>1e-10;
    // Freeze integration while force/tilt/thrust/acceleration/jerk is limited.
    for(int i=0;i<3;++i)if(std::abs(raw[i]-acceleration_[i])>1e-9)out.saturated=true;
    if(!out.saturated)integral_=candidate;
    return out;
}
}
