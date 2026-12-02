#pragma once
#include <nlohmann/json.hpp>
#include <array>
#include <cstdint>
#include <mutex>
#include <thread>
#include <atomic>
#include <memory>
#include <vector>
#include <string>

namespace apt {
using LandingJson=nlohmann::json;
using V3=std::array<double,3>;
LandingJson landingDefaults();
void validateLanding(const LandingJson& j);
V3 cameraToPad(const LandingJson& j,const V3& camera_mm);
V3 padToNed(const LandingJson& j,const V3& velocity);
struct LandingObservation {
    uint64_t frame=0,stamp=0;
    bool valid=false;
    V3 tag_mm{},cg_mm{};
    V3 visual_rpy_deg{};
    bool visual_attitude_valid=false;
    std::string reason="等待目标";
    bool fault=false;
    bool inside_capture_area=false;
};
class PostCaptureFlow {
    enum class Stage { Idle, Stabilize, Adjust, Hold, Cancelled };
    Stage stage_=Stage::Idle;
    uint64_t confirmed_at_=0, last_stamp_=0, stable_since_=0;
    V3 stable_origin_{};
    double height_mm_=0, yaw_deg_=0, goal_height_mm_=0, pending_s_=0;
    bool has_reference_=false;
public:
    void begin(uint64_t now,double height_mm);
    void interruptVision();
    void cancel();
    bool running()const;
    void observe(const LandingJson& cfg,const LandingObservation& sample);
    void advance(const LandingJson& cfg,const LandingObservation& sample);
    bool hasReference()const{return has_reference_;}
    double heightMm()const{return height_mm_;}
    double yawDeg()const{return yaw_deg_;}
    double stableSeconds()const;
    const char* stageName()const;
};
struct PidTracking {
    V3 p{}, i{}, d{}, raw{}, limited{};
};
class PositionPid {
    V3 integral_{},previous_{},velocity_{},output_{};
    PidTracking tracking_;
    bool initialized_=false;
public:
    void reset();
    void rebaseMeasurement(const V3& mm);
    V3 step(const LandingJson& j,const V3& mm,double dt,bool integrate=true);
    const V3& measuredVelocity()const{return velocity_;}
    const PidTracking& tracking()const{return tracking_;}
};
struct AttitudeSetpoint {
    std::array<double,4> q{1,0,0,0}; // Hamilton w,x,y,z; body FRD orientation in local NED
    V3 rpy_deg{},acceleration_pad_m_s2{};
    double thrust=0;
    bool saturated=false;
};
AttitudeSetpoint accelerationToAttitude(const LandingJson& j,const V3& acceleration_pad);
class AttitudeController {
    PositionPid position_;
    PidTracking velocity_tracking_;
    V3 integral_{},previous_velocity_{},filtered_acceleration_{},acceleration_{};
    bool initialized_=false;
    double thrust_=0,hover_thrust_=0;
    bool observing_hover_=false;
    double window_time_=0,vertical_impulse_=0,start_climb_rate_=0;
    void updateHover(const LandingJson& cfg,double dt,double vertical_projection);
public:
    V3 velocity_target{},velocity_measured{};
    void reset();
    void rebaseMeasurement(const V3& mm);
    double hoverThrust()const{return hover_thrust_;}
    bool observingHover()const{return observing_hover_;}
    const PidTracking& positionTracking()const{return position_.tracking();}
    const PidTracking& velocityTracking()const{return velocity_tracking_;}
    const V3& filteredAcceleration()const{return filtered_acceleration_;}
    void pauseHoverObservation();
    AttitudeSetpoint step(const LandingJson& j,const V3& mm,double dt,bool active,double vertical_projection=0);
};
// MAVLink 2 common messages used by the vision controller.
std::vector<uint8_t> mavHeartbeat(uint8_t sequence,uint8_t system,uint8_t component);
std::vector<uint8_t> mavAttitude(const LandingJson& j,uint8_t sequence,uint32_t time_ms,const AttitudeSetpoint& target);
std::vector<uint8_t> mavCaptureBeep(const LandingJson& j,uint8_t sequence);
std::vector<uint8_t> mavRequestOffboard(const LandingJson& j,uint8_t sequence);
class HeartbeatParser {
    std::vector<uint8_t> buffer_;
    V3 attitude_rad_{}, body_rates_rad_s_{};
    uint64_t attitude_sequence_=0;
    uint64_t landed_state_sequence_=0;
    uint8_t base_mode_=0, main_mode_=0, sub_mode_=0, system_status_=0;
    uint8_t landed_state_=0;
    bool body_rates_valid_=false;
public:
    bool hasFlightMode()const{return (base_mode_&1)&&main_mode_!=0;}
    bool offboard()const{return hasFlightMode()&&main_mode_==6;}
    bool armed()const{return base_mode_&128;}
    bool armedOffboard()const{return armed()&&offboard();}
    bool canCapture()const;
    uint16_t customMode()const{return uint16_t(main_mode_)<<8|sub_mode_;}
    const char* flightMode()const;
    bool feed(const uint8_t* data,size_t size,int system,int component);
    uint64_t attitudeSequence()const{return attitude_sequence_;}
    uint64_t landedStateSequence()const{return landed_state_sequence_;}
    bool inAir()const{return landed_state_==2;}
    const V3& attitudeRad()const{return attitude_rad_;}
    const V3& bodyRatesRadS()const{return body_rates_rad_s_;}
    bool bodyRatesValid()const{return body_rates_valid_;}
};
class LandingControl {
    struct Impl;
    std::unique_ptr<Impl> impl_;
public:
    explicit LandingControl(const LandingJson& config);
    ~LandingControl();
    void observe(const LandingObservation& observation);
    void enable(bool value);
    LandingJson status();
};
}
