#include "common.hpp"
#include "landing.hpp"
#include "arm_control.hpp"
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <pthread.h>
#include <sched.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace apt {
uint64_t nowNs(){timespec t{};clock_gettime(CLOCK_MONOTONIC,&t);return uint64_t(t.tv_sec)*1000000000ULL+t.tv_nsec;}
double wallSeconds(){timespec t{};clock_gettime(CLOCK_REALTIME,&t);return t.tv_sec+t.tv_nsec/1e9;}
void compensateHighlights(const cv::Mat& source,cv::Mat& destination,double strength){
    if(source.empty()||source.type()!=CV_8UC1)throw std::runtime_error("Highlight compensation requires grayscale input");
    const double amount=std::clamp(strength,0.,100.)/100.;
    if(amount==0){source.copyTo(destination);return;}
    cv::Mat illumination_small,illumination,illumination_float,gain,full_gain;
    cv::Mat ones,source_float;
    cv::resize(source,illumination_small,cv::Size((source.cols+7)/8,(source.rows+7)/8),0,0,cv::INTER_AREA);
    const double sigma=std::max(1.,std::min(illumination_small.cols,illumination_small.rows)/12.);
    cv::GaussianBlur(illumination_small,illumination,cv::Size(),sigma,sigma);
    illumination.convertTo(illumination_float,CV_32F);
    illumination_float+=16.f;
    cv::divide(128.,illumination_float,gain);
    cv::min(gain,4.,gain);
    ones=cv::Mat(gain.size(),CV_32FC1,cv::Scalar(1));
    cv::addWeighted(gain,amount,ones,1.-amount,0.,gain);
    cv::resize(gain,full_gain,source.size(),0,0,cv::INTER_LINEAR);
    source.convertTo(source_float,CV_32F);
    cv::multiply(source_float,full_gain,source_float);
    source_float.convertTo(destination,CV_8U);
}
std::string isoTime(){std::time_t t=std::time(nullptr);std::tm out{};gmtime_r(&t,&out);char b[40];std::strftime(b,sizeof(b),"%Y-%m-%dT%H:%M:%SZ",&out);return b;}
std::string readFile(const std::string& p){std::ifstream f(p);if(!f)throw std::runtime_error("Cannot read "+p);return {std::istreambuf_iterator<char>(f),{}};}
void atomicWrite(const std::string& p,const std::string& data){std::ofstream f(p+".tmp",std::ios::binary);f<<data;f.close();if(!f)throw std::runtime_error("Cannot write "+p);std::filesystem::rename(p+".tmp",p);}
std::vector<int> taskIds(){std::vector<int> out;for(auto& e:std::filesystem::directory_iterator("/proc/self/task"))out.push_back(std::stoi(e.path().filename()));std::sort(out.begin(),out.end());return out;}
bool bindThread(int tid,const std::vector<int>& cpus,bool required){
    cpu_set_t set;CPU_ZERO(&set);for(int c:cpus){if(c<0||c>=CPU_SETSIZE)throw std::runtime_error("Invalid CPU");CPU_SET(c,&set);}
    if(cpus.empty())return true;
    if(sched_setaffinity(tid,sizeof(set),&set)==0)return true;
    if(required)throw std::runtime_error("CPU affinity failed: "+std::string(std::strerror(errno)));
    return false;
}
void setupThread(const std::string& name,int cpu,bool enabled,int priority){
    pthread_setname_np(pthread_self(),name.substr(0,15).c_str());
    if(enabled)bindThread(0,{cpu});
    if(priority>0){sched_param p{};p.sched_priority=priority;if(pthread_setschedparam(pthread_self(),SCHED_FIFO,&p))throw std::runtime_error("SCHED_FIFO denied");}
}
static double number(const json& j,const char* k,double lo,double hi){if(!j.at(k).is_number())throw std::runtime_error(std::string(k)+" must be numeric");double v=j.at(k);if(!std::isfinite(v)||v<lo||v>hi)throw std::runtime_error(std::string(k)+" out of range");return v;}
static int integer(const json& j,const char* k,int lo,int hi){if(!j.at(k).is_number_integer())throw std::runtime_error(std::string(k)+" must be an integer");return int(number(j,k,lo,hi));}
Config::Config(json in){
    j={{"camera_index",0},{"width",640},{"height",480},{"fps",400},{"detector_threads",3},{"jpeg_quality",80},
       {"preview_fps",15},{"roi_full_scan_interval",10},{"calibrated",false},{"roi_enabled",true},{"tag_size_m",.05},
       {"fx",640.},{"fy",640.},{"cx",320.},{"cy",240.},{"quad_decimate",3.},{"capture_format","YUY2"},
       {"distortion",{0.,0.,0.,0.,0.}},{"bind_cores",true},{"realtime_scheduling",false},
       {"capture_cpu",2},{"detect_cpu",3},{"publish_cpu",7},{"preview_cpu",1},{"control_cpu",7},{"worker_cpus",{4,5,6}},{"web_cpus",{0,1}},
       {"roi_margin_scale",1.0},{"background_discovery",false},{"discovery_cpu",1},{"discovery_worker_cpus",json::array()},
       {"exposure_mode","manual"},{"exposure_us",1000.0},{"exposure_ms",1.0},{"exposure_dynamic_framerate","off"},
       {"highlight_mode",false},{"highlight_compensation",35.0},
       {"detection_workers",2},{"detection_timeout_ms",30.0},{"preview_overlay_timeout_ms",100.0}};
    j["landing"]=landingDefaults();
    j["arm"]=armDefaults();
    if(!in.is_object())throw std::runtime_error("Configuration must be an object");
    for(auto it=in.begin();it!=in.end();++it)if(!j.contains(it.key()))throw std::runtime_error("Unknown configuration key: "+it.key());
    j.merge_patch(in);
    // Accept existing millisecond configurations while exposing one canonical
    // microsecond field to the UI and status API.
    if(in.contains("exposure_us"))j["exposure_us"]=in.at("exposure_us");
    else if(in.contains("exposure_ms"))j["exposure_us"]=in.at("exposure_ms").get<double>()*1000.;
    j.erase("exposure_ms");
    // Migration from the earlier velocity-output prototype: do not carry its
    // estimator acknowledgement into the new attitude/thrust confirmations.
    if(j.at("landing").is_object()){
        auto& landing=j["landing"];
        landing.erase("velocity_estimate_confirmed");
        const auto saved=in.value("landing",json::object());
        if(!saved.contains("capture_max_speed_xy_m_s")&&landing.contains("max_speed_xy_m_s"))
            landing["capture_max_speed_xy_m_s"]=landing.at("max_speed_xy_m_s");
        if(!saved.contains("capture_max_speed_z_m_s")&&landing.contains("max_speed_z_m_s"))
            landing["capture_max_speed_z_m_s"]=landing.at("max_speed_z_m_s");
    }
    validateLanding(j.at("landing"));
    validateArm(j.at("arm"));
    camera=integer(j,"camera_index",0,63);width=integer(j,"width",160,3840);height=integer(j,"height",120,2160);
    fps=integer(j,"fps",1,400);threads=integer(j,"detector_threads",1,8);jpeg=integer(j,"jpeg_quality",40,95);
    detection_workers=integer(j,"detection_workers",1,4);detection_timeout_ms=number(j,"detection_timeout_ms",5,500);
    preview_overlay_timeout_ms=number(j,"preview_overlay_timeout_ms",10,1000);
    preview_fps=integer(j,"preview_fps",1,30);full_interval=integer(j,"roi_full_scan_interval",1,30);
    roi_margin_scale=number(j,"roi_margin_scale",1,4);
    for(const char* k:{"calibrated","roi_enabled","bind_cores","realtime_scheduling","background_discovery","highlight_mode"})if(!j[k].is_boolean())throw std::runtime_error(std::string(k)+" must be boolean");
    calibrated=j["calibrated"];roi=j["roi_enabled"];bind=j["bind_cores"];realtime=j["realtime_scheduling"];
    background=j["background_discovery"];
    highlight=j["highlight_mode"];highlight_compensation=number(j,"highlight_compensation",0,100);
    exposure_mode=j["exposure_mode"].get<std::string>();exposure_dynamic=j["exposure_dynamic_framerate"].get<std::string>();exposure_us=number(j,"exposure_us",1,500000);
    if(exposure_mode!="keep"&&exposure_mode!="auto"&&exposure_mode!="manual")throw std::runtime_error("exposure_mode must be keep, auto or manual");
    if(exposure_dynamic!="keep"&&exposure_dynamic!="on"&&exposure_dynamic!="off")throw std::runtime_error("exposure_dynamic_framerate must be keep, on or off");
    tag_mm=number(j,"tag_size_m",.001,10)*1000;fx=number(j,"fx",.001,100000);fy=number(j,"fy",.001,100000);
    cx=number(j,"cx",-100000,100000);cy=number(j,"cy",-100000,100000);decimate=number(j,"quad_decimate",1,4);
    if(decimate!=1&&decimate!=1.5&&decimate!=2&&decimate!=3&&decimate!=4)throw std::runtime_error("Invalid decimation");
    if(j["capture_format"]!="MJPG"&&j["capture_format"]!="YUY2")throw std::runtime_error("Codec must be MJPG or YUY2");
    if(!j["distortion"].is_array()||j["distortion"].size()!=5)throw std::runtime_error("distortion requires 5 coefficients");
    for(size_t i=0;i<5;++i){if(!j["distortion"][i].is_number())throw std::runtime_error("Invalid distortion");distortion[i]=j["distortion"][i];if(!std::isfinite(distortion[i]))throw std::runtime_error("Nonfinite distortion");}
    capture_cpu=integer(j,"capture_cpu",0,CPU_SETSIZE-1);detect_cpu=integer(j,"detect_cpu",0,CPU_SETSIZE-1);
    publish_cpu=integer(j,"publish_cpu",0,CPU_SETSIZE-1);preview_cpu=integer(j,"preview_cpu",0,CPU_SETSIZE-1);
    control_cpu=integer(j,"control_cpu",0,CPU_SETSIZE-1);
    discovery_cpu=integer(j,"discovery_cpu",0,CPU_SETSIZE-1);
    workers=j["worker_cpus"].get<std::vector<int>>();web_cpus=j["web_cpus"].get<std::vector<int>>();
    if(workers.empty()||web_cpus.empty())throw std::runtime_error("CPU sets may not be empty");
    for(int c:workers)if(c<0||c>=CPU_SETSIZE)throw std::runtime_error("Invalid worker CPU");
    for(int c:web_cpus)if(c<0||c>=CPU_SETSIZE)throw std::runtime_error("Invalid web CPU");
    if(bind&&threads>int(workers.size()))throw std::runtime_error("detector_threads exceeds worker_cpus count");
    auto detection_cpus=workers;detection_cpus.push_back(detect_cpu);std::sort(detection_cpus.begin(),detection_cpus.end());detection_cpus.erase(std::unique(detection_cpus.begin(),detection_cpus.end()),detection_cpus.end());
    if(bind&&detection_workers>int(detection_cpus.size()))throw std::runtime_error("detection_workers exceeds available detection CPUs");
    const auto& discovery_list=j.at("discovery_worker_cpus");
    if(!discovery_list.is_array()||discovery_list.size()>8)
        throw std::runtime_error("discovery_worker_cpus must be a list of up to 8 CPUs");
    std::vector<int> discovery_cpus{discovery_cpu};
    if(!discovery_list.empty()){
        discovery_cpus.clear();
        for(const auto& value:discovery_list){
            if(!value.is_number_integer()||value<0||value>=CPU_SETSIZE)
                throw std::runtime_error("Invalid background detection CPU");
            int cpu=value;
            if(std::find(discovery_cpus.begin(),discovery_cpus.end(),cpu)!=discovery_cpus.end())
                throw std::runtime_error("Background detection CPUs must be distinct");
            discovery_cpus.push_back(cpu);
        }
        if(std::find(discovery_cpus.begin(),discovery_cpus.end(),discovery_cpu)==discovery_cpus.end())
            throw std::runtime_error("discovery_cpu must be included in discovery_worker_cpus");
    }
    if(bind&&background&&roi)for(int cpu:discovery_cpus){
        if(cpu==capture_cpu||cpu==publish_cpu||std::find(detection_cpus.begin(),detection_cpus.end(),cpu)!=detection_cpus.end())
            throw std::runtime_error("Background search must not share a capture/detection/publish CPU");
        if(!discovery_list.empty()&&(cpu==preview_cpu||cpu==control_cpu||std::find(web_cpus.begin(),web_cpus.end(),cpu)!=web_cpus.end()))
            throw std::runtime_error("Background search must not share a preview/control/Web CPU");
    }
}
json Config::publicJson()const{return j;}
const char* scanName(int v){static const char* n[]={"full","roi","fallback"};return v>=0&&v<3?n[v]:"full";}
const char* reasonName(int v){static const char* n[]={"no_tracks","periodic","area_limit","missing_tag","edge","disabled","predicted","resolution_changed","background_discovery"};return v>=0&&v<9?n[v]:"unknown";}
const std::array<MetricSpec,MetricCount> metricSpecs{{
    {"capture_ms","采集读取（含等待）",CaptureStream},{"capture_wait_ms","等待驱动与出队",CaptureStream},
    {"decode_ms","灰度解码",CaptureStream},{"driver_to_decode_ms","驱动时间戳到解码",CaptureStream},
    {"wait_ms","检测等待新帧",DetectionStream},{"gray_ms","相机模型准备",DetectionStream},
    {"detector_ms","AprilTag 搜索",DetectionStream},{"pose_ms","位姿与结果整理",DetectionStream},
    {"detect_ms","检测总处理",DetectionStream},{"frame_age_ms","解码后到坐标就绪",DetectionStream},
    {"driver_to_coordinates_ms","驱动时间戳到坐标就绪",DetectionStream},{"output_ms","坐标序列化与通知",OutputStream},
    {"draw_ms","画面绘制",PreviewStream},{"encode_ms","JPEG编码",PreviewStream},{"preview_frame_age_ms","预览帧龄",PreviewStream},
    {"driver_to_output_ms","驱动时间戳到服务端坐标发布",OutputStream},
    {"discovery_ms","后台全图搜索（不阻塞坐标）",DiscoveryStream},
    {"driver_to_dequeue_ms","驱动时间戳到取到压缩帧",CaptureStream},
    {"driver_frame_interval_ms","驱动帧时间戳间隔",CaptureStream},
    {"arrival_interval_ms","压缩帧到达间隔",CaptureStream},
    {"detection_queue_ms","解码完成到开始检测",DetectionStream},
    {"result_order_wait_ms","检测完成到开始发布",OutputStream}}};
AircraftPose aircraftPose(const Tag& t){
    // Underside tag: F=-(tag.X+tag.Y)/sqrt(2), D=-tag.Z, R=D cross F.
    const double a=std::sqrt(.5);
    const cv::Matx33d tag_body(-a,-a,0,-a,a,0,0,0,-1);
    // Upward optical axis: N=-camera.Y, E=-camera.X, D=-camera.Z.
    // This is a view-defined reference, not measured gravity or PX4 alignment.
    const cv::Matx33d ned_camera(0,-1,0,-1,0,0,0,0,-1);
    AircraftPose out;out.camera_body=t.rotation*tag_body;
    out.view_ned_body=ned_camera*out.camera_body;
    const auto& r=out.view_ned_body;
    const double cp=std::hypot(r(0,0),r(1,0)),deg=180./CV_PI;
    out.singular=cp<1e-6;
    out.rpy_deg={std::atan2(r(2,1),r(2,2))*deg,
        std::atan2(-r(2,0),cp)*deg,std::atan2(r(1,0),r(0,0))*deg};
    return out;
}
json poseJson(const Tag& t){
    if(!t.has_pose)return nullptr;
    const auto& p=t.translation;json m=json::array(),si=json::array(),r=json::array();
    for(int i=0;i<3;++i){m.push_back({t.rotation(i,0),t.rotation(i,1),t.rotation(i,2),p[i]});si.push_back({t.rotation(i,0),t.rotation(i,1),t.rotation(i,2),p[i]/1000});r.push_back({t.rotation(i,0),t.rotation(i,1),t.rotation(i,2)});}m.push_back({0,0,0,1});si.push_back({0,0,0,1});
    cv::Matx33d inverse_rotation=t.rotation.t();cv::Vec3d in_tag=-(inverse_rotation*p);
    // AprilTag +Z points into the printed tag. Rotate that frame 180 degrees
    // about its X axis to get a right-handed board frame with +Z out of the
    // printed face (up when that face lies horizontally and faces upwards).
    const cv::Matx33d tag_to_board(1,0,0,0,-1,0,0,0,-1);
    cv::Vec3d in_board=tag_to_board*in_tag;cv::Matx33d board_rotation=tag_to_board*inverse_rotation;
    json inverse=json::array(),inverse_m=json::array(),board=json::array(),board_m=json::array(),board_r=json::array();
    for(int i=0;i<3;++i){
        inverse.push_back({inverse_rotation(i,0),inverse_rotation(i,1),inverse_rotation(i,2),in_tag[i]});
        inverse_m.push_back({inverse_rotation(i,0),inverse_rotation(i,1),inverse_rotation(i,2),in_tag[i]/1000});
        board.push_back({board_rotation(i,0),board_rotation(i,1),board_rotation(i,2),in_board[i]});
        board_m.push_back({board_rotation(i,0),board_rotation(i,1),board_rotation(i,2),in_board[i]/1000});
        board_r.push_back({board_rotation(i,0),board_rotation(i,1),board_rotation(i,2)});
    }
    for(auto* matrix:{&inverse,&inverse_m,&board,&board_m})matrix->push_back({0,0,0,1});
    json camera={{"unit","mm"},{"frame","board_z_up"},{"origin","tag_black_border_center"},
        {"x",in_board[0]},{"y",in_board[1]},{"z",in_board[2]},
        {"x_mm",in_board[0]},{"y_mm",in_board[1]},{"z_mm",in_board[2]},
        {"x_m",in_board[0]/1000},{"y_m",in_board[1]/1000},{"z_m",in_board[2]/1000},
        {"height_mm",in_board[2]},{"horizontal_distance_mm",std::hypot(in_board[0],in_board[1])},
        {"distance_mm",cv::norm(in_board)},{"approximate",t.approximate},
        {"board_assumption","printed face horizontal and facing upwards; X=tag.X,Y=-tag.Y,Z=-tag.Z"},
        {"rotation_matrix",board_r},{"T_board_camera",board},{"T_board_camera_m",board_m}};
    const auto aircraft=aircraftPose(t);
    cv::Vec3d camera_body=-(aircraft.camera_body.t()*p);
    json body_rotation=json::array();for(int i=0;i<3;++i)body_rotation.push_back({aircraft.view_ned_body(i,0),aircraft.view_ned_body(i,1),aircraft.view_ned_body(i,2)});
    json measured={{"reference_frame","VIEW_NED"},{"body_frame","FRD"},{"unit","deg"},
        {"roll_deg",aircraft.singular?json(nullptr):json(aircraft.rpy_deg[0])},
        {"pitch_deg",aircraft.rpy_deg[1]},
        {"yaw_deg",aircraft.singular?json(nullptr):json(aircraft.rpy_deg[2])},
        {"euler_order","Rz(yaw) Ry(pitch) Rx(roll)"},{"euler_singular",aircraft.singular},
        {"approximate",t.approximate},{"rotation_matrix",body_rotation},
        {"forward_camera",{aircraft.camera_body(0,0),aircraft.camera_body(1,0),aircraft.camera_body(2,0)}},
        {"reference_definition","N=image up; E=image left; D=towards camera; upward-looking camera assumed vertical; not PX4 aligned"},
        {"mount_definition","F=-(tag.X+tag.Y)/sqrt(2); R=(-tag.X+tag.Y)/sqrt(2); D=-tag.Z"}};
    double d=cv::norm(p);return {{"unit","mm"},{"x",p[0]},{"y",p[1]},{"z",p[2]},
        {"x_mm",p[0]},{"y_mm",p[1]},{"z_mm",p[2]},{"x_m",p[0]/1000},{"y_m",p[1]/1000},{"z_m",p[2]/1000},
        {"distance_mm",d},{"distance_m",d/1000},{"T_camera_tag",m},{"T_camera_tag_m",si},{"rotation_matrix",r},
        {"rvec",{t.rvec[0],t.rvec[1],t.rvec[2]}},{"reprojection_error_px",t.error},{"approximate",t.approximate},
        {"T_tag_camera",inverse},{"T_tag_camera_m",inverse_m},
        {"camera_in_tag",{{"unit","mm"},{"x",in_tag[0]},{"y",in_tag[1]},{"z",in_tag[2]}}},
        {"camera_in_board",camera},
        {"aircraft_attitude",measured},
        {"camera_in_body",{{"unit","mm"},{"frame","FRD"},{"origin","tag_black_border_center"},
            {"forward_mm",camera_body[0]},{"right_mm",camera_body[1]},{"down_mm",camera_body[2]},
            {"horizontal_distance_mm",std::hypot(camera_body[0],camera_body[1])},{"distance_mm",d}}}};
}
json resultJson(const Result& v,bool full){
    const auto& f=v.meta;json tags=json::array();
    for(size_t i=0;i<v.count;++i){const auto& t=v.tags[i];json pose=poseJson(t);if(!full&&!pose.is_null()){pose.erase("T_camera_tag");pose.erase("T_camera_tag_m");pose.erase("rotation_matrix");pose.erase("rvec");
            pose.erase("T_tag_camera");pose.erase("T_tag_camera_m");
            for(const char* key:{"T_board_camera","T_board_camera_m","rotation_matrix","board_assumption"})pose["camera_in_board"].erase(key);
            for(const char* key:{"rotation_matrix","reference_definition","mount_definition"})pose["aircraft_attitude"].erase(key);
        }
        json tag={{"id",t.id},{"hamming",t.hamming},{"decision_margin",t.margin},{"pose",pose}};
        json corners=json::array();
        for(const auto& p:t.corners)corners.push_back({p.x,p.y});
        tag["corners_px"]=std::move(corners);
        tag["center_px"]={t.center.x,t.center.y};
        tags.push_back(std::move(tag));
    }
    json driver=nullptr;if(f.monotonic&&f.driver_ns&&v.ready_ns>=f.driver_ns)driver=(v.ready_ns-f.driver_ns)/1e6;
    json capture={{"camera_frame_id",f.id},{"driver_timestamp_ns",f.driver_ns},{"driver_timestamp_clock",f.monotonic?"monotonic":"unknown"},
        {"driver_timestamp_source",f.source==1?"start_of_exposure":f.source==0?"end_of_frame":"unknown"},
        {"driver_timestamp_flags",f.flags},{"dequeued_monotonic_ns",f.dequeued_ns},{"decoded_monotonic_ns",f.decoded_ns},
        {"capture_wait_ms",f.wait_ms},{"decode_ms",f.decode_ms},{"capture_skipped",f.skipped},
        {"driver_sequence",f.driver_sequence},{"driver_sequence_gaps",f.driver_dropped},{"encoded_bytes",f.encoded_bytes},
        {"driver_frame_interval_ms",std::isfinite(f.driver_interval_ms)?json(f.driver_interval_ms):json(nullptr)},
        {"arrival_interval_ms",std::isfinite(f.arrival_interval_ms)?json(f.arrival_interval_ms):json(nullptr)},
        {"driver_to_dequeue_ms",f.monotonic&&f.driver_ns&&f.dequeued_ns>=f.driver_ns?json((f.dequeued_ns-f.driver_ns)/1e6):json(nullptr)}};
    return {{"running",true},{"message","摄像头在线"},{"coordinate_unit","mm"},{"coordinate_schema_version",2},
        {"stream_id",std::to_string(v.session)},{"frame_id",f.id},{"timestamp",f.wall},{"published_at",wallSeconds()},
        {"published_monotonic_ns",v.ready_ns},{"capture",capture},{"capture_timing",capture},{"tags",std::move(tags)},{"fps",v.fps},
        {"frame_age_ms",(v.ready_ns-f.decoded_ns)/1e6},{"driver_to_coordinates_ms",driver},{"scan_mode",scanName(v.scan)},
        {"roi_skip_reason",reasonName(v.reason)},{"roi_area_ratio",v.area},{"roi_candidate_area_ratio",v.candidate_area},
        {"gray_ms",v.gray_ms},{"detector_ms",v.detector_ms},{"pose_ms",v.pose_ms},{"detect_ms",v.detect_ms},
        {"processing_ms",v.detect_ms},{"capture_ms",f.capture_ms},{"tags_truncated",v.truncated}};
}
void drawOverlay(cv::Mat& img,const Result& r,const Config& cfg){
    if(img.channels()==1)cv::cvtColor(img,img,cv::COLOR_GRAY2BGR);
    double sx=double(img.cols)/cfg.width,sy=double(img.rows)/cfg.height;
    cv::Matx33d k(cfg.calibrated?cfg.fx*sx:img.cols,0,cfg.calibrated?cfg.cx*sx:img.cols/2.,0,cfg.calibrated?cfg.fy*sy:img.cols,cfg.calibrated?cfg.cy*sy:img.rows/2.,0,0,1);
    cv::Mat dist(1,5,CV_64F,const_cast<double*>(cfg.distortion.data()));
    const auto& hold=cfg.j.at("landing");
    const auto origin=cameraToPad(hold,{0,0,0});auto target=hold.at("target_pad_mm").get<V3>(),offset=hold.at("cg_offset_pad_mm").get<V3>();
    cv::Vec3d camera_target{};
    for(int axis=0;axis<3;++axis){V3 unit{};unit[axis]=1;auto basis=cameraToPad(hold,unit);for(int k=0;k<3;++k)camera_target[axis]+=(basis[k]-origin[k])*(target[k]-offset[k]-origin[k]);}
    if(camera_target[2]>0){
        std::vector<cv::Point3d> point{{camera_target[0],camera_target[1],camera_target[2]}};std::vector<cv::Point2d> pixel;
        cv::projectPoints(point,cv::Vec3d(),cv::Vec3d(),k,dist,pixel);
        if(pixel[0].x>=0&&pixel[0].x<img.cols&&pixel[0].y>=0&&pixel[0].y<img.rows){
            cv::drawMarker(img,pixel[0],{255,255,0},cv::MARKER_CROSS,24,2,cv::LINE_AA);
            char label[64];std::snprintf(label,sizeof(label),"HOLD Z %.0fmm",camera_target[2]);
            cv::putText(img,label,pixel[0]+cv::Point2d(16,20),cv::FONT_HERSHEY_SIMPLEX,.5,{255,255,0},1,cv::LINE_AA);
        }
    }
    cv::putText(img,"VIEW NED: N=UP E=LEFT D=TOWARDS CAMERA",{8,18},cv::FONT_HERSHEY_SIMPLEX,.43,{255,255,255},1,cv::LINE_AA);
    for(size_t i=0;i<r.count;++i){const auto& t=r.tags[i];std::vector<cv::Point> points;for(auto p:t.corners)points.emplace_back(cvRound(p.x),cvRound(p.y));cv::polylines(img,points,true,{104,230,103},2);
        cv::putText(img,"ID "+std::to_string(t.id),t.center,cv::FONT_HERSHEY_SIMPLEX,.6,{104,230,103},2);
        if(t.has_pose){
            cv::drawFrameAxes(img,k,dist,t.rvec,t.translation,float(cfg.tag_mm/2),2);
            const auto a=aircraftPose(t);const double s=cfg.tag_mm*.85;
            std::vector<cv::Point3d> nose{{0,0,0},{-s/std::sqrt(2.),-s/std::sqrt(2.),0}};
            std::vector<cv::Point2d> pixels;cv::projectPoints(nose,t.rvec,t.translation,k,dist,pixels);
            // Reject a projected endpoint behind the optical plane.
            cv::Vec3d end=t.translation+s*cv::Vec3d(a.camera_body(0,0),a.camera_body(1,0),a.camera_body(2,0));
            if(end[2]>0&&cv::norm(pixels[1]-pixels[0])>2){
                cv::arrowedLine(img,pixels[0],pixels[1],{0,0,0},6,cv::LINE_AA,0,.23);
                cv::arrowedLine(img,pixels[0],pixels[1],{0,230,255},3,cv::LINE_AA,0,.23);
                cv::putText(img,"NOSE F",pixels[1]+cv::Point2d(5,-5),cv::FONT_HERSHEY_SIMPLEX,.5,{0,230,255},2,cv::LINE_AA);
            }
            char text[160];
            if(a.singular)std::snprintf(text,sizeof(text),"ID %d FRD P %+.1f | R/Y undefined",t.id,a.rpy_deg[1]);
            else std::snprintf(text,sizeof(text),"ID %d FRD R %+.1f P %+.1f Y %+.1f deg%s",t.id,a.rpy_deg[0],a.rpy_deg[1],a.rpy_deg[2],t.approximate?" EST":"");
            // A separate HUD avoids losing attitude text when the tag touches an edge.
            cv::Point at(8,42+int(i)*22);
            cv::putText(img,text,at,cv::FONT_HERSHEY_SIMPLEX,.47,{0,0,0},3,cv::LINE_AA);
            cv::putText(img,text,at,cv::FONT_HERSHEY_SIMPLEX,.47,{0,230,255},1,cv::LINE_AA);
        }}
}
}
