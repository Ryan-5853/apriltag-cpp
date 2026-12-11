#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>

namespace apt {
using json = nlohmann::json;
constexpr size_t MaxTags=64, SampleLimit=8192, MetricCount=22, StreamCount=5;
uint64_t nowNs();
double wallSeconds();
std::string isoTime();
std::string readFile(const std::string& path);
void atomicWrite(const std::string& path,const std::string& data);
std::vector<int> taskIds();
bool bindThread(int tid,const std::vector<int>& cpus,bool required=true);
void setupThread(const std::string& name,int cpu,bool enabled,int priority=0);

struct Config {
    json j;
    explicit Config(json input=json::object());
    int camera=0,width=640,height=480,fps=400,threads=3,jpeg=80,preview_fps=15,full_interval=10;
    int detection_workers=2;double detection_timeout_ms=30;
    double preview_overlay_timeout_ms=100;
    double roi_margin_scale=1;
    bool calibrated=false,roi=true,bind=true,realtime=false,background=false,highlight=false;
    double tag_mm=50,fx=640,fy=640,cx=320,cy=240,decimate=3;
    std::string exposure_mode="manual",exposure_dynamic="off";double exposure_us=1000,highlight_compensation=35;
    std::array<double,5> distortion{};
    int capture_cpu=2,detect_cpu=3,publish_cpu=7,preview_cpu=1,discovery_cpu=1,control_cpu=7;
    std::vector<int> workers{4,5,6},web_cpus{0,1};
    json publicJson() const;
};

enum Metric {CaptureMs,CaptureWaitMs,DecodeMs,DriverDecodeMs,WaitMs,GrayMs,DetectorMs,PoseMs,DetectMs,FrameAgeMs,DriverCoordinatesMs,OutputMs,DrawMs,EncodeMs,PreviewAgeMs,DriverOutputMs,DiscoveryMs,DriverDequeueMs,DriverIntervalMs,ArrivalIntervalMs,DetectionQueueMs,ResultOrderMs};
enum Stream {CaptureStream,DetectionStream,OutputStream,PreviewStream,DiscoveryStream};
enum Scan {Full,Roi,Fallback};
enum Reason {NoTracks,Periodic,AreaLimit,MissingTag,Edge,Disabled,Predicted,ResolutionChanged,BackgroundHint};
const char* scanName(int mode);
const char* reasonName(int reason);
struct MetricSpec {const char* key;const char* label;Stream stream;};
extern const std::array<MetricSpec,MetricCount> metricSpecs;

struct FrameMeta {
    uint64_t id=0,driver_ns=0,dequeued_ns=0,decoded_ns=0;
    uint32_t flags=0,skipped=0,driver_sequence=0,driver_dropped=0,encoded_bytes=0;
    bool monotonic=false;
    int source=-1;
    double capture_ms=0,wait_ms=0,decode_ms=0,wall=0;
    double driver_interval_ms=std::numeric_limits<double>::quiet_NaN(),arrival_interval_ms=std::numeric_limits<double>::quiet_NaN();
};
struct Frame {cv::Mat gray,processed;FrameMeta meta;};
void compensateHighlights(const cv::Mat& source,cv::Mat& destination,double strength);
struct Tag {
    int id=0,hamming=0;double margin=0,error=0;
    std::array<cv::Point2d,4> corners{};
    cv::Point2d center;
    bool has_pose=false,approximate=true;
    cv::Vec3d translation{},rvec{};
    cv::Matx33d rotation=cv::Matx33d::eye();
};
struct Result {
    FrameMeta meta;
    uint64_t ready_ns=0,session=0;
    std::array<Tag,MaxTags> tags{};
    size_t count=0;bool truncated=false;
    Scan scan=Full;Reason reason=NoTracks;
    double area=1,candidate_area=1,gray_ms=0,detector_ms=0,pose_ms=0,detect_ms=0,wait_ms=0,fps=0;
    std::shared_ptr<Frame> frame;
};
struct AircraftPose {
    cv::Matx33d camera_body,view_ned_body;
    cv::Vec3d rpy_deg;
    bool singular=false;
};
AircraftPose aircraftPose(const Tag& t);
json poseJson(const Tag& t);
json resultJson(const Result& r,bool full=false);
void drawOverlay(cv::Mat& image,const Result& result,const Config& cfg);

template<class T> class Latest {
    std::mutex mu_;std::condition_variable cv_;std::shared_ptr<T> value_;uint64_t seq_=0;
public:
    void put(std::shared_ptr<T> value){ {std::lock_guard<std::mutex> l(mu_);value_=std::move(value);++seq_;}cv_.notify_all(); }
    std::shared_ptr<T> take(uint64_t& sequence,const std::atomic<bool>& stop){
        std::unique_lock<std::mutex> l(mu_);cv_.wait_for(l,std::chrono::milliseconds(100),[&]{return seq_!=sequence||stop.load();});
        if(stop||seq_==sequence)return {};
        sequence=seq_;return value_;
    }
    std::shared_ptr<T> peek(uint64_t& sequence){
        std::lock_guard<std::mutex> l(mu_);if(seq_==sequence)return {};
        sequence=seq_;return value_;
    }
    void clear(){std::lock_guard<std::mutex> l(mu_);value_.reset();++seq_;cv_.notify_all();}
};
}
