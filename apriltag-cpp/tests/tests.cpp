#include "vision.hpp"
#include "ipc.hpp"
#include <cmath>
#include <filesystem>
#include <iostream>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <unistd.h>

using namespace apt;
static void require(bool condition,const char* message){if(!condition)throw std::runtime_error(message);}
static cv::Mat scene(int x=550,int id=0){
    cv::Mat gray(720,1280,CV_8UC1,cv::Scalar(255)),marker;
    cv::aruco::drawMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11),id,180,marker);
    marker.copyTo(gray(cv::Rect(x,260,180,180)));return gray;
}
int main(){try{
    cv::setNumThreads(1);
    auto dual_discovery=Config().j;
    dual_discovery.update(json{{"background_discovery",true},{"detection_workers",1},
        {"worker_cpus",{3,4,5}},{"discovery_worker_cpus",{1,6}},{"web_cpus",{0}},{"preview_cpu",0}});
    Config dedicated_cpus(dual_discovery);
    require(dedicated_cpus.j["discovery_worker_cpus"]==json({1,6}),"Two background CPUs not retained");
    dual_discovery["discovery_worker_cpus"]={1,5};
    bool overlap_rejected=false;
    try{Config overlapping(dual_discovery);}catch(const std::exception&){overlap_rejected=true;}
    require(overlap_rejected,"Background search could share a foreground CPU");
    require(Config(json{{"fps",400}}).fps==400,"400 FPS camera mode rejected");
    bool high_fps_rejected=false;try{Config bad(json{{"fps",401}});}catch(...){high_fps_rejected=true;}require(high_fps_rejected,"Out-of-range camera FPS accepted");
    bool rejected=false;try{Config bad(json{{"detector_threads",8}});}catch(...){rejected=true;}require(rejected,"Invalid worker count accepted");
    rejected=false;try{Config bad(json{{"fx",0}});}catch(...){rejected=true;}require(rejected,"Invalid camera model accepted");
    rejected=false;try{Config bad(json{{"exposure_mode","invalid"}});}catch(...){rejected=true;}require(rejected,"Invalid exposure mode accepted");
    require(Config(json{{"exposure_us",50}}).exposure_us==50,"Sub-100 us exposure was rejected");
    require(Config(json{{"exposure_ms",.05}}).exposure_us==50,"Legacy millisecond exposure was not migrated");
    rejected=false;try{Config bad(json{{"highlight_compensation",101}});}catch(...){rejected=true;}require(rejected,"Out-of-range highlight compensation accepted");
    require(Config().roi_margin_scale==1,"Legacy ROI margin changed");
    for(double value:{0.5,4.1}){
        rejected=false;try{Config bad(json{{"roi_margin_scale",value}});}catch(...){rejected=true;}
        require(rejected,"Out-of-range ROI margin accepted");
    }
    cv::Mat tones(64,128,CV_8UC1,cv::Scalar(30));tones(cv::Rect(64,0,64,64)).setTo(220);cv::Mat unchanged,compensated;
    compensateHighlights(tones,unchanged,0);require(cv::norm(tones,unchanged,cv::NORM_INF)==0,"Zero highlight compensation changed the image");
    compensateHighlights(tones,compensated,35);require(compensated.at<uint8_t>(32,16)>tones.at<uint8_t>(32,16),"Highlight compensation did not lift dark pixels");
    require(compensated.at<uint8_t>(32,112)<tones.at<uint8_t>(32,112),"Highlight compensation did not suppress highlights");
    const cv::Vec3d camera_board(120,-80,800),camera_tag(120,80,-800);
    for(const auto& rotation_vector:std::array<cv::Vec3d,4>{{{0,0,0},{.2,.1,0},{-.3,.15,.8},{.1,.2,2.8}}}){
        Tag simulated;simulated.has_pose=true;simulated.approximate=false;simulated.rvec=rotation_vector;cv::Rodrigues(rotation_vector,simulated.rotation);simulated.translation=-(simulated.rotation*camera_tag);
        auto value=poseJson(simulated);const auto& camera=value["camera_in_board"];
        require(std::abs(camera["x"].get<double>()-camera_board[0])<1e-8&&std::abs(camera["y"].get<double>()-camera_board[1])<1e-8&&std::abs(camera["z"].get<double>()-camera_board[2])<1e-8,"Camera coordinates changed with pure rotation");
        require(camera["height_mm"]==camera["z"]&&camera["z"].get<double>()>0,"Horizontal board height axis incorrect");
        cv::Matx44d forward,inverse;for(int row=0;row<4;++row)for(int col=0;col<4;++col){forward(row,col)=value["T_camera_tag"][row][col];inverse(row,col)=value["T_tag_camera"][row][col];}
        require(cv::norm(forward*inverse-cv::Matx44d::eye(),cv::NORM_INF)<1e-8,"Tag/camera transforms are not inverse");
    }
    Config cfg({{"bind_cores",false},{"width",1280},{"height",720},{"calibrated",true},{"fx",800.},{"fy",800.},{"cx",640.},{"cy",360.},{"tag_size_m",.21},{"roi_full_scan_interval",30}});
    Vision vision(cfg);Result r;vision.process(scene(),r);require(r.count==1&&r.tags[0].id==0,"Synthetic AprilTag was not detected");
    cv::Mat compensated_scene;compensateHighlights(scene(),compensated_scene,35);Vision compensated_vision(cfg);Result compensated_result;compensated_vision.process(compensated_scene,compensated_result);
    require(compensated_result.count==1&&compensated_result.tags[0].has_pose,"Tag detection failed on compensated image");
    require(r.tags[0].has_pose,"Pose unavailable");require(std::abs(r.tags[0].translation[2]-800.*210/180)<12,"Pose is not in millimetres");
    auto pose=poseJson(r.tags[0]);require(pose["unit"]=="mm"&&std::abs(pose["z"].get<double>()/1000-pose["z_m"].get<double>())<1e-9,"Coordinate schema units wrong");
    r=Result{};vision.process(scene(556),r);require(r.scan==Roi&&r.count==1,"Tracking did not use ROI");
    r=Result{};vision.process(scene(100),r);require(r.scan==Fallback&&r.count==1,"Same-frame full fallback failed");
    cv::Mat blank(720,1280,CV_8UC1,cv::Scalar(255));r=Result{};vision.process(blank,r);require(!r.count,"Stale tag survived missing frame");
    Config periodic=cfg;periodic.j["roi_full_scan_interval"]=2;periodic=Config(periodic.j);Vision other(periodic);
    auto wider_settings=cfg.j;
    wider_settings["roi_margin_scale"]=2;
    Config wider_config(wider_settings);
    Vision default_roi(cfg),wider_roi(wider_config);
    Result default_seed,wider_seed,default_jump,wider_jump;
    default_roi.process(scene(),default_seed);
    wider_roi.process(scene(),wider_seed);
    const auto fast_frame=scene(640);
    default_roi.process(fast_frame,default_jump,nullptr,false,true);
    wider_roi.process(fast_frame,wider_jump,nullptr,false,true);
    require(!default_jump.count&&wider_jump.count==1&&wider_jump.scan==Roi&&wider_jump.reason==Predicted,
        "Wider foreground ROI did not retain a tag after a sudden jump");

    Result old_hint;
    old_hint.frame=std::make_shared<Frame>();
    old_hint.frame->gray=scene();
    old_hint.meta.id=1;
    old_hint.meta.decoded_ns=1000000000ULL;
    wider_roi.discover(old_hint.frame->gray,old_hint);
    Vision default_recovery(cfg),wider_recovery(wider_config);
    Result default_recovered,wider_recovered;
    default_recovered.meta.id=2;
    default_recovered.meta.decoded_ns=1050000000ULL;
    wider_recovered.meta=default_recovered.meta;
    const auto recovery_frame=scene(585);
    default_recovery.process(recovery_frame,default_recovered,&old_hint,false,true);
    wider_recovery.process(recovery_frame,wider_recovered,&old_hint,false,true);
    require(!default_recovered.count&&wider_recovered.count==1&&wider_recovered.reason==BackgroundHint,
        "Wider background hint ROI did not recover a moving tag");
    Result a,b,c;other.process(scene(),a);other.process(scene(),b);other.process(scene(),c);require(a.scan==Full&&b.scan==Roi&&c.scan==Full,"Periodic scan schedule incorrect");
    Vision foreground(periodic),background(periodic);Result tracked;
    foreground.process(scene(),tracked,nullptr,false);
    for(int i=0;i<12;++i){tracked=Result{};foreground.process(scene(),tracked,nullptr,false);require(tracked.scan==Roi,"Background mode still performs periodic foreground full scans");}
    cv::Mat two=scene(),new_marker;cv::aruco::drawMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11),1,180,new_marker);new_marker.copyTo(two(cv::Rect(100,260,180,180)));
    Result hint;hint.frame=std::make_shared<Frame>();hint.frame->gray=two;hint.meta.id=100;hint.meta.decoded_ns=1000000000ULL;background.discover(two,hint);require(hint.count==2,"Background did not discover new tag");
    tracked=Result{};tracked.meta.id=101;tracked.meta.decoded_ns=1300000000ULL;foreground.process(two,tracked,&hint,false);require(tracked.count==1,"Expired hint was applied");
    tracked=Result{};tracked.meta.id=99;tracked.meta.decoded_ns=999999999ULL;foreground.process(two,tracked,&hint,false);require(tracked.count==1,"Future hint was applied");
    cv::Mat moved=scene();new_marker.copyTo(moved(cv::Rect(112,260,180,180)));
    tracked=Result{};tracked.meta.id=102;tracked.meta.decoded_ns=1066000000ULL;foreground.process(moved,tracked,&hint,false);
    require(tracked.scan==Roi&&tracked.count==2&&tracked.reason==BackgroundHint,"New target was not verified in current-frame ROI");
    bool fresh_position=false;for(size_t n=0;n<tracked.count;++n)if(tracked.tags[n].id==1)fresh_position=tracked.tags[n].center.x>200;
    require(fresh_position,"Output reused stale background coordinates");
    tracked=Result{};tracked.meta.id=103;tracked.meta.decoded_ns=1099000000ULL;foreground.process(blank,tracked,&hint,false);require(!tracked.count,"Background resurrected lost tags");
    Vision dedicated(cfg);
    Result waiting;waiting.meta.id=101;waiting.meta.decoded_ns=1060000000ULL;
    dedicated.process(two,waiting,nullptr,false,true);
    require(waiting.scan==Roi&&!waiting.count&&waiting.area==0,"Dedicated foreground performed full search without a hint");
    Result seeded;seeded.meta=waiting.meta;
    dedicated.process(moved,seeded,&hint,false,true);
    require(seeded.scan==Roi&&seeded.count==2&&seeded.reason==BackgroundHint,"Background hint did not bootstrap dedicated foreground");
    Result lost;lost.meta.id=102;lost.meta.decoded_ns=1080000000ULL;
    dedicated.process(blank,lost,&hint,false,true);
    require(lost.scan==Roi&&!lost.count&&lost.reason==MissingTag,"Dedicated foreground performed full recovery or reused an old pose");
    hint.ready_ns=1750000000ULL;
    Result delayed;delayed.meta.id=110;delayed.meta.decoded_ns=1800000000ULL;
    dedicated.process(moved,delayed,&hint,false,true);
    require(delayed.count==2&&delayed.reason==BackgroundHint,"Newly completed slow discovery could not seed recovery");
    Result no_recovery_hint;no_recovery_hint.meta=delayed.meta;
    dedicated.process(moved,no_recovery_hint,nullptr,false,true,true);
    require(!no_recovery_hint.count&&no_recovery_hint.area==0,"Reacquisition used the pre-loss ROI without a discovery hint");
    Result shifted;shifted.meta=hint.meta;shifted.ready_ns=hint.ready_ns;
    shifted.frame=std::make_shared<Frame>();shifted.frame->gray=scene(220);
    background.discover(shifted.frame->gray,shifted);
    require(shifted.count==1,"Reacquisition fixture did not discover the shifted tag");
    Result reseeded;reseeded.meta=delayed.meta;
    dedicated.process(moved,reseeded,&hint,false,true);
    require(reseeded.count==2,"Reacquisition fixture did not establish the old ROI");
    Result reverified;reverified.meta=delayed.meta;
    dedicated.process(shifted.frame->gray,reverified,&shifted,false,true,true);
    require(reverified.count==1&&reverified.scan==Roi&&reverified.reason==BackgroundHint,
        "Reacquisition did not verify a shifted tag when the old ROI tracked the same ID");
    Vision stale(cfg);
    Result expired;expired.meta.id=120;expired.meta.decoded_ns=1900000000ULL;
    stale.process(moved,expired,&hint,false,true);
    require(!expired.count&&expired.area==0,"Old discovery result remained eligible indefinitely");
    Latest<Frame> mailbox;std::atomic<bool> stop{false};uint64_t seq=0;
    auto first=std::make_shared<Frame>(),last=std::make_shared<Frame>();first->meta.id=1;last->meta.id=3;mailbox.put(first);mailbox.put(last);require(mailbox.take(seq,stop)->meta.id==3,"Mailbox queued stale frames");
    auto stats=distribution({1,2,3,4,100});require(std::abs(stats["p99"].get<double>()-96.16)<1e-6&&std::abs(stats["p999"].get<double>()-99.616)<1e-6,"Percentile interpolation wrong");
    std::string path="/tmp/aptag-tests-"+std::to_string(getpid());
    {SharedMap map(path,true);Profiler profiler(*map.ptr);profiler.start(1,cfg.j);Sample s;s.frame_id=4;s.values[DetectorMs]=3.25;
        for(size_t i=0;i<SampleLimit+2;++i)profiler.record(DetectionStream,s,nowNs());
        auto p=profiler.report(true);require(p["state"]=="running"&&p["metrics"].empty()&&!p["stats_ready"].get<bool>(),"Statistics computed during capture");
        profiler.finish();p=profiler.report(true);require(p["metrics"]["detector_ms"]["statistics"]["count"]==SampleLimit,"Bounded sample recording failed");
        require(p["sample_overflows"]["detection"]==2,"Overflow count incorrect");require(p["metrics"]["detector_ms"]["statistics"]["p999"]==3.25,"Recorded statistics wrong");
        profiler.start(1,cfg.j);require(profiler.progress()["sample_counts"]["detection"]==0,"Test samples not reset");profiler.finish();
        publishPackets(*map.ptr,"{\"frame_id\":5}","{\"running\":true}");require(json::parse(coordinatesPacket(*map.ptr))["frame_id"]==5,"Shared coordinate publication failed");
    }std::filesystem::remove(path);
    std::cout<<"PASS: AprilTag, mm pose, ROI/fallback/periodic scan, background discovery/current-frame verification/stale-hint rejection, latest frame, P99/P99.9, bounded profiler, shared publication\n";return 0;
}catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<std::endl;return 1;}}
