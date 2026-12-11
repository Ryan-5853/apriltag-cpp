#include "service.hpp"
#include "capture.hpp"
#include "vision.hpp"
#include "landing.hpp"
#include "arm_control.hpp"
#include "jpeg_decoder.hpp"
#include "parallel_detection.hpp"
#include "object_pool.hpp"
#include "preview_selection.hpp"
#include <linux/videodev2.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <poll.h>
#include <sys/socket.h>
#include <sys/resource.h>
#include <unistd.h>
#include <iostream>
#include <cmath>

namespace apt {
static Sample sampleFor(const FrameMeta& f){Sample s;s.frame_id=f.id;s.driver_ns=f.driver_ns;s.dequeued_ns=f.dequeued_ns;s.decoded_ns=f.decoded_ns;s.source=f.source;s.sequence=f.driver_sequence;s.gaps=f.driver_dropped;s.skipped=f.skipped;s.encoded_bytes=f.encoded_bytes;return s;}
class Engine {
    Shared& shared_;Profiler profiler_;std::string path_;Config cfg_;
    std::unique_ptr<Capture> capture_;std::unique_ptr<Vision> discovery_;
    std::vector<std::unique_ptr<Vision>> visions_;std::unique_ptr<ParallelDetection> pipeline_;
    std::unique_ptr<JpegDecoder> jpeg_decoder_;
    std::unique_ptr<LandingControl> landing_;
    std::unique_ptr<ArmControl> arm_;
    json arm_config_;
    std::atomic<bool> stop_{true};std::atomic<int> failed_{0};
    std::mutex error_mu_;std::string error_;
    std::vector<std::thread> threads_;
    Latest<Frame> discovery_frames_,preview_frames_;PreviewResults previews_;Latest<Result> discoveries_;
    ObjectPool<Frame> frame_pool_;ObjectPool<Result> result_pool_,discovery_pool_;
    std::atomic<uint64_t> published_{0},expired_before_publish_{0},publish_overruns_{0},frame_pool_drops_{0};
    std::atomic<uint64_t> last_publication_ns_{0};
    std::atomic<uint64_t> last_preview_frame_{0},preview_count_{0},preview_overlay_count_{0};
    std::atomic<double> preview_detection_age_ms_{-1};std::atomic<int> preview_tag_count_{-1};
    std::vector<std::vector<int>> lane_cpus_;std::vector<int> lane_threads_;
    std::atomic<double> draw_ms_{0},encode_ms_{0};
    std::atomic<double> discovery_ms_{0};std::atomic<uint64_t> discovery_id_{0};
    std::vector<int> discovery_cpus_,recovery_cpus_;
    std::atomic<uint64_t> recovery_since_{1};
    std::mutex discovery_mode_mu_;
    uint64_t last_roi_observation_=0;
    int discovery_tid_=0;
    uint64_t session_=0;json format_,runtime_;
    void placeDiscoveryThreads(bool recovering){
        if(recovery_cpus_.empty())return;
        if(discovery_tid_)bindThread(discovery_tid_,{recovering?recovery_cpus_.front():cfg_.discovery_cpu});
        // The coordinator runs the serial stages. All workers pull parallel
        // tasks from the same AprilTag pool, including during an in-flight scan.
        for(size_t i=0;i<recovery_cpus_.size();++i){
            int tid=discovery_->worker_tids[discovery_cpus_.size()+i];
            if(recovering)bindThread(tid,{recovery_cpus_[i]});
            else bindThread(tid,discovery_cpus_);
        }
    }
    void observeRoi(const Result& result){
        std::lock_guard<std::mutex> lock(discovery_mode_mu_);
        if(stop_||result.meta.id<=last_roi_observation_)return;
        last_roi_observation_=result.meta.id;
        const bool recovering=recovery_since_.load()!=0;
        const bool lost=result.count==0;
        if(lost==recovering)return;
        placeDiscoveryThreads(lost);
        recovery_since_=lost?result.meta.id:0;
    }
    void discoveryStatus(json& status){
        status["discovery_ms"]=discovery_ms_.load();status["discovery_frame_id"]=discovery_id_.load();
        status["discovery_recovering"]=discovery_&&recovery_since_.load()!=0;
    }
    void previewStatus(json& status){
        status["preview_frame_id"]=last_preview_frame_.load();status["preview_frames"]=preview_count_.load();status["preview_overlay_frames"]=preview_overlay_count_.load();
        double age=preview_detection_age_ms_.load();int count=preview_tag_count_.load();
        status["preview_detection_age_ms"]=age<0?json(nullptr):json(age);status["preview_tag_count"]=count<0?json(nullptr):json(count);
    }
    json pipelineStats(){
        auto policy=pipeline_->stats();policy["workers"]=cfg_.detection_workers;policy["timeout_ms"]=cfg_.detection_timeout_ms;
        policy["published"]=published_.load();policy["expired_before_publish"]=expired_before_publish_.load();policy["publication_deadline_overruns"]=publish_overruns_.load();policy["frame_pool_drops"]=frame_pool_drops_.load();return policy;
    }
    template<class F> void launch(std::string name,int cpu,int priority,F work){
        threads_.emplace_back([=]{try{setupThread(name,cpu,cfg_.bind,cfg_.realtime?priority:0);work();}
            catch(const std::exception& e){{std::lock_guard<std::mutex> l(error_mu_);error_=e.what();}failed_=1;stop_=true;shared_.running=false;}});
    }
    void offline(const std::string& message){
        json out={{"running",false},{"message",message},{"config",cfg_.publicJson()},{"tags",json::array()},
            {"fps",0},{"frame_id",nullptr},{"coordinate_unit","mm"},{"coordinate_schema_version",2},{"runtime",runtime_}};
        publishPackets(shared_,out.dump(),out.dump());
        {PacketLock l(shared_);shared_.jpeg_size=0;++shared_.preview_seq;}pthread_cond_broadcast(&shared_.packet_cv);
    }
    void captureLoop(){
        uint64_t id=0;bool had_preview=false;
        while(!stop_){
            const uint8_t* bytes=nullptr;size_t size=0;FrameMeta meta;
            if(!capture_->next(bytes,size,meta))continue;
            auto slot=frame_pool_.acquire();
            if(!slot){++frame_pool_drops_;capture_->requeue();continue;}
            uint64_t decode=nowNs();
            if(jpeg_decoder_)jpeg_decoder_->decode(bytes,size,slot->gray);
            else{size_t need=size_t(capture_->height()-1)*capture_->stride()+capture_->width()*2;
                if(size<need){capture_->requeue();continue;}
                for(int y=0;y<capture_->height();++y){auto* dst=slot->gray.ptr<uint8_t>(y);const auto* src=bytes+y*capture_->stride();for(int x=0;x<capture_->width();++x)dst[x]=src[x*2];}}
            capture_->requeue();
            if(slot->gray.empty())throw std::runtime_error("Camera image decode failed");
            if(cfg_.highlight)compensateHighlights(slot->gray,slot->processed,cfg_.highlight_compensation);
            meta.decoded_ns=nowNs();meta.id=++id;meta.wall=wallSeconds();meta.decode_ms=(meta.decoded_ns-decode)/1e6;meta.capture_ms=meta.wait_ms+meta.decode_ms;
            slot->meta=meta;Sample s=sampleFor(meta);s.values[CaptureMs]=meta.capture_ms;s.values[CaptureWaitMs]=meta.wait_ms;s.values[DecodeMs]=meta.decode_ms;
            if(meta.monotonic&&meta.driver_ns&&meta.decoded_ns>=meta.driver_ns)s.values[DriverDecodeMs]=(meta.decoded_ns-meta.driver_ns)/1e6;
            if(meta.monotonic&&meta.driver_ns&&meta.dequeued_ns>=meta.driver_ns)s.values[DriverDequeueMs]=(meta.dequeued_ns-meta.driver_ns)/1e6;
            s.values[DriverIntervalMs]=meta.driver_interval_ms;s.values[ArrivalIntervalMs]=meta.arrival_interval_ms;
            profiler_.record(CaptureStream,s,meta.dequeued_ns-uint64_t(meta.wait_ms*1e6));
            bool preview=shared_.preview_clients.load()>0;
            if(preview)preview_frames_.put(slot);
            else if(had_preview){preview_frames_.clear();previews_.clear();}
            had_preview=preview;
            // Full-image search continuously consumes only the latest frame.
            if(discovery_)discovery_frames_.put(slot);
            pipeline_->submit(std::move(slot),nowNs());
        }
    }
    void detectionLoop(size_t lane){
        uint64_t hint_sequence=0,last_recovery_hint=0;std::shared_ptr<Result> hints;
        while(!stop_){uint64_t wait=nowNs();auto job=pipeline_->waitJob(lane,stop_);if(!job)continue;
            auto frame=job->frame;uint64_t start=nowNs();
            if(start>=job->deadline){pipeline_->finish(lane,frame->meta.id,{},start);continue;}
            auto r=result_pool_.acquire();if(!r){pipeline_->finish(lane,frame->meta.id,{},nowNs());continue;}
            *r=Result{};r->meta=frame->meta;r->frame=std::move(frame);r->session=session_;r->wait_ms=(start-wait)/1e6;
            if(auto newer=discoveries_.peek(hint_sequence))hints=std::move(newer);
            bool usable=hints&&hints->meta.id<=r->meta.id;
            const uint64_t recovery_since=discovery_?recovery_since_.load():0;
            if(recovery_since){
                usable=usable&&hints->count&&hints->meta.id>=recovery_since&&hint_sequence!=last_recovery_hint;
                if(usable)last_recovery_hint=hint_sequence;
            }
            const cv::Mat& detection=r->frame->processed.empty()?r->frame->gray:r->frame->processed;
            visions_[lane]->process(detection,*r,usable?hints.get():nullptr,!discovery_,bool(discovery_),recovery_since!=0);
            r->ready_ns=nowNs();
            if(discovery_&&(!recovery_since||r->count))observeRoi(*r);
            // Preview annotation has its own lifetime, independent of whether
            // this result is eligible for time-critical coordinate publication.
            if(shared_.preview_clients.load()>0)previews_.put(r);
            Sample sample=sampleFor(r->meta);sample.values[WaitMs]=r->wait_ms;sample.values[GrayMs]=r->gray_ms;sample.values[DetectorMs]=r->detector_ms;sample.values[PoseMs]=r->pose_ms;sample.values[DetectMs]=r->detect_ms;
            sample.values[DetectionQueueMs]=(start-r->meta.decoded_ns)/1e6;
            sample.values[FrameAgeMs]=(r->ready_ns-r->meta.decoded_ns)/1e6;
            if(r->meta.monotonic&&r->meta.driver_ns&&r->ready_ns>=r->meta.driver_ns)sample.values[DriverCoordinatesMs]=(r->ready_ns-r->meta.driver_ns)/1e6;
            sample.scan=r->scan;sample.reason=r->reason;sample.tags=int(r->count);sample.area=r->area;sample.candidate_area=r->candidate_area;
            profiler_.record(DetectionStream,sample,start);
            pipeline_->finish(lane,r->meta.id,r,r->ready_ns);
        }
    }
    void discoveryLoop(){
        {
            std::lock_guard<std::mutex> lock(discovery_mode_mu_);
            discovery_tid_=gettid();
            placeDiscoveryThreads(recovery_since_.load()!=0);
        }
        uint64_t sequence=0;
        while(!stop_){auto frame=discovery_frames_.take(sequence,stop_);if(!frame)continue;
            auto r=discovery_pool_.acquire();if(!r)continue;
            *r=Result{};r->meta=frame->meta;r->frame=std::move(frame);uint64_t start=nowNs();
            const cv::Mat& detection=r->frame->processed.empty()?r->frame->gray:r->frame->processed;
            discovery_->discover(detection,*r);r->ready_ns=nowNs();discovery_ms_=r->detector_ms;discovery_id_=r->meta.id;
            Sample s=sampleFor(r->meta);s.values[DiscoveryMs]=r->detector_ms;s.tags=int(r->count);profiler_.record(DiscoveryStream,s,start);
            discoveries_.put(std::move(r));
        }
        std::lock_guard<std::mutex> lock(discovery_mode_mu_);
        discovery_tid_=0;
    }
    void outputLoop(){
        const double capture_edge=cfg_.j.at("landing").at("capture_edge_margin_percent").get<double>()/100.;
        uint64_t window=nowNs(),last_frame=0;int count=0;double fps=0;
        while(!stop_){auto completed=pipeline_->waitResult(stop_);if(!completed)continue;auto r=completed->result;uint64_t start=nowNs();
            // Reserve time for serialization; a second check follows the dumps.
            if(start+3000000>=completed->deadline){++expired_before_publish_;continue;}
            if(r->meta.id<=last_frame)throw std::runtime_error("Coordinate publication order regressed");
            ++count;if(start-window>=1000000000ULL){fps=count*1e9/(start-window);count=0;window=start;}r->fps=std::round(fps*10)/10;
            auto coordinates=resultJson(*r);auto status=resultJson(*r,true);status["config"]=cfg_.publicJson();status.update(format_);status["runtime"]=runtime_;
            const auto& lc=cfg_.j.at("landing");LandingObservation observation;
            observation.frame=r->meta.id;observation.stamp=r->meta.monotonic&&r->meta.driver_ns?r->meta.driver_ns:r->meta.decoded_ns;int target_count=0;
            for(size_t i=0;i<r->count;++i){const auto& t=r->tags[i];if(!t.has_pose)continue;
                auto p=cameraToPad(lc,{t.translation[0],t.translation[1],t.translation[2]});
                for(auto* packet:{&coordinates,&status})(*packet)["tags"][i]["tag_in_pad"]={{"unit","mm"},{"xyz",p},{"extrinsics_confirmed",lc.at("extrinsics_confirmed")}};
                if(t.id!=lc.at("target_tag_id").get<int>())continue;
                ++target_count;
                auto measured=aircraftPose(t);observation.visual_rpy_deg={measured.rpy_deg[0],measured.rpy_deg[1],measured.rpy_deg[2]};
                observation.visual_attitude_valid=!measured.singular&&!t.approximate;
                observation.tag_mm=p;auto offset=lc.at("cg_offset_pad_mm").get<V3>();for(int k=0;k<3;++k)observation.cg_mm[k]=p[k]+offset[k];
                const auto& cg=observation.cg_mm;
                if(!std::isfinite(cg[0])||!std::isfinite(cg[1])||!std::isfinite(cg[2])){
                    observation.fault=true;observation.reason="位置非有限值";
                }else if(!cfg_.calibrated||t.approximate||!lc.at("extrinsics_confirmed").get<bool>()){
                    observation.fault=true;observation.reason="内参或停机坪外参未确认";
                }else if(!std::isfinite(t.error)||!std::isfinite(t.margin)||t.translation[2]<=0||t.margin<lc.at("min_margin").get<double>()||t.error>lc.at("max_reprojection_px").get<double>()||t.hamming>lc.at("max_hamming").get<int>()){
                    observation.reason="目标质量不合格";
                }else if(std::hypot(cg[0],cg[1])>lc.at("workspace_radius_mm").get<double>()||cg[2]<lc.at("min_height_mm").get<double>()||cg[2]>lc.at("max_height_mm").get<double>()){
                    observation.fault=true;observation.reason="重心超出允许空间";
                }else{
                    observation.valid=true;observation.reason="有效";
                    const double width=r->frame->gray.cols,height=r->frame->gray.rows;
                    observation.inside_capture_area=true;
                    for(const auto& corner:t.corners){
                        observation.inside_capture_area=observation.inside_capture_area
                            &&corner.x>=width*capture_edge&&corner.x<width*(1.-capture_edge)
                            &&corner.y>=height*capture_edge&&corner.y<height*(1.-capture_edge);
                    }
                }
            }
            if(target_count>1){observation.valid=false;observation.fault=true;observation.reason="检测到重复目标 ID，无法确定飞机";}
            landing_->observe(observation);auto control=landing_->status();coordinates["landing"]=control;status["landing"]=control;
            for(auto* packet:{&coordinates,&status}){
                (*packet)["capture"]["timestamp_reference"]=format_.value("timestamp_reference","driver_defined");
                (*packet)["capture_timing"]["timestamp_reference"]=format_.value("timestamp_reference","driver_defined");
            }
            status["resolution"]={r->frame->gray.cols,r->frame->gray.rows};status["draw_ms"]=shared_.preview_clients>0?draw_ms_.load():0;status["encode_ms"]=shared_.preview_clients>0?encode_ms_.load():0;
            previewStatus(status);
            discoveryStatus(status);
            auto policy=pipelineStats();
            status["detection_pipeline"]=policy;coordinates["detection_pipeline"]=policy;
            uint64_t publishing=nowNs();coordinates["coordinates_ready_monotonic_ns"]=r->ready_ns;coordinates["published_monotonic_ns"]=publishing;
            if(r->meta.monotonic&&publishing>=r->meta.driver_ns)coordinates["driver_to_output_ms"]=(publishing-r->meta.driver_ns)/1e6;
            coordinates["publication_deadline_monotonic_ns"]=completed->deadline;
            auto coordinate_text=coordinates.dump(),status_text=status.dump();
            if(nowNs()+250000>=completed->deadline){++expired_before_publish_;continue;}
            last_publication_ns_=nowNs();publishPackets(shared_,coordinate_text,status_text);last_frame=r->meta.id;++published_;
            uint64_t published=nowNs();last_publication_ns_=published;if(published>completed->deadline)++publish_overruns_;Sample s=sampleFor(r->meta);s.values[OutputMs]=(published-start)/1e6;s.values[ResultOrderMs]=(start-r->ready_ns)/1e6;
            if(r->meta.monotonic&&r->meta.driver_ns&&published>=r->meta.driver_ns)s.values[DriverOutputMs]=(published-r->meta.driver_ns)/1e6;
            profiler_.record(OutputStream,s,start);
            if(published<=completed->deadline)arm_->submit(*r,published);
        }
    }
    void previewLoop(){
        // Linux nice is per-thread: optional preview yields CPU to HTTP/SSE.
        setpriority(PRIO_PROCESS,0,10);
        uint64_t sequence=0,result_sequence=0,last_frame=0;std::vector<uchar> jpeg;jpeg.reserve(1024*1024);
        while(!stop_){
            std::this_thread::sleep_for(std::chrono::milliseconds(1000/cfg_.preview_fps));if(stop_||shared_.preview_clients<=0)continue;
            auto frame=preview_frames_.take(sequence,stop_);if(!frame)continue;
            uint64_t selected_at=nowNs();
            auto selection=selectPreview(frame,previews_.peek(result_sequence),last_frame,selected_at,cfg_.preview_overlay_timeout_ms);if(!selection.frame)continue;
            uint64_t start=nowNs();cv::Mat image;
            if(cfg_.highlight){
                cv::Mat processed;
                if(selection.frame->processed.empty())compensateHighlights(selection.frame->gray,processed,cfg_.highlight_compensation);
                else processed=selection.frame->processed.clone();
                if(processed.size()!=selection.frame->gray.size())cv::resize(processed,processed,selection.frame->gray.size(),0,0,cv::INTER_LINEAR);
                if(selection.overlay)drawOverlay(processed,*selection.overlay,cfg_);
                cv::Mat original=selection.frame->gray.clone();
                if(original.channels()!=1)cv::cvtColor(original,original,cv::COLOR_BGR2GRAY);
                if(processed.channels()!=1)cv::cvtColor(processed,processed,cv::COLOR_BGR2GRAY);
                if(original.depth()!=CV_8U)original.convertTo(original,CV_8U);
                if(processed.depth()!=CV_8U)processed.convertTo(processed,CV_8U);
                cv::putText(original,"Original",{12,24},cv::FONT_HERSHEY_SIMPLEX,.65,cv::Scalar(255),2);
                cv::putText(processed,"Highlight compensation",{12,24},cv::FONT_HERSHEY_SIMPLEX,.65,cv::Scalar(255),2);
                image.create(original.rows,original.cols+processed.cols,CV_8UC1);
                original.copyTo(image(cv::Rect(0,0,original.cols,original.rows)));
                processed.copyTo(image(cv::Rect(original.cols,0,processed.cols,processed.rows)));
            }else{image=selection.frame->gray.clone();if(selection.overlay)drawOverlay(image,*selection.overlay,cfg_);}
            uint64_t drawn=nowNs();
            if(!cv::imencode(".jpg",image,jpeg,{cv::IMWRITE_JPEG_QUALITY,cfg_.jpeg}))throw std::runtime_error("JPEG encode failed");
            uint64_t done=nowNs();draw_ms_=(drawn-start)/1e6;encode_ms_=(done-drawn)/1e6;publishJpeg(shared_,jpeg);
            last_frame=selection.frame->meta.id;last_preview_frame_=last_frame;++preview_count_;if(selection.overlay)++preview_overlay_count_;
            if(selection.overlay){const auto& m=selection.overlay->meta;auto reference=m.monotonic&&m.driver_ns&&m.driver_ns<=m.dequeued_ns?m.driver_ns:m.dequeued_ns;preview_detection_age_ms_=(selected_at-reference)/1e6;preview_tag_count_=int(selection.overlay->count);}
            else{preview_detection_age_ms_=-1;preview_tag_count_=-1;}
            Sample s=sampleFor(selection.frame->meta);s.values[DrawMs]=draw_ms_;s.values[EncodeMs]=encode_ms_;s.values[PreviewAgeMs]=(done-selection.frame->meta.decoded_ns)/1e6;profiler_.record(PreviewStream,s,start);
        }
    }
public:
    Engine(Shared& shared,std::string path):shared_(shared),profiler_(shared),path_(std::move(path)),cfg_(json::parse(readFile(path_))),
        arm_(std::make_unique<ArmControl>(cfg_,path_)),arm_config_(cfg_.j.at("arm")){offline("正在启动 C++ 检测引擎");}
    ~Engine(){stop();}
    void start(){
        if(shared_.running)return;
        stop();failed_=0;session_=nowNs();
        try{
            // The codec library creates helper threads during initialization.
            // They inherit the capture CPU affinity from the creating thread.
            if(cfg_.bind)bindThread(0,{cfg_.capture_cpu});
            capture_=std::make_unique<Capture>(cfg_);format_=capture_->format();
            if(capture_->codec()==V4L2_PIX_FMT_MJPEG){
                jpeg_decoder_=std::make_unique<JpegDecoder>(capture_->width(),capture_->height());
                format_["decode_backend"]=jpeg_decoder_->backend();format_["decode_fallback_reason"]=jpeg_decoder_->fallbackReason();
            }else format_["decode_backend"]="direct YUYV luminance";
            frame_pool_.reset(12+4*cfg_.detection_workers,[this](Frame& f){f.gray.create(capture_->height(),capture_->width(),CV_8UC1);f.gray.setTo(0);if(cfg_.highlight){f.processed.create(capture_->height(),capture_->width(),CV_8UC1);f.processed.setTo(0);}else f.processed.release();});
            auto release_result=[](Result& r){r.frame.reset();};result_pool_.reset(16,{},release_result);discovery_pool_.reset(3,{},release_result);
            pipeline_=std::make_unique<ParallelDetection>(cfg_.detection_workers,cfg_.detection_timeout_ms);
            lane_cpus_.clear();lane_threads_.clear();visions_.clear();std::vector<int> cpus{cfg_.detect_cpu};for(int cpu:cfg_.workers)if(std::find(cpus.begin(),cpus.end(),cpu)==cpus.end())cpus.push_back(cpu);
            for(int lane=0;lane<cfg_.detection_workers;++lane){auto config=cfg_.j;std::vector<int> group;
                if(cfg_.detection_workers==1)group=cfg_.workers;
                else for(size_t k=lane*cpus.size()/cfg_.detection_workers;k<(lane+1)*cpus.size()/cfg_.detection_workers;++k)group.push_back(cpus[k]);
                if(group.empty())group=cpus;
                int threads=std::min(cfg_.threads,int(group.size()));config["detector_threads"]=threads;config["worker_cpus"]=group;config["detect_cpu"]=cfg_.detection_workers==1?cfg_.detect_cpu:group.front();config["detection_workers"]=1;
                lane_cpus_.push_back(group);lane_threads_.push_back(threads);visions_.push_back(std::make_unique<Vision>(Config(config)));
            }
            // MAVLink and the position loop run together in the control worker.
            if(cfg_.bind)bindThread(0,{cfg_.control_cpu});
            landing_=std::make_unique<LandingControl>(cfg_.j);
            discovery_ms_=0;discovery_id_=0;published_=0;expired_before_publish_=0;publish_overruns_=0;frame_pool_drops_=0;last_publication_ns_=0;last_preview_frame_=0;preview_count_=0;preview_overlay_count_=0;preview_detection_age_ms_=-1;preview_tag_count_=-1;
            discovery_cpus_.clear();recovery_cpus_.clear();
            recovery_since_=1;last_roi_observation_=0;discovery_tid_=0;
            if(cfg_.background&&cfg_.roi){
                discovery_cpus_=cfg_.j.at("discovery_worker_cpus").get<std::vector<int>>();
                if(discovery_cpus_.empty())discovery_cpus_.push_back(cfg_.discovery_cpu);
                auto pool_cpus=discovery_cpus_;
                if(cfg_.bind)for(int cpu:cpus){
                    if(pool_cpus.size()>=8)break;
                    recovery_cpus_.push_back(cpu);
                    pool_cpus.push_back(cpu);
                }
                auto background=cfg_.j;background["roi_enabled"]=false;background["background_discovery"]=false;
                background["detector_threads"]=pool_cpus.size();background["worker_cpus"]=pool_cpus;
                background["detect_cpu"]=cfg_.discovery_cpu;background["realtime_scheduling"]=false;
                background["detection_workers"]=1;discovery_=std::make_unique<Vision>(Config(background));
                if(!recovery_cpus_.empty()&&discovery_->worker_tids.size()!=pool_cpus.size())
                    throw std::runtime_error("AprilTag discovery worker count does not match the shared CPU pool");
            }
            if(cfg_.bind)bindThread(0,cfg_.web_cpus);
            std::vector<int> native_tids;for(auto& v:visions_)native_tids.insert(native_tids.end(),v->worker_tids.begin(),v->worker_tids.end());
            runtime_={{"implementation","C++17"},{"engine_pid",getpid()},{"bind_cores",cfg_.bind},{"worker_tids",native_tids},
                {"capture_cpu",cfg_.capture_cpu},{"detect_cpu",cfg_.detect_cpu},{"worker_cpus",cfg_.workers},{"publish_cpu",cfg_.publish_cpu},{"preview_cpu",cfg_.preview_cpu},{"web_cpus",cfg_.web_cpus},{"control_cpu",cfg_.control_cpu},
                {"background_discovery",bool(discovery_)},{"discovery_cpu",cfg_.discovery_cpu},{"discovery_worker_tids",discovery_?json(discovery_->worker_tids):json::array()},
                {"queue_policy","latest pending frame; bounded in-flight results; ordered publication; deadline discard"},{"report_policy","compute once after test in separate process"}};
            runtime_["detection_workers"]=cfg_.detection_workers;runtime_["detection_timeout_ms"]=cfg_.detection_timeout_ms;runtime_["lane_cpus"]=lane_cpus_;runtime_["lane_threads"]=lane_threads_;
            runtime_["discovery_worker_cpus"]=discovery_cpus_;
            runtime_["discovery_recovery_cpus"]=recovery_cpus_;
            if(!recovery_cpus_.empty())runtime_["discovery_recovery_coordinator_cpu"]=recovery_cpus_.front();
            runtime_["jpeg_capture_scheduling"]="SCHED_OTHER on capture_cpu to avoid exhausting the RT budget";
            runtime_["background_discovery_policy"]=discovery_?"continuous latest-frame full search; shared workers join on ROI loss; current-frame ROI verification":"disabled";
            stop_=false;shared_.running=true;
            // JPEG decoding can saturate this CPU. Keep it outside the RT
            // budget so the kernel does not suspend it for ~50 ms each second.
            launch("apt-capture",cfg_.capture_cpu,capture_->codec()==V4L2_PIX_FMT_MJPEG?0:20,[this]{captureLoop();});
            for(size_t lane=0;lane<visions_.size();++lane)launch("apt-detect"+std::to_string(lane),cfg_.detection_workers==1?cfg_.detect_cpu:lane_cpus_[lane].front(),15,[this,lane]{detectionLoop(lane);});
            launch("apt-publish",cfg_.publish_cpu,12,[this]{outputLoop();});
            launch("apt-preview",cfg_.preview_cpu,0,[this]{previewLoop();});
            // Continuous work on a dedicated core should not exhaust the RT quota.
            if(discovery_)launch("apt-discover",cfg_.discovery_cpu,0,[this]{discoveryLoop();});
        }catch(...){stop();if(cfg_.bind)bindThread(0,cfg_.web_cpus,false);throw;}
    }
    void stop(const std::string& message="摄像头已停止"){
        if(landing_)landing_->enable(false);
        arm_->enable(false);
        stop_=true;shared_.running=false;if(pipeline_)pipeline_->wake();preview_frames_.clear();previews_.clear();discovery_frames_.clear();discoveries_.clear();
        for(auto& t:threads_)if(t.joinable())t.join();
        threads_.clear();preview_frames_.clear();previews_.clear();discovery_frames_.clear();discoveries_.clear();
        landing_.reset();discovery_.reset();visions_.clear();pipeline_.reset();jpeg_decoder_.reset();capture_.reset();result_pool_.reset();discovery_pool_.reset();frame_pool_.reset();
        profiler_.finish(failed_?3:2);offline(message);
    }
    void tick(){
        if(failed_.exchange(0)){std::string e;{std::lock_guard<std::mutex> l(error_mu_);e=error_;}failed_=1;stop("检测引擎异常："+e);failed_=0;std::cerr<<e<<std::endl;}
        // Keep diagnostics fresh even when every result misses the deadline.
        // Status-only updates do not emit duplicate/out-of-order coordinates.
        if(shared_.running&&pipeline_&&nowNs()-last_publication_ns_.load()>250000000){
            json status={{"running",true},{"deadline_starved",true},{"message","等待满足发布截止时间的检测结果"},{"config",cfg_.publicJson()},
                {"tags",json::array()},{"fps",0},{"frame_id",nullptr},{"runtime",runtime_},{"coordinate_unit","mm"},{"coordinate_schema_version",2},
                {"detection_pipeline",pipelineStats()},{"landing",landing_->status()}};
            previewStatus(status);
            discoveryStatus(status);
            status["draw_ms"]=shared_.preview_clients>0?draw_ms_.load():0;status["encode_ms"]=shared_.preview_clients>0?encode_ms_.load():0;
            status.update(format_);auto text=status.dump();
            PacketLock lock(shared_);
            if(nowNs()-last_publication_ns_.load()>250000000&&text.size()<=StatusCapacity){std::memcpy(shared_.status,text.data(),text.size());shared_.status_size=text.size();}
        }
        profiler_.progress();
    }
    json command(const json& req){
        std::string action=req.at("action");
        if(action=="arm_status")return arm_->status();
        if(action=="arm_slice")return arm_->slice(req.at("index").get<int>());
        if(action=="arm_install"){
            arm_->install(req.at("staged_table").get<std::string>());
            return arm_->status();
        }
        if(action=="arm_clear"){
            arm_->clear(req.at("workflow_key").get<std::string>());
            return arm_->status();
        }
        if(action=="arm_start"||action=="arm_stop"){
            if(action=="arm_start"&&!shared_.running)throw std::runtime_error("请先启动摄像头");
            arm_->enable(action=="arm_start");
            return arm_->status();
        }
        if(action=="arm_grasp"||action=="arm_release"){
            const bool close=action=="arm_grasp";
            const int ticks=arm_->moveGripper(close);
            auto status=arm_->status();
            status[close?"grasp_ticks":"release_ticks"]=ticks;
            return status;
        }
        if(action=="arm_config"){
            if(arm_->status().at("enabled").get<bool>())throw std::runtime_error("请先停止机械臂追踪");
            auto next=arm_config_;
            next.merge_patch(req.at("config"));
            validateArm(next);
            if(next.at("serial_device")==cfg_.j.at("landing").at("serial_device"))
                throw std::runtime_error("机械臂和 MAVLink 需要独立串口");
            auto stored=cfg_.j;stored["arm"]=next;
            atomicWrite(path_,stored.dump(2)+"\n");
            arm_->configure(next);
            arm_config_=std::move(next);
            return arm_->status();
        }
        if(action=="control_status")return landing_?landing_->status():json{{"enabled",false},{"valid",false},{"active",false},{"holding",false},{"message","摄像头已停止；控制关闭"}};
        if(action=="control_start"||action=="control_stop"){
            if(!landing_){if(action=="control_stop")return {{"enabled",false}};throw std::runtime_error("请先启动摄像头");}
            landing_->enable(action=="control_start");return landing_->status();
        }
        if(action=="camera_start"){start();return {{"ok",true}};}
        if(action=="camera_stop"){stop();return {{"ok",true}};}
        if(action=="test_start"){if(!shared_.running)throw std::runtime_error("请先启动摄像头");auto context=cfg_.publicJson();context["capture_device"]=format_;profiler_.start(req.value("duration_s",30.),context);return profiler_.progress();}
        if(action=="test_stop"){profiler_.finish();return profiler_.progress();}
        if(action=="config"){
            if(shared_.test_state==Collecting||shared_.test_state==Finalizing)throw std::runtime_error("测试期间不能修改配置");
            auto merged=cfg_.j;merged["arm"]=arm_config_;Config old(merged);
            merged.merge_patch(req.at("config"));Config next(merged);
            bool active=shared_.running;stop();cfg_=next;
            try{
                arm_=std::make_unique<ArmControl>(cfg_,path_);arm_config_=cfg_.j.at("arm");
                start();atomicWrite(path_,cfg_.j.dump(2)+"\n");
            }catch(const std::exception& e){
                std::string detail=e.what();stop();cfg_=old;
                arm_=std::make_unique<ArmControl>(cfg_,path_);arm_config_=cfg_.j.at("arm");
                if(active)try{start();}catch(...){}
                throw std::runtime_error("配置失败，已恢复原配置："+detail);
            }
            return {{"ok",true},{"config",cfg_.publicJson()}};
        }
        throw std::runtime_error("Unknown engine command");
    }
};
int runEngine(Shared& shared,const std::string& runtime,const std::string& path){
    cv::setNumThreads(1);Engine engine(shared,path);int listener=controlListener(runtime);
    try{engine.start();}catch(const std::exception& e){std::cerr<<"Camera startup: "<<e.what()<<std::endl;engine.stop(e.what());}
    while(!interrupted&&!shared.shutdown){pollfd p{listener,POLLIN,0};int ready=poll(&p,1,200);engine.tick();if(ready<=0||!(p.revents&POLLIN))continue;
        int peer=accept4(listener,nullptr,nullptr,SOCK_CLOEXEC);if(peer<0)continue;timeval timeout{2,0};setsockopt(peer,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
        std::array<char,65536> buffer{};ssize_t size=recv(peer,buffer.data(),buffer.size(),0);json response;
        try{if(size<=0||size==ssize_t(buffer.size()))throw std::runtime_error("Invalid control packet");response=engine.command(json::parse(buffer.data(),buffer.data()+size));}
        catch(const std::exception& e){response={{"error",e.what()}};}
        auto data=response.dump();send(peer,data.data(),data.size(),MSG_NOSIGNAL);::close(peer);
    }
    engine.stop();::close(listener);return 0;
}
}
