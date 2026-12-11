#include "vision.hpp"
#include <cmath>
#include <set>
#include <opencv2/calib3d.hpp>
#include <sched.h>

namespace apt {
Vision::Vision(const Config& cfg):cfg_(cfg){try{
    family_=tag36h11_create();detector_=apriltag_detector_create();
    if(!family_||!detector_)throw std::runtime_error("Cannot allocate AprilTag detector");
    apriltag_detector_add_family_bits(detector_,family_,2);
    detector_->nthreads=cfg.threads;detector_->quad_decimate=float(cfg.decimate);detector_->quad_sigma=0;
    detector_->refine_edges=true;detector_->decode_sharpening=.25;detector_->debug=false;
    rvecs_.reserve(2);tvecs_.reserve(2);
    // Native workers are lazy-created. Warm them before any other engine threads
    // are started, then bind each actual TID, not just the coordinator thread.
    auto before=taskIds();
    if(cfg.bind)bindThread(0,cfg.workers);
    cv::Mat blank(120,160,CV_8UC1,cv::Scalar(255));
    image_u8_t image{blank.cols,blank.rows,int(blank.step),blank.data};
    zarray_t* detections=apriltag_detector_detect(detector_,&image);apriltag_detections_destroy(detections);
    auto after=taskIds();for(int tid:after)if(!std::binary_search(before.begin(),before.end(),tid))worker_tids.push_back(tid);
    for(size_t i=0;i<worker_tids.size();++i){if(cfg.bind)bindThread(worker_tids[i],{cfg.workers[i%cfg.workers.size()]});
        if(cfg.realtime){sched_param p{};p.sched_priority=14;if(sched_setscheduler(worker_tids[i],SCHED_FIFO,&p))throw std::runtime_error("Cannot prioritize native AprilTag worker");}}
    if(cfg.bind)bindThread(0,{cfg.detect_cpu});
}catch(...){if(detector_)apriltag_detector_destroy(detector_);if(family_)tag36h11_destroy(family_);throw;}}
Vision::~Vision(){if(detector_)apriltag_detector_destroy(detector_);if(family_)tag36h11_destroy(family_);}
void Vision::detect(const cv::Mat& image,cv::Point offset,Result& out){
    image_u8_t header{image.cols,image.rows,int(image.step),image.data};
    zarray_t* detections=apriltag_detector_detect(detector_,&header);
    if(!detections)throw std::runtime_error("AprilTag returned no container");
    out.count=std::min(size_t(zarray_size(detections)),MaxTags);out.truncated=size_t(zarray_size(detections))>MaxTags;
    for(size_t i=0;i<out.count;++i){apriltag_detection_t* d=nullptr;zarray_get(detections,int(i),&d);auto& t=out.tags[i];t=Tag{};
        t.id=d->id;t.hamming=d->hamming;t.margin=d->decision_margin;t.center={d->c[0]+offset.x,d->c[1]+offset.y};
        for(int n=0;n<4;++n)t.corners[n]={d->p[n][0]+offset.x,d->p[n][1]+offset.y};}
    apriltag_detections_destroy(detections);
}
void Vision::remember(const Result& r,int w,int h){
    if(r.count){cv::Vec4d box(std::numeric_limits<double>::max(),std::numeric_limits<double>::max(),-1e30,-1e30);
        for(size_t i=0;i<r.count;++i)for(auto p:r.tags[i].corners){box[0]=std::min(box[0],p.x);box[1]=std::min(box[1],p.y);box[2]=std::max(box[2],p.x);box[3]=std::max(box[3],p.y);}
        bool same=r.count==previous_count_&&w==old_w_&&h==old_h_;
        for(size_t i=0;i<r.count&&same;++i){size_t a=0,b=0;for(size_t n=0;n<r.count;++n){a+=r.tags[n].id==r.tags[i].id;b+=previous_[n].id==r.tags[i].id;}same=a==b;}
        if(have_box_&&same){velocity_=.5*velocity_+.5*(box-box_);++stable_;}else{velocity_=cv::Vec4d();stable_=0;}
        box_=box;have_box_=true;
    }else{have_box_=false;velocity_=cv::Vec4d();stable_=0;}
    previous_count_=r.count;for(size_t i=0;i<r.count;++i)previous_[i]=r.tags[i];old_w_=w;old_h_=h;
}
void Vision::estimate(Tag& t,const cv::Matx33d& k,const cv::Mat& dist){
    double half=cfg_.tag_mm/2;
    std::array<cv::Point3d,4> obj{{{-half,half,0},{half,half,0},{half,-half,0},{-half,-half,0}}};
    cv::Mat objects(4,1,CV_64FC3,obj.data()),pixels(4,1,CV_64FC2,t.corners.data());
    rvecs_.clear();tvecs_.clear();
    int count=cv::solvePnPGeneric(objects,pixels,k,dist,rvecs_,tvecs_,false,cv::SOLVEPNP_IPPE_SQUARE);
    double best=std::numeric_limits<double>::infinity();
    for(int n=0;n<count;++n){cv::Vec3d rv=rvecs_[n],tv=tvecs_[n];cv::Matx33d rotation;cv::Rodrigues(rv,rotation);
        bool valid=true;for(int a=0;a<3;++a)valid=valid&&std::isfinite(tv[a])&&std::isfinite(rv[a]);
        for(auto p:obj){cv::Vec3d c=rotation*cv::Vec3d(p.x,p.y,p.z)+tv;valid=valid&&c[2]>0;}
        if(!valid)continue;
        std::array<cv::Point2d,4> projected;cv::Mat output(4,1,CV_64FC2,projected.data());cv::projectPoints(objects,rv,tv,k,dist,output);
        double error=0;for(int a=0;a<4;++a){auto delta=projected[a]-t.corners[a];error+=delta.dot(delta);}error=std::sqrt(error/4);
        if(std::isfinite(error)&&error<best){best=error;t.has_pose=true;t.translation=tv;t.rvec=rv;t.rotation=rotation;t.error=error;t.approximate=!cfg_.calibrated;}}
}
void Vision::discover(const cv::Mat& gray,Result& out){
    if(gray.type()!=CV_8UC1||gray.empty())throw std::runtime_error("Discovery requires uint8 grayscale");
    const uint64_t start=nowNs();
    const float configured=detector_->quad_decimate;
    // Background search only proposes a region, so search faster first.
    detector_->quad_decimate=std::max(configured,2.f);
    detect(gray,{0,0},out);
    detector_->quad_decimate=configured;
    if(!out.count&&configured<2.f)detect(gray,{0,0},out);
    out.detector_ms=(nowNs()-start)/1e6;
}
void Vision::process(const cv::Mat& gray,Result& out,const Result* hints,bool periodic,bool roi_only,bool reacquiring){
    if(gray.type()!=CV_8UC1||gray.empty())throw std::runtime_error("Vision requires uint8 grayscale");
    uint64_t start=nowNs();int w=gray.cols,h=gray.rows;
    double sx=double(w)/cfg_.width,sy=double(h)/cfg_.height;
    cv::Matx33d k(cfg_.calibrated?cfg_.fx*sx:w,0,cfg_.calibrated?cfg_.cx*sx:w/2.,0,cfg_.calibrated?cfg_.fy*sy:w,cfg_.calibrated?cfg_.cy*sy:h/2.,0,0,1);
    cv::Mat dist(1,5,CV_64F,cfg_.distortion.data());
    uint64_t prepared=nowNs();out.scan=Full;out.area=out.candidate_area=1;
    out.reason=!cfg_.roi?Disabled:reacquiring||!previous_count_?NoTracks:w!=old_w_||h!=old_h_?ResolutionChanged:Periodic;
    cv::Rect region;bool use=false;
    uint64_t max_age=std::max(uint64_t(200000000),uint64_t(2000000000ULL/cfg_.fps));
    if(roi_only)max_age=std::max(max_age,uint64_t(350000000));
    // Allow a bounded window for a newly completed, slow full search. Its
    // coordinates are used only to propose a crop on the current image.
    if(roi_only&&hints&&hints->ready_ns>hints->meta.decoded_ns){
        const auto search_age=hints->ready_ns-hints->meta.decoded_ns;
        max_age=std::max(max_age,std::min(uint64_t(1500000000),search_age+uint64_t(100000000)));
    }
    bool fresh=hints&&hints->frame&&hints->frame->gray.size()==gray.size()&&hints->meta.decoded_ns&&
        out.meta.decoded_ns>=hints->meta.decoded_ns&&out.meta.decoded_ns-hints->meta.decoded_ns<=max_age&&out.meta.id>=hints->meta.id;
    bool tracked=!reacquiring&&previous_count_&&w==old_w_&&h==old_h_;
    if(cfg_.roi&&((tracked&&(!periodic||since_full_<cfg_.full_interval-1))||(roi_only&&fresh&&hints->count))){
        const cv::Vec4d motion=tracked?velocity_:cv::Vec4d{};
        cv::Vec4d predicted=box_+motion;double dx=std::max(std::abs(motion[0]),std::abs(motion[2])),dy=std::max(std::abs(motion[1]),std::abs(motion[3]));
        double fraction=stable_>=3?.18:.30;
        double px=(std::max(tracked?(box_[2]-box_[0])*fraction:0.,16.)+dx*1.5)*cfg_.roi_margin_scale;
        double py=(std::max(tracked?(box_[3]-box_[1])*fraction:0.,16.)+dy*1.5)*cfg_.roi_margin_scale;
        cv::Vec4d bounds(std::min(box_[0],predicted[0])-px,std::min(box_[1],predicted[1])-py,std::max(box_[2],predicted[2])+px,std::max(box_[3],predicted[3])+py);
        // Hints only enlarge the search region. Their old corners/poses are
        // never copied into this frame's output or into tracking history.
        if(!tracked)bounds={double(w),double(h),0.,0.};
        bool added=false;
        if(fresh)for(size_t i=0;i<hints->count;++i){
            size_t known=0,found=0;if(tracked)for(size_t n=0;n<previous_count_;++n)known+=previous_[n].id==hints->tags[i].id;
            for(size_t n=0;n<hints->count;++n)found+=hints->tags[n].id==hints->tags[i].id;
            if(known>=found)continue;
            const double hint_px=std::max(px,24.*cfg_.roi_margin_scale);
            const double hint_py=std::max(py,24.*cfg_.roi_margin_scale);
            for(auto p:hints->tags[i].corners){bounds[0]=std::min(bounds[0],p.x-hint_px);bounds[1]=std::min(bounds[1],p.y-hint_py);bounds[2]=std::max(bounds[2],p.x+hint_px);bounds[3]=std::max(bounds[3],p.y+hint_py);}added=true;
        }
        int x0=std::clamp(int(std::floor(bounds[0])),0,w),y0=std::clamp(int(std::floor(bounds[1])),0,h);
        int x1=std::clamp(int(std::ceil(bounds[2])),0,w),y1=std::clamp(int(std::ceil(bounds[3])),0,h);
        x0=x0/6*6;y0=y0/6*6;region={x0,y0,std::max(0,x1-x0),std::max(0,y1-y0)};
        out.candidate_area=double(region.area())/(w*h);out.reason=added?BackgroundHint:AreaLimit;use=region.area()>0&&out.candidate_area<.85;
    }
    bool accepted=false;
    if(use){detect(gray(region),region.tl(),out);bool missing=false,touching=false;
        if(tracked)for(size_t i=0;i<previous_count_;++i){int a=0,b=0;for(size_t n=0;n<previous_count_;++n)a+=previous_[n].id==previous_[i].id;for(size_t n=0;n<out.count;++n)b+=out.tags[n].id==previous_[i].id;missing=missing||b<a;}
        for(size_t i=0;i<out.count;++i)for(auto p:out.tags[i].corners)touching=touching||(region.x>0&&p.x<region.x+8)||(region.y>0&&p.y<region.y+8)||(region.br().x<w&&p.x>region.br().x-8)||(region.br().y<h&&p.y>region.br().y-8);
        if(!missing&&!touching){out.scan=Roi;if(out.reason!=BackgroundHint)out.reason=Predicted;out.area=out.candidate_area;since_full_=std::min(since_full_+1,cfg_.full_interval);accepted=true;}
        else{out.scan=Fallback;out.reason=touching?Edge:MissingTag;have_box_=false;velocity_=cv::Vec4d();}}
    if(!accepted){
        since_full_=0;
        if(roi_only){out.scan=Roi;out.area=use?out.candidate_area:0;out.count=0;out.truncated=false;}
        else detect(gray,{0,0},out);
    }
    uint64_t detected=nowNs();remember(out,w,h);for(size_t i=0;i<out.count;++i)estimate(out.tags[i],k,dist);
    uint64_t done=nowNs();out.gray_ms=(prepared-start)/1e6;out.detector_ms=(detected-prepared)/1e6;out.pose_ms=(done-detected)/1e6;out.detect_ms=(done-start)/1e6;
}
}
