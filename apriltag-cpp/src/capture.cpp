#include "capture.hpp"
#include <cerrno>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <cmath>

namespace apt {
static int call(int fd,unsigned long op,void* arg){int r;do{r=ioctl(fd,op,arg);}while(r<0&&errno==EINTR);return r;}
static void check(int rc,const char* op){if(rc<0)throw std::runtime_error(std::string(op)+": "+std::strerror(errno));}
static v4l2_buffer buffer(unsigned index=0){v4l2_buffer b{};b.type=V4L2_BUF_TYPE_VIDEO_CAPTURE;b.memory=V4L2_MEMORY_MMAP;b.index=index;return b;}
void Capture::setControl(uint32_t id,int32_t value){
    v4l2_queryctrl query{};query.id=id;
    if(call(fd_,VIDIOC_QUERYCTRL,&query)<0||(query.flags&V4L2_CTRL_FLAG_DISABLED))throw std::runtime_error("Requested exposure control is unsupported by camera");
    if(value<query.minimum||value>query.maximum)throw std::runtime_error("Requested exposure value is outside camera limits");
    v4l2_control old{};old.id=id;check(call(fd_,VIDIOC_G_CTRL,&old),"Read exposure control");
    if(old.value==value)return;
    restore_controls_.emplace_back(id,old.value);v4l2_control next{};next.id=id;next.value=value;check(call(fd_,VIDIOC_S_CTRL,&next),"Set exposure control");
}
json Capture::readControls()const{
    json out=json::object();
    for(const auto& entry:std::array<std::pair<const char*,uint32_t>,4>{{{"auto_exposure",V4L2_CID_EXPOSURE_AUTO},{"exposure_absolute_100us",V4L2_CID_EXPOSURE_ABSOLUTE},{"dynamic_framerate",V4L2_CID_EXPOSURE_AUTO_PRIORITY},{"gain",V4L2_CID_GAIN}}}){
        v4l2_control c{};c.id=entry.second;if(call(fd_,VIDIOC_G_CTRL,&c)==0)out[entry.first]=c.value;else out[entry.first]=nullptr;
    }
    out["read_at"]=isoTime();out["exposure_value_is_manual"]=out["auto_exposure"]==V4L2_EXPOSURE_MANUAL;
    out["note"]="Auto-mode exposure getter can report an inactive preset, not measured sensor integration time";
    return out;
}
void Capture::configureExposure(const Config& cfg){
    if(cfg.exposure_dynamic!="keep")setControl(V4L2_CID_EXPOSURE_AUTO_PRIORITY,cfg.exposure_dynamic=="on"?1:0);
    if(cfg.exposure_mode=="auto"){
        v4l2_querymenu menu{};menu.id=V4L2_CID_EXPOSURE_AUTO;menu.index=V4L2_EXPOSURE_APERTURE_PRIORITY;
        setControl(V4L2_CID_EXPOSURE_AUTO,call(fd_,VIDIOC_QUERYMENU,&menu)==0?V4L2_EXPOSURE_APERTURE_PRIORITY:V4L2_EXPOSURE_AUTO);
    }else if(cfg.exposure_mode=="manual"){
        setControl(V4L2_CID_EXPOSURE_AUTO,V4L2_EXPOSURE_MANUAL);
        // V4L2 expresses EXPOSURE_ABSOLUTE in 100 us units. Round down so a
        // sub-100 us request is not silently increased to a full 100 us step.
        setControl(V4L2_CID_EXPOSURE_ABSOLUTE,int32_t(std::floor(cfg.exposure_us/100.)));
    }
    controls_=readControls();controls_["requested_mode"]=cfg.exposure_mode;controls_["requested_exposure_us"]=cfg.exposure_us;
}
Capture::Capture(const Config& cfg){try{
    fd_=open(("/dev/video"+std::to_string(cfg.camera)).c_str(),O_RDWR|O_NONBLOCK|O_CLOEXEC);check(fd_,"open camera");
    v4l2_capability cap{};check(call(fd_,VIDIOC_QUERYCAP,&cap),"QUERYCAP");unsigned capabilities=cap.capabilities&V4L2_CAP_DEVICE_CAPS?cap.device_caps:cap.capabilities;
    std::string driver(reinterpret_cast<const char*>(cap.driver));
    device_={{"driver_name",driver},{"camera_model",std::string(reinterpret_cast<const char*>(cap.card))},{"timestamp_reference","driver_defined"}};
    if(driver=="uvcvideo"){
        try{std::string setting=readFile("/sys/module/uvcvideo/parameters/hwtimestamps");
            device_["uvc_hardware_timestamp_refinement"]=!setting.empty()&&setting[0]!='0'&&setting[0]!='N';
            device_["timestamp_reference"]=device_["uvc_hardware_timestamp_refinement"].get<bool>()?"uvc_hardware_pts_refined":"uvc_host_timestamp_without_hw_refinement";
        }catch(...){device_["uvc_hardware_timestamp_refinement"]=nullptr;}
    }
    if(!(capabilities&V4L2_CAP_VIDEO_CAPTURE)||!(capabilities&V4L2_CAP_STREAMING))throw std::runtime_error("Camera lacks single-plane streaming");
    codec_=cfg.j["capture_format"]=="MJPG"?V4L2_PIX_FMT_MJPEG:V4L2_PIX_FMT_YUYV;
    v4l2_format f{};f.type=V4L2_BUF_TYPE_VIDEO_CAPTURE;f.fmt.pix.width=cfg.width;f.fmt.pix.height=cfg.height;f.fmt.pix.pixelformat=codec_;f.fmt.pix.field=V4L2_FIELD_ANY;
    check(call(fd_,VIDIOC_S_FMT,&f),"S_FMT");if(f.fmt.pix.pixelformat!=codec_)throw std::runtime_error("Camera rejected requested codec");width_=f.fmt.pix.width;height_=f.fmt.pix.height;stride_=f.fmt.pix.bytesperline;
    v4l2_streamparm p{};p.type=V4L2_BUF_TYPE_VIDEO_CAPTURE;p.parm.capture.timeperframe.numerator=1;p.parm.capture.timeperframe.denominator=cfg.fps;
    check(call(fd_,VIDIOC_S_PARM,&p),"S_PARM");auto period=p.parm.capture.timeperframe;fps_=period.numerator?double(period.denominator)/period.numerator:0;
    configureExposure(cfg);
    // Keep enough buffers queued for bursts from the 400 FPS USB camera.
    // next() still drains old frames rather than building a FIFO backlog.
    v4l2_requestbuffers req{};req.type=V4L2_BUF_TYPE_VIDEO_CAPTURE;req.memory=V4L2_MEMORY_MMAP;req.count=8;check(call(fd_,VIDIOC_REQBUFS,&req),"REQBUFS");
    if(!req.count||req.count>maps_.size())throw std::runtime_error("Unexpected mmap buffer count");
    count_=req.count;
    for(unsigned i=0;i<count_;++i){auto b=buffer(i);check(call(fd_,VIDIOC_QUERYBUF,&b),"QUERYBUF");sizes_[i]=b.length;maps_[i]=mmap(nullptr,b.length,PROT_READ|PROT_WRITE,MAP_SHARED,fd_,b.m.offset);
        if(maps_[i]==MAP_FAILED)throw std::runtime_error("Camera mmap failed");
        check(call(fd_,VIDIOC_QBUF,&b),"QBUF");}
    auto type=V4L2_BUF_TYPE_VIDEO_CAPTURE;check(call(fd_,VIDIOC_STREAMON,&type),"STREAMON");streaming_=true;
}catch(...){close();throw;}}
void Capture::close()noexcept{if(fd_<0)return;if(streaming_){auto t=V4L2_BUF_TYPE_VIDEO_CAPTURE;call(fd_,VIDIOC_STREAMOFF,&t);}for(unsigned i=0;i<count_;++i)if(maps_[i]&&maps_[i]!=MAP_FAILED)munmap(maps_[i],sizes_[i]);
    for(auto it=restore_controls_.rbegin();it!=restore_controls_.rend();++it){v4l2_control c{};c.id=it->first;c.value=it->second;call(fd_,VIDIOC_S_CTRL,&c);}restore_controls_.clear();::close(fd_);fd_=-1;}
void Capture::requeue(){if(held_<0)return;auto b=buffer(unsigned(held_));check(call(fd_,VIDIOC_QBUF,&b),"requeue");held_=-1;}
bool Capture::next(const uint8_t*& bytes,size_t& size,FrameMeta& meta){
    requeue();uint64_t started=nowNs();pollfd p{fd_,POLLIN,0};int rc;do{rc=poll(&p,1,500);}while(rc<0&&errno==EINTR);check(rc,"camera poll");if(!rc)return false;
    auto selected=buffer();rc=call(fd_,VIDIOC_DQBUF,&selected);if(rc<0&&errno==EAGAIN)return false;check(rc,"DQBUF");held_=int(selected.index);unsigned skipped=0;
    for(unsigned i=1;i<count_;++i){auto next=buffer();rc=call(fd_,VIDIOC_DQBUF,&next);if(rc<0&&errno==EAGAIN)break;check(rc,"drain DQBUF");requeue();selected=next;held_=int(next.index);++skipped;}
    if(selected.index>=count_||selected.bytesused>sizes_[selected.index])throw std::runtime_error("Invalid V4L2 buffer bounds");
    if(!selected.bytesused||(selected.flags&V4L2_BUF_FLAG_ERROR)){requeue();return false;}
    meta=FrameMeta{};meta.id=selected.sequence;meta.flags=selected.flags;meta.skipped=skipped;
    meta.driver_ns=uint64_t(selected.timestamp.tv_sec)*1000000000ULL+uint64_t(selected.timestamp.tv_usec)*1000;
    meta.dequeued_ns=nowNs();meta.wait_ms=(meta.dequeued_ns-started)/1e6;meta.monotonic=(selected.flags&V4L2_BUF_FLAG_TIMESTAMP_MASK)==V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
    unsigned source=selected.flags&V4L2_BUF_FLAG_TSTAMP_SRC_MASK;meta.source=source==V4L2_BUF_FLAG_TSTAMP_SRC_SOE?1:source==V4L2_BUF_FLAG_TSTAMP_SRC_EOF?0:-1;
    meta.driver_sequence=selected.sequence;meta.encoded_bytes=selected.bytesused;
    if(have_sequence_){uint32_t delta=selected.sequence-previous_sequence_;if(delta>0&&delta<0x80000000U)meta.driver_dropped=delta-1;}
    if(previous_arrival_&&meta.dequeued_ns>=previous_arrival_)meta.arrival_interval_ms=(meta.dequeued_ns-previous_arrival_)/1e6;
    if(meta.monotonic&&previous_driver_&&meta.driver_ns>=previous_driver_)meta.driver_interval_ms=(meta.driver_ns-previous_driver_)/1e6;
    previous_arrival_=meta.dequeued_ns;previous_driver_=meta.monotonic?meta.driver_ns:0;previous_sequence_=selected.sequence;have_sequence_=true;
    bytes=static_cast<const uint8_t*>(maps_[selected.index]);size=selected.bytesused;return true;
}
json Capture::format()const{json result={{"capture_backend","C++ V4L2-MMAP"},{"capture_format",codec_==V4L2_PIX_FMT_MJPEG?"MJPG":"YUYV"},{"capture_fps",fps_},{"capture_buffers",count_},{"resolution",{width_,height_}},{"camera_controls",controls_}};result.update(device_);return result;}
}
