#include "jpeg_decoder.hpp"
#include <opencv2/imgcodecs.hpp>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <limits>
#include <stdexcept>
#include <vector>

namespace apt {
struct JpegDecoder::Impl {
    int width,height;
    void* library=nullptr;void* decoder=nullptr;
    using Init=void*(*)();
    using Release=void(*)(void*);
    using Start=int32_t(*)(void*,const char*,int32_t,int32_t,int32_t,int32_t);
    using Stop=int32_t(*)(void*);
    using Submit=int32_t(*)(void*,char*,int32_t,int32_t,int32_t);
    using Get=int32_t(*)(void*,char*);
    Release release=nullptr;Stop stop=nullptr;Submit submit=nullptr;Get get=nullptr;
    bool started=false;std::vector<char> nv12;std::string reason;
    template<class T>T symbol(const char* name){auto p=dlsym(library,name);if(!p)throw std::runtime_error(std::string("Missing codec symbol: ")+name);return reinterpret_cast<T>(p);}
    void close(){if(decoder){if(started)stop(decoder);release(decoder);decoder=nullptr;}started=false;if(library){dlclose(library);library=nullptr;}}
    Impl(int w,int h):width(w),height(h){
        if(w<=0||h<=0||w>3840||h>2160)throw std::runtime_error("Invalid JPEG dimensions");
        const char* setting=std::getenv("APTAG_JPEG_BACKEND");std::string requested=setting?setting:"auto";
        if(requested!="auto"&&requested!="opencv"&&requested!="x5")throw std::runtime_error("APTAG_JPEG_BACKEND must be auto, opencv or x5");
        if(requested=="opencv"){reason="OpenCV explicitly selected";return;}
        try{
            // The simplified X5 API copies NV12 into caller memory. Restrict it
            // to aligned images so its padded output cannot overrun the buffer.
            if(w%16||h%16)throw std::runtime_error("X5 NV12 requires dimensions aligned to 16 pixels");
            library=dlopen("libspcdev.so",RTLD_NOW|RTLD_LOCAL);if(!library)throw std::runtime_error("X5 codec library unavailable");
            auto init=symbol<Init>("sp_init_decoder_module");release=symbol<Release>("sp_release_decoder_module");
            auto start=symbol<Start>("sp_start_decode");stop=symbol<Stop>("sp_stop_decode");
            submit=symbol<Submit>("sp_decoder_set_image");get=symbol<Get>("sp_decoder_get_image");
            nv12.resize(size_t(w)*h*3/2);decoder=init();if(!decoder)throw std::runtime_error("X5 decoder allocation failed");
            // SP_ENCODER_MJPEG = 3, from the installed sp_codec.h.
            if(start(decoder,"",0,3,w,h))throw std::runtime_error("X5 MJPEG decoder could not start on channel 0");
            started=true;
        }catch(const std::exception& e){reason=e.what();close();if(requested=="x5")throw;}
    }
    ~Impl(){close();}
};
JpegDecoder::JpegDecoder(int w,int h):impl_(std::make_unique<Impl>(w,h)){}
JpegDecoder::~JpegDecoder()=default;
std::string JpegDecoder::backend()const{return impl_->started?"X5 MJPEG / NV12 luminance":"OpenCV grayscale";}
std::string JpegDecoder::fallbackReason()const{return impl_->reason;}
void JpegDecoder::decode(const uint8_t* data,size_t size,cv::Mat& gray){
    if(!data||size<16||size>size_t(std::numeric_limits<int32_t>::max())||data[0]!=0xff||data[1]!=0xd8)
        throw std::runtime_error("Invalid JPEG bitstream");
    // Validate dimensions before the vendor API writes into a fixed-size NV12
    // buffer; JPEG headers must agree with the V4L2-negotiated dimensions.
    bool dimensions=false;
    for(size_t p=2;p+3<size;){
        if(data[p++]!=0xff)throw std::runtime_error("Invalid JPEG marker");
        while(p<size&&data[p]==0xff)++p;
        if(p>=size)break;
        unsigned marker=data[p++];if(marker==0xda||marker==0xd9)break;
        if(marker==0x01||(marker>=0xd0&&marker<=0xd8))continue;
        if(p+2>size)break;
        size_t length=(size_t(data[p])<<8)|data[p+1];if(length<2||length>size-p)break;
        bool sof=marker>=0xc0&&marker<=0xcf&&marker!=0xc4&&marker!=0xc8&&marker!=0xcc;
        if(sof){
            if(length<8)break;
            int h=(int(data[p+3])<<8)|data[p+4],w=(int(data[p+5])<<8)|data[p+6];
            if(w!=impl_->width||h!=impl_->height)throw std::runtime_error("JPEG header dimensions differ from camera format");
            dimensions=true;break;
        }
        p+=length;
    }
    if(!dimensions)throw std::runtime_error("JPEG frame header missing or truncated");
    if(impl_->started){
        if(impl_->submit(impl_->decoder,reinterpret_cast<char*>(const_cast<uint8_t*>(data)),0,int32_t(size),0))
            throw std::runtime_error("X5 JPEG input failed");
        if(impl_->get(impl_->decoder,impl_->nv12.data()))throw std::runtime_error("X5 JPEG output failed");
        gray.create(impl_->height,impl_->width,CV_8UC1);
        for(int y=0;y<impl_->height;++y)std::memcpy(gray.ptr(y),impl_->nv12.data()+size_t(y)*impl_->width,impl_->width);
    }else{
        cv::Mat compressed(1,int(size),CV_8UC1,const_cast<uint8_t*>(data));cv::imdecode(compressed,cv::IMREAD_GRAYSCALE,&gray);
    }
    if(gray.empty()||gray.type()!=CV_8UC1||gray.cols!=impl_->width||gray.rows!=impl_->height)
        throw std::runtime_error("JPEG output dimensions differ from negotiated camera format");
}
}
