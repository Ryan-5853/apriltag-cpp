#pragma once
#include "common.hpp"
namespace apt {
class Capture {
    int fd_=-1,held_=-1;bool streaming_=false;
    std::array<void*,16> maps_{};std::array<size_t,16> sizes_{};
    unsigned count_=0,width_=0,height_=0,codec_=0,stride_=0;
    double fps_=0;
    uint64_t previous_driver_=0,previous_arrival_=0;uint32_t previous_sequence_=0;bool have_sequence_=false;
    std::vector<std::pair<uint32_t,int32_t>> restore_controls_;json controls_,device_;
    void configureExposure(const Config& cfg);
    void setControl(uint32_t id,int32_t value);
    json readControls() const;
    void close() noexcept;
public:
    explicit Capture(const Config& cfg);
    ~Capture(){close();}
    bool next(const uint8_t*& bytes,size_t& size,FrameMeta& meta);
    void requeue();
    int width()const{return int(width_);}int height()const{return int(height_);}
    unsigned codec()const{return codec_;}unsigned stride()const{return stride_;}
    json format()const;
};
}
