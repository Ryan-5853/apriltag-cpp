#pragma once
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <opencv2/core.hpp>

namespace apt {
// One decoder per capture session. No compressed-frame queue or extra frame
// buffering: each submitted JPEG must complete before its UVC buffer is freed.
class JpegDecoder {
    struct Impl;
    std::unique_ptr<Impl> impl_;
public:
    JpegDecoder(int width,int height);
    ~JpegDecoder();
    JpegDecoder(const JpegDecoder&)=delete;
    JpegDecoder& operator=(const JpegDecoder&)=delete;
    void decode(const uint8_t* data,size_t size,cv::Mat& gray);
    std::string backend() const;
    std::string fallbackReason() const;
};
}
