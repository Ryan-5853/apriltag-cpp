#pragma once
#include "common.hpp"
namespace apt {
// Detection can complete out of order. A late older result must not replace a
// newer preview result, even when the coordinate publisher discarded it.
class PreviewResults {
    std::mutex mutex_;std::shared_ptr<Result> value_;uint64_t sequence_=0;
public:
    void put(std::shared_ptr<Result> result){std::lock_guard<std::mutex> lock(mutex_);if(!value_||result->meta.id>value_->meta.id){value_=std::move(result);++sequence_;}}
    std::shared_ptr<Result> peek(uint64_t& sequence){std::lock_guard<std::mutex> lock(mutex_);if(sequence==sequence_)return {};sequence=sequence_;return value_;}
    void clear(){std::lock_guard<std::mutex> lock(mutex_);value_.reset();++sequence_;}
};
struct PreviewSelection {std::shared_ptr<Frame> frame;std::shared_ptr<Result> overlay;};
inline PreviewSelection selectPreview(std::shared_ptr<Frame> latest,std::shared_ptr<Result> result,uint64_t last_frame,uint64_t now,double timeout_ms){
    if(!latest||latest->meta.id<=last_frame)return {};
    // Annotations are drawn only on their own image, and never rewind the
    // preview after a newer unannotated camera image has already been shown.
    if(result&&result->frame&&result->meta.id==result->frame->meta.id&&result->meta.id>last_frame&&result->meta.id<=latest->meta.id){
        const auto& meta=result->meta;
        auto reference=meta.monotonic&&meta.driver_ns&&meta.driver_ns<=meta.dequeued_ns?meta.driver_ns:meta.dequeued_ns;
        if(now<reference+uint64_t(timeout_ms*1e6))return {result->frame,std::move(result)};
    }
    return {std::move(latest),{}};
}
}
