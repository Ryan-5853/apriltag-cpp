#pragma once
#include "common.hpp"
extern "C" {
#include <apriltag.h>
#include <tag36h11.h>
}

namespace apt {
class Vision {
    Config cfg_;apriltag_family_t* family_=nullptr;apriltag_detector_t* detector_=nullptr;
    std::array<Tag,MaxTags> previous_{};size_t previous_count_=0;
    cv::Vec4d box_{},velocity_{};int stable_=0,since_full_=0,old_w_=0,old_h_=0;
    bool have_box_=false;
    std::vector<cv::Mat> rvecs_,tvecs_;
    void remember(const Result& r,int w,int h);
    void detect(const cv::Mat& image,cv::Point offset,Result& out);
    void estimate(Tag& tag,const cv::Matx33d& k,const cv::Mat& dist);
public:
    explicit Vision(const Config& cfg);
    ~Vision();
    Vision(const Vision&)=delete;Vision& operator=(const Vision&)=delete;
    void process(const cv::Mat& gray,Result& out,const Result* hints=nullptr,bool periodic=true,bool roi_only=false,bool reacquiring=false);
    void discover(const cv::Mat& gray,Result& out);
    std::vector<int> worker_tids;
};
}
