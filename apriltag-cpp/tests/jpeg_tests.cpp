#include "jpeg_decoder.hpp"
#include <opencv2/imgcodecs.hpp>
#include <iostream>
#include <vector>
#include <cmath>
using namespace apt;
int main(){try{
    cv::Mat a(480,640,CV_8UC1),b(480,640,CV_8UC1);
    for(int y=0;y<a.rows;++y)for(int x=0;x<a.cols;++x){a.at<uint8_t>(y,x)=uint8_t((x*3+y*7)%256);b.at<uint8_t>(y,x)=uint8_t(255-a.at<uint8_t>(y,x));}
    std::vector<uchar> encoded[2];cv::imencode(".jpg",a,encoded[0]);cv::imencode(".jpg",b,encoded[1]);
    cv::Mat reference[2]={cv::imdecode(encoded[0],cv::IMREAD_GRAYSCALE),cv::imdecode(encoded[1],cv::IMREAD_GRAYSCALE)},out;
    // Repeated sessions exercise channel release; alternating images catch
    // stale output and an accidental frame of buffering in the codec wrapper.
    for(int cycle=0;cycle<3;++cycle){JpegDecoder decoder(640,480);
        for(int i=0;i<20;++i){auto& bytes=encoded[i%2];decoder.decode(bytes.data(),bytes.size(),out);
            if(cv::norm(out,reference[i%2],cv::NORM_INF)>2)throw std::runtime_error("JPEG output differs or refers to an older frame");}
        bool rejected=false;try{decoder.decode(encoded[0].data(),8,out);}catch(...){rejected=true;}if(!rejected)throw std::runtime_error("Truncated JPEG accepted");
        auto wrong=encoded[0]; // A valid JPEG with dimensions different from the session.
        cv::Mat small(160,160,CV_8UC1,cv::Scalar(32));cv::imencode(".jpg",small,wrong);
        rejected=false;try{decoder.decode(wrong.data(),wrong.size(),out);}catch(...){rejected=true;}if(!rejected)throw std::runtime_error("Wrong JPEG dimensions accepted");
        std::cout<<"PASS JPEG lifecycle/ordering/pixels/header validation: "<<decoder.backend()<<std::endl;
    }
    return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}}
