#include "common.hpp"
#include <cmath>
#include <iostream>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

using namespace apt;
static void check(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
static cv::Matx33d rotation(cv::Vec3d axis,double degrees){cv::Matx33d r;cv::Rodrigues(axis*(degrees*CV_PI/180.),r);return r;}
static Tag tagAtNorth(){
    Tag t;t.id=7;t.has_pose=true;t.approximate=false;t.translation={0,0,600};
    t.rotation=rotation({0,0,1},45);cv::Rodrigues(t.rotation,t.rvec);return t;
}
static void angles(const Tag& t,double roll,double pitch,double yaw){
    auto a=aircraftPose(t);check(!a.singular,"Unexpected Euler singularity");
    check(std::abs(a.rpy_deg[0]-roll)<1e-7,"Roll direction wrong");
    check(std::abs(a.rpy_deg[1]-pitch)<1e-7,"Pitch direction wrong");
    check(std::abs(std::remainder(a.rpy_deg[2]-yaw,360.))<1e-7,"Yaw direction wrong");
    check(std::abs(cv::determinant(a.view_ned_body)-1)<1e-9,"FRD rotation is mirrored");
}
int main(int argc,char** argv){try{
    const auto north=tagAtNorth();angles(north,0,0,0);
    // In a bottom view, east projects LEFT. Rotating the tag clockwise in the
    // image moves the nose west; this must not be treated as a top-down view.
    for(double yaw:{0.,45.,90.,-90.,179.,-179.}){
        auto t=north;t.rotation=rotation({0,0,1},-yaw)*north.rotation;
        angles(t,0,0,yaw);
    }
    auto east=north;east.rotation=rotation({0,0,1},-90)*north.rotation;
    check(aircraftPose(east).camera_body(0,0)<-.999,"East nose must project left");
    for(double roll:{-30.,30.})for(double pitch:{-25.,25.})for(double yaw:{-120.,0.,90.}){
        // Physical camera-space rotations: nose-up around image LEFT (-X),
        // right-wing-down around image UP (-Y), yaw around TOWARDS CAMERA (-Z).
        auto t=north;t.rotation=rotation({0,0,-1},yaw)*rotation({-1,0,0},pitch)*rotation({0,-1,0},roll)*north.rotation;
        angles(t,roll,pitch,yaw);
    }
    for(double pitch:{-90.,90.}){
        auto t=north;t.rotation=rotation({-1,0,0},pitch)*north.rotation;
        auto j=poseJson(t)["aircraft_attitude"];
        check(j["euler_singular"]&&j["roll_deg"].is_null()&&j["yaw_deg"].is_null(),"Singular Euler angles must be null");
        check(std::abs(j["pitch_deg"].get<double>()-pitch)<1e-7,"Singular pitch wrong");
    }
    auto p=poseJson(north);check(p["camera_in_body"]["down_mm"]==600.,"Bottom camera must have positive body D");
    check(std::abs(p["camera_in_body"]["forward_mm"].get<double>())<1e-8,"Centered camera has nonzero F");
    auto approximate=north;approximate.approximate=true;check(poseJson(approximate)["aircraft_attitude"]["approximate"],"Calibration quality lost");
    Tag no_pose;check(poseJson(no_pose).is_null(),"Missing pose must stay null");
    Result r;r.count=1;r.tags[0]=north;r.meta.decoded_ns=nowNs();r.ready_ns=nowNs();
    check(resultJson(r,false)["tags"][0]["pose"]["aircraft_attitude"].contains("yaw_deg"),"SSE loses attitude");
    if(argc>1){
        Config cfg(json{{"bind_cores",false},{"calibrated",true},{"fx",640.},{"fy",640.},{"cx",320.},{"cy",240.},{"tag_size_m",.15}});
        auto& t=r.tags[0];t.center={320,240};
        std::vector<cv::Point3d> corners{{-75,75,0},{75,75,0},{75,-75,0},{-75,-75,0}};
        std::vector<cv::Point2d> pixels;cv::projectPoints(corners,t.rvec,t.translation,cv::Matx33d(640,0,320,0,640,240,0,0,1),cv::noArray(),pixels);
        for(int i=0;i<4;++i)t.corners[i]=pixels[i];
        cv::Mat image(480,640,CV_8UC3,cv::Scalar(35,35,35));drawOverlay(image,r,cfg);check(cv::imwrite(argv[1],image),"Preview fixture save failed");
    }
    std::cout<<"PASS: underside tag mount, cardinal headings, signed FRD roll/pitch/yaw, singularities, camera D, SSE and preview\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
