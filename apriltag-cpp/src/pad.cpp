#include "pad.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace apt {
V3 cameraToPad(const LandingJson& j,const V3& p){
    const auto a=j.at("camera_rpy_deg").get<V3>(),t=j.at("camera_origin_pad_mm").get<V3>();
    constexpr double rad=3.14159265358979323846/180.;
    double cr=std::cos(a[0]*rad),sr=std::sin(a[0]*rad),cp=std::cos(a[1]*rad),sp=std::sin(a[1]*rad),cy=std::cos(a[2]*rad),sy=std::sin(a[2]*rad);
    // Active camera-to-pad rotation Rz(yaw) Ry(pitch) Rx(roll), right handed.
    V3 q{p[0],cr*p[1]-sr*p[2],sr*p[1]+cr*p[2]};
    V3 r{cp*q[0]+sp*q[2],q[1],-sp*q[0]+cp*q[2]};
    return {cy*r[0]-sy*r[1]+t[0],sy*r[0]+cy*r[1]+t[1],r[2]+t[2]};
}
}
