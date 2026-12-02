// stdin/stdout only: never constructs LandingControl or opens a serial port.
#include "common.hpp"
#include "landing.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
using namespace apt;
int main(int argc,char** argv){try{
    if(argc!=2)throw std::runtime_error("usage: aptag-control-preview CONFIG < JSON_LINES");
    Config config(json::parse(readFile(argv[1])));auto cfg=config.j.at("landing");
    AttitudeController controller;std::string line;uint8_t seq=0;bool captured=false;double hold_yaw=0;
    while(std::getline(std::cin,line)){
        auto input=json::parse(line);if(input.value("reset",false)){controller.reset();captured=false;}
        auto effective=cfg;double delta=0;
        if(cfg.at("yaw_reference")!="px4_fixed"){
            double visual=input.at("visual_yaw_deg"),px4=input.at("px4_yaw_deg");
            if(!std::isfinite(visual)||!std::isfinite(px4))throw std::runtime_error("Invalid yaw");
            if(!captured){hold_yaw=cfg.at("yaw_reference")=="visual_hold"?visual:cfg.at("yaw_target_deg").get<double>();captured=true;}
            delta=std::remainder(px4-visual,360.);
            effective["pad_x_heading_deg"]=cfg.at("pad_x_heading_deg").get<double>()+delta;
            effective["yaw_target_deg"]=std::remainder(hold_yaw+delta,360.);
        }
        auto camera=input.at("camera_mm").get<V3>();auto p=cameraToPad(cfg,camera);auto offset=cfg.at("cg_offset_pad_mm").get<V3>();for(int k=0;k<3;++k)p[k]+=offset[k];
        auto out=controller.step(effective,p,input.at("dt_s"),input.value("active",true));
        auto wire=mavAttitude(effective,seq++,input.value("time_boot_ms",uint32_t(0)),out);
        std::ostringstream hex;for(uint8_t v:wire)hex<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(v);
        V3 error{};for(int k=0;k<3;++k)error[k]=cfg.at("target_pad_mm")[k].get<double>()-p[k];
        std::cout<<json{{"dry_run",true},{"serial_frames_sent",0},{"position_pad_mm",p},{"error_mm",error},
            {"attitude_rpy_deg",out.rpy_deg},{"q_wxyz",out.q},{"thrust",out.thrust},{"saturated",out.saturated},
            {"yaw_offset_deg",delta},{"message_id",82},{"type_mask",7},{"wire_hex",hex.str()}}.dump()<<std::endl;
    }return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
