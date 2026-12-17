// Offline projection regression for the installed fan-shaped workspace.
#include "arm_control.hpp"
#include <iostream>
using namespace apt;
int main(int argc,char** argv) {
    if (argc!=2) return 2;
    const auto jsonTable=json::parse(readFile(argv[1]));
    ArmLookup lookup(jsonTable);
    const auto center=jsonTable.at("center").get<std::array<double,3>>();
    const auto rotation=jsonTable.at("rotation").get<std::array<std::array<double,3>,3>>();
    auto camera=[&](ArmPoint p){
        ArmPoint result(center.data());
        for(int i=0;i<3;++i) for(int j=0;j<3;++j) result[j]+=rotation[i][j]*p[i];
        return result;
    };
    for (int path=0;path<5;++path) {
        ArmLookupResult prev;
        double worst=0,travel=0;
        int gaps=0;
        for (int j=0;j<=120;++j) {
            double radius=path==0?65.:path==1?620.:path==4?310.:100.+j*3.;
            double theta=path==2?-2.95:path==3?-.95:-3.+j*.016;
            double height=path==4?420.:175.;
            auto target=camera({radius*std::cos(theta),radius*std::sin(theta),height});
            auto next=lookup.nearest(target,prev.ticks?std::optional<int>((*prev.ticks)[0]):std::nullopt,prev);
            if (!next.ticks) {++gaps;continue;}
            if (!next.uvh||(*next.uvh)[2]<250) return 3;
            if (prev.ticks) {
                double step=cv::norm(*next.target_camera-*prev.target_camera);
                worst=std::max(worst,step);travel+=step;
            }
            prev=next;
        }
        std::cout<<"path="<<path<<" worst="<<worst<<" travel="<<travel<<" missing="<<gaps<<std::endl;
        if(gaps||worst>10.001||travel<30) return 4;
    }
}
