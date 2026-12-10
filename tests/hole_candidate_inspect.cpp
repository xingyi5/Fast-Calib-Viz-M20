#include "hole_detector.h"
#include <fstream>
#include <iostream>
#include <iomanip>
#include <cstdint>
int main(int argc,char** argv) {
    if(argc!=3) return 2;
    std::ifstream in(argv[1],std::ios::binary);
    std::vector<Eigen::Vector2d> points,edges;
    for(auto* list:{&points,&edges}) {
        uint32_t n=0;in.read(reinterpret_cast<char*>(&n),sizeof(n));
        if(n>10000000) return 2;
        for(uint32_t i=0;i<n;++i) {
            double xy[2];in.read(reinterpret_cast<char*>(xy),sizeof(xy));
            list->emplace_back(xy[0],xy[1]);
        }
    }
    if(!in) return 2;
    auto result=fast_calib::detectHoles(points,.12,.5,.4,edges);
    std::ofstream out(argv[2]);
    out<<"x,y,rmse,sectors,scan\n"<<std::setprecision(10);
    for(const auto& h:result.supported_candidates)
        out<<h.center.x()<<","<<h.center.y()<<","<<h.residual<<","<<h.sectors<<","<<h.from_scan<<"\n";
    Eigen::Vector2d lo=points.front(),hi=lo;
    for(const auto& p:points) {lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}
    lo.array()-=.08;hi.array()+=.08;
    auto raw=fast_calib::scanHoleCandidates(edges,.12,lo,int((hi.x()-lo.x())/.005)+1,int((hi.y()-lo.y())/.005)+1,.005);
    std::ofstream raw_out(std::string(argv[2])+".raw.csv");
    raw_out<<"x,y,rmse,sectors,scan\n";
    for(const auto& h:raw) raw_out<<h.center.x()<<","<<h.center.y()<<","<<h.residual<<","<<h.sectors<<",1\n";
    std::cout<<result.reason<<" candidates="<<result.candidates<<" selected="<<result.holes.size()
             <<" layout_error="<<result.layout_error<<"\n";
}
