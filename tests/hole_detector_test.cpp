#include "hole_detector.h"
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>
#include <sstream>

void require(bool ok, const std::string& msg) { if(!ok) throw std::runtime_error(msg); }
std::vector<Eigen::Vector2d> board(double width, double height, bool holes,
                                  bool rings=false, bool clipped=false,double aperture=.12) {
    std::vector<Eigen::Vector2d> pts;
    std::mt19937 gen(42); std::normal_distribution<double> noise(0,0.001);
    const double angle=0.34;
    Eigen::Rotation2Dd R(angle);
    for(double y=-0.52;y<0.52;y+=0.004) for(double x=-0.62;x<0.62;x+=0.004) {
        if(clipped && x>0.15) continue;
        if(rings && std::fmod(std::hypot(x+0.07,y-0.02),0.035)>0.004) continue;
        bool in=false;
        for(double cx:{-width/2,width/2}) for(double cy:{-height/2,height/2})
            if(std::hypot(x-cx,y-cy)<aperture) in=true;
        if(holes && in) continue;
        Eigen::Vector2d p=R*Eigen::Vector2d(x+noise(gen),y+noise(gen))+Eigen::Vector2d(0.1,-0.07);
        pts.push_back(p);
        if(x<0 && y<0) for(int k=0;k<3;++k) pts.push_back(p); // nonuniform duplicate density
    }
    return pts;
}
void scanBoard(std::vector<Eigen::Vector2d>& points,std::vector<Eigen::Vector2d>& edges) {
    Eigen::Rotation2Dd R(.34); Eigen::Vector2d offset(.1,-.07);
    for(double radius=.025;radius<.8;radius+=.045) {
        std::vector<Eigen::Vector2d> scan;std::vector<bool> board_return;
        for(double a=-M_PI;a<M_PI;a+=.004) {
            Eigen::Vector2d p(radius*std::cos(a),radius*std::sin(a));
            bool valid=std::abs(p.x())<.62 && std::abs(p.y())<.52;
            for(double x:{-.25,.25}) for(double y:{-.2,.2})
                if((p-Eigen::Vector2d(x,y)).norm()<.12) valid=false;
            scan.push_back(R*p+offset);board_return.push_back(valid);
            if(valid) points.push_back(scan.back());
        }
        for(size_t i=0;i<scan.size();++i) {
            size_t j=(i+1)%scan.size();
            if(board_return[i]!=board_return[j]) edges.push_back(board_return[i] ? scan[i] : scan[j]);
        }
    }
}
void checkCenters(const fast_calib::HoleResult& result,double width,double height,double limit) {
    require(result.holes.size()==4,"four circles: "+result.reason+" candidates="+std::to_string(result.candidates));
    double worst=0;
    for(double x:{-width/2,width/2}) for(double y:{-height/2,height/2}) {
        Eigen::Vector2d expected=Eigen::Rotation2Dd(0.34)*Eigen::Vector2d(x,y)+Eigen::Vector2d(0.1,-0.07);
        double best=1e9; for(const auto& h:result.holes) best=std::min(best,(h.center-expected).norm());
        worst=std::max(worst,best);
    }
    std::cout<<"center error "<<worst<<" m\n";
    require(worst<limit,"center error too high");
}
int main(int argc,char** argv) {
 try {
    checkCenters(fast_calib::detectHoles(board(0.5,0.4,true),.12,.5,.4),.5,.4,.008);
    checkCenters(fast_calib::detectHoles(board(0.5,0.4,true,true),.12,.5,.4),.5,.4,.018);
    checkCenters(fast_calib::detectHoles(board(0.6,0.45,true),.12,.6,.45),.6,.45,.008);
    checkCenters(fast_calib::detectHoles(board(.5,.4,true,false,false,.138),.12,.5,.4),.5,.4,.008);
    require(fast_calib::detectHoles(board(.5,.4,false,true),.12,.5,.4).holes.empty(),"solid scan rings accepted");
    require(fast_calib::detectHoles(board(.5,.4,true,false,true),.12,.5,.4).holes.empty(),"clipped board accepted");
    auto three_holes=board(.5,.4,true);
    for(const auto& p:board(.5,.4,false)) {
        Eigen::Vector2d local=Eigen::Rotation2Dd(-.34)*(p-Eigen::Vector2d(.1,-.07));
        if((local-Eigen::Vector2d(.25,.2)).norm()<.125) three_holes.push_back(p);
    }
    require(fast_calib::detectHoles(three_holes,.12,.5,.4).holes.empty(),"geometry proposals invented a fourth hole");
    require(fast_calib::detectHoles(board(.5,.4,true),.12,.7,.6).holes.empty(),"wrong geometry accepted");
    require(fast_calib::detectHoles({},.12,.5,.4).holes.empty(),"empty accepted");
    fast_calib::Hole hole;
    std::vector<Eigen::Vector2d> arc;
    for(int i=0;i<100;++i) { double a=i*.005; arc.emplace_back(.12*std::cos(a),.12*std::sin(a)); }
    require(!fast_calib::refineHole(arc,Eigen::Vector2d::Zero(),.12,hole),"short arc accepted");
    arc.clear();
    for(int i=0;i<200;++i) {double a=i*2*M_PI/200;arc.emplace_back(.18*std::cos(a),.18*std::sin(a));}
    require(!fast_calib::refineHole(arc,Eigen::Vector2d::Zero(),.12,hole),"incorrect aperture radius accepted");
    auto two=board(.5,.4,true);
    auto shifted=two;
    for(auto& p:shifted) p.x()+=2.0;
    two.insert(two.end(),shifted.begin(),shifted.end());
    require(fast_calib::detectHoles(two,.12,.5,.4).reason=="ambiguous four-hole layouts",
            "multiple equally plausible boards accepted");
    std::vector<Eigen::Vector2d> scan_points,scan_edges;
    scanBoard(scan_points,scan_edges);
    auto scan_result=fast_calib::detectHoles(scan_points,.12,.5,.4,scan_edges);
    checkCenters(scan_result,.5,.4,.012);
    std::cout<<"Scan discontinuities="<<scan_edges.size()<<"\n";
    std::cout<<"Synthetic checks passed\n";
    if(argc>1) {
        std::ifstream f(argv[1]); std::string line;
        while(std::getline(f,line) && line.find("DATA ascii")!=0) {}
        std::vector<Eigen::Vector2d> pts; double x,y,z;
        while(std::getline(f,line)) {std::istringstream row(line); if(row>>x>>y>>z) pts.emplace_back(x,y);}
        auto r=fast_calib::detectHoles(pts,.12,.5,.4);
        std::cout<<"Saved plane: points="<<pts.size()<<" candidates="<<r.candidates<<" holes="<<r.holes.size()<<" layout="<<r.layout_error<<" "<<r.reason<<"\n";
        for(auto& h:r.holes) std::cout<<h.center.transpose()<<" residual="<<h.residual<<" sectors="<<h.sectors<<"\n";
    }
 } catch(const std::exception& e) { std::cerr<<e.what()<<"\n";return 1; }
}
