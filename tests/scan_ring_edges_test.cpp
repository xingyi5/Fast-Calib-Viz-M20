#include "scan_ring_edges.h"
#include "hole_detector.h"
#include <iostream>
#include <stdexcept>

template<typename T> void put(unsigned char* dst,T value,bool big) {
    uint16_t one=1;bool little=*reinterpret_cast<unsigned char*>(&one)==1;
    const auto* bytes=reinterpret_cast<const unsigned char*>(&value);
    bool reverse=big==little;
    for(size_t i=0;i<sizeof(T);++i) dst[i]=bytes[reverse ? sizeof(T)-1-i : i];
}
void require(bool ok,const char* message) {if(!ok) throw std::runtime_error(message);}
int main() {
 try {
    for(bool holes:{false,true}) for(bool big:{false,true}) {
        sensor_msgs::PointCloud2 msg;
        msg.width=1800;msg.height=18;msg.point_step=16;
        msg.row_step=msg.width*msg.point_step+8; // exercise organized row padding
        msg.is_bigendian=big;msg.data.resize(msg.height*msg.row_step);
        for(const auto& pair:std::vector<std::pair<std::string,int>>{{"x",0},{"y",4},{"z",8},{"ring",12}}) {
            sensor_msgs::PointField f;f.name=pair.first;f.offset=pair.second;f.count=1;
            f.datatype=f.name=="ring" ? sensor_msgs::PointField::UINT16 : sensor_msgs::PointField::FLOAT32;
            msg.fields.push_back(f);
        }
        std::vector<Eigen::Vector2d> plane,background;
        for(unsigned row=0;row<msg.height;++row) for(unsigned col=0;col<msg.width;++col) {
            unsigned sample=(msg.width-1-col)/2; // reversed scan order + dual returns
            double a=-M_PI+sample*(2*M_PI/900);
            double radius=.025+row*.045;
            double x=radius*std::cos(a),y=radius*std::sin(a);
            bool board=std::abs(x)<.62 && std::abs(y)<.52;
            for(double cx:{-.25,.25}) for(double cy:{-.2,.2})
                if(holes && std::hypot(x-cx,y-cy)<.12) board=false;
            bool nearer=(col%2)==0;
            double z=board && nearer ? 2.0 : 3.5;
            if(board && nearer) plane.emplace_back(x,y);
            if(z>2.1) background.emplace_back(x,y);
            unsigned char* p=msg.data.data()+row*msg.row_step+col*msg.point_step;
            put<float>(p,float(x*z/2),big);put<float>(p+4,float(y*z/2),big);
            put<float>(p+8,float(z),big);put<uint16_t>(p+12,uint16_t(row),big);
        }
        pcl::PointCloud<pcl::PointXYZ> edges;
        std::vector<fast_calib::ScanRingGap> gaps;
        require(fast_calib::appendScanRingEdges(msg,edges,&gaps),"ring fields not recognized");
        std::vector<Eigen::Vector2d> board_edges;
        for(const auto& p:edges) if(std::abs(p.z-2)<.001) board_edges.emplace_back(p.x,p.y);
        auto result=fast_calib::detectHoles(plane,.12,.5,.4,board_edges);
        require(holes ? result.holes.size()==4 : result.holes.empty(),
                "ring pipeline missed holes or accepted a solid board");
        double worst=0;
        if(holes) for(double x:{-.25,.25}) for(double y:{-.2,.2}) {
            double error=1;
            for(const auto& h:result.holes) error=std::min(error,(h.center-Eigen::Vector2d(x,y)).norm());
            worst=std::max(worst,error);
        }
        require(worst<.012,"ring center error too high");
        auto crossings=fast_calib::projectScanRingGaps(gaps,Eigen::Vector3d::UnitZ(),-2.0);
        std::vector<Eigen::Vector2d> corrected;
        for(const auto& p:crossings) corrected.emplace_back(p.x,p.y);
        auto corrected_result=fast_calib::detectHoles(plane,.12,.5,.4,corrected);
        require(holes ? corrected_result.holes.size()==4 : corrected_result.holes.empty(),
                "crossing correction missed holes or accepted a solid board");
        auto background_result=fast_calib::detectHoles(plane,.12,.5,.4,corrected,background);
        require(holes ? background_result.holes.size()==4 : background_result.holes.empty(),
                "background rays missed apertures or dual returns created false holes");
        if(holes) for(double x:{-.25,.25}) for(double y:{-.2,.2}) {
            double error=1;
            for(const auto& h:corrected_result.holes)
                error=std::min(error,(h.center-Eigen::Vector2d(x,y)).norm());
            require(error<.01,"corrected center error too high");
        }
        std::cout<<"holes="<<holes<<" big_endian="<<big<<" plane_edges="<<board_edges.size()<<" worst_error="<<worst<<" m\n";
        msg.fields.pop_back(); edges.clear();
        require(!fast_calib::appendScanRingEdges(msg,edges) && edges.empty(),"missing ring did not fall back safely");
    }
    // Midpoint is between adjacent projected beams, never between unrelated
    // board/background ranges. Ignore depth noise and foreground occluders.
    pcl::PointXYZ a(1,0,2),b(1.75*std::cos(.01),1.75*std::sin(.01),3.5);
    auto corrected=fast_calib::projectScanRingGaps({{a,b,.01,.01}},Eigen::Vector3d::UnitZ(),-2);
    require(corrected.size()==1,"background crossing missing");
    Eigen::Vector3d expected((1+std::cos(.01))*.5,std::sin(.01)*.5,2);
    require((corrected[0].getVector3fMap().cast<double>()-expected).norm()<1e-6,"crossing midpoint incorrect");
    b=pcl::PointXYZ(std::cos(.01),std::sin(.01),2.01);
    require(fast_calib::projectScanRingGaps({{a,b,.01,.01}},Eigen::Vector3d::UnitZ(),-2).empty(),"depth noise produced a crossing");
    b=pcl::PointXYZ(.5*std::cos(.01),.5*std::sin(.01),1);
    require(fast_calib::projectScanRingGaps({{a,b,.01,.01}},Eigen::Vector3d::UnitZ(),-2).empty(),"foreground occluder produced a crossing");
 } catch(const std::exception& e) {std::cerr<<e.what()<<"\n";return 1;}
}
