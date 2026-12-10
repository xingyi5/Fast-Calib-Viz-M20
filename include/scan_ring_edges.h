#ifndef FAST_CALIB_SCAN_RING_EDGES_H
#define FAST_CALIB_SCAN_RING_EDGES_H
#include <sensor_msgs/PointCloud2.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <vector>

namespace fast_calib {
struct ScanRingGap {
    pcl::PointXYZ a,b;
    double angular_step,angular_gap;
};
template<typename T> inline T readField(const unsigned char* p, bool reverse) {
    unsigned char bytes[sizeof(T)];
    for(size_t i=0;i<sizeof(T);++i) bytes[i]=p[reverse ? sizeof(T)-1-i : i];
    T value; std::memcpy(&value,bytes,sizeof(T)); return value;
}
// Airy rotates about native Z. Process EACH frame independently: interleaving
// accumulated scans would turn repeated returns into false discontinuities.
inline bool appendScanRingEdges(const sensor_msgs::PointCloud2& msg,
                                pcl::PointCloud<pcl::PointXYZ>& edges,
                                std::vector<ScanRingGap>* gaps=nullptr) {
    int x=-1,y=-1,z=-1,ring=-1,ring_type=0;
    for(const auto& f:msg.fields) {
        if(f.name=="x" && f.datatype==sensor_msgs::PointField::FLOAT32) x=f.offset;
        if(f.name=="y" && f.datatype==sensor_msgs::PointField::FLOAT32) y=f.offset;
        if(f.name=="z" && f.datatype==sensor_msgs::PointField::FLOAT32) z=f.offset;
        if(f.name=="ring") {ring=f.offset;ring_type=f.datatype;}
    }
    int ring_bytes=ring_type==sensor_msgs::PointField::UINT8 ? 1 :
                   ring_type==sensor_msgs::PointField::UINT16 ? 2 :
                   ring_type==sensor_msgs::PointField::UINT32 ? 4 : 0;
    if(x<0||y<0||z<0||ring<0||!ring_bytes ||
       std::max({x+4,y+4,z+4,ring+ring_bytes})>int(msg.point_step)) return false;
    uint16_t one=1;
    bool little=*reinterpret_cast<unsigned char*>(&one)==1;
    bool reverse=msg.is_bigendian==little;
    struct Sample { pcl::PointXYZ point; double angle; };
    std::map<unsigned,std::vector<Sample>> rings;
    for(uint32_t row=0;row<msg.height;++row) for(uint32_t col=0;col<msg.width;++col) {
        size_t offset=size_t(row)*msg.row_step+size_t(col)*msg.point_step;
        if(offset+msg.point_step>msg.data.size()) return false;
        const unsigned char* p=msg.data.data()+offset;
        float px=readField<float>(p+x,reverse),py=readField<float>(p+y,reverse),pz=readField<float>(p+z,reverse);
        if(!std::isfinite(px)||!std::isfinite(py)||!std::isfinite(pz)||px*px+py*py+pz*pz<0.01) continue;
        unsigned r=ring_bytes==1 ? *(p+ring) : ring_bytes==2 ?
                   readField<uint16_t>(p+ring,reverse) : readField<uint32_t>(p+ring,reverse);
        rings[r].push_back({pcl::PointXYZ(px,py,pz),std::atan2(py,px)});
    }
    for(auto& kv:rings) {
        auto& samples=kv.second;
        std::sort(samples.begin(),samples.end(),[](const Sample& a,const Sample& b){return a.angle<b.angle;});
        // Dual returns at the same azimuth must not alternate between board
        // and background. Keep the nearer return in each angular sample.
        std::vector<Sample> scan;
        for(const auto& s:samples) {
            if(!scan.empty() && s.angle-scan.back().angle<1e-5) {
                if(s.point.getVector3fMap().squaredNorm()<scan.back().point.getVector3fMap().squaredNorm()) scan.back()=s;
            } else scan.push_back(s);
        }
        if(scan.size()<10) continue;
        std::vector<double> steps;
        for(size_t i=1;i<scan.size();++i) {
            double a=scan[i].angle-scan[i-1].angle;
            if(a>1e-5 && a<0.1) steps.push_back(a);
        }
        if(steps.empty()) continue;
        auto mid=steps.begin()+steps.size()/2;
        std::nth_element(steps.begin(),mid,steps.end());
        double step=*mid;
        for(size_t i=0;i<scan.size();++i) {
            const auto& a=scan[i];const auto& b=scan[(i+1)%scan.size()];
            double angle=b.angle-a.angle; if(angle<0) angle+=2*M_PI;
            double gap=(a.point.getVector3fMap()-b.point.getVector3fMap()).norm();
            double radial=std::min(std::hypot(a.point.x,a.point.y),std::hypot(b.point.x,b.point.y));
            if(gap>std::max(0.035,4*radial*step) || angle>4*step) {
                edges.push_back(a.point);edges.push_back(b.point);
                if(gaps) gaps->push_back({a.point,b.point,step,angle});
            }
        }
    }
    return true;
}

// A last board return is outside the aperture. Estimate the actual crossing
// halfway to the adjacent missing/background beam, on the fitted plane.
// Work in the native Airy scan frame (rotation about Z), before plane alignment.
inline pcl::PointCloud<pcl::PointXYZ> projectScanRingGaps(
        const std::vector<ScanRingGap>& gaps,
        const Eigen::Vector3d& normal,double plane_d) {
    pcl::PointCloud<pcl::PointXYZ> boundary;
    auto intersect=[&](const Eigen::Vector3d& ray,Eigen::Vector3d& point) {
        double denominator=normal.dot(ray);
        if(std::abs(denominator)<1e-8) return false;
        double scale=-plane_d/denominator;
        if(!std::isfinite(scale)||scale<=0) return false;
        point=scale*ray;return point.allFinite();
    };
    for(const auto& gap:gaps) for(int end=0;end<2;++end) {
        Eigen::Vector3d a=(end?gap.b:gap.a).getVector3fMap().cast<double>();
        Eigen::Vector3d b=(end?gap.a:gap.b).getVector3fMap().cast<double>();
        if(std::abs(normal.dot(a)+plane_d)>.02) continue;
        Eigen::Vector3d pa,pb;
        if(!intersect(a,pa)||!intersect(b,pb)) continue;
        const bool missing=gap.angular_gap>4*gap.angular_step;
        // Nearby returns both on the board indicate depth noise, not a hole.
        // A return in front of the board indicates an occluder, not free space.
        const bool behind=b.norm()-pb.norm()>.04;
        const bool on_board=std::abs(normal.dot(b)+plane_d)<=.02;
        if(!behind && !(missing&&on_board)) continue;
        if(missing) {
            const double step=(end?-1:1)*gap.angular_step;
            Eigen::Vector3d next=a;
            next.x()=std::cos(step)*a.x()-std::sin(step)*a.y();
            next.y()=std::sin(step)*a.x()+std::cos(step)*a.y();
            if(!intersect(next,pb)) continue;
        }
        // Do not interpolate a wide angular gap or an unrelated distant ray.
        if((pa-pb).norm()>.06) continue;
        Eigen::Vector3d p=(pa+pb)*.5;
        boundary.push_back(pcl::PointXYZ(p.x(),p.y(),p.z()));
    }
    return boundary;
}
} // namespace fast_calib
#endif
