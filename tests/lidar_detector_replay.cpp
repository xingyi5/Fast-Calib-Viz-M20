// Replay a cropped ASCII PCD through the full detector without camera data.
#include "../src/lidar_detect.hpp"
int main(int argc, char** argv) {
    ros::init(argc,argv,"lidar_detector_replay",ros::init_options::AnonymousName);
    if(argc<3) { std::cerr<<"Usage: lidar_detector_replay input.pcd aligned-output.pcd\n"; return 2; }
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    const bool synthetic = std::string(argv[1]) == "--synthetic";
    Eigen::Matrix3d rotation = Eigen::AngleAxisd(0.9, Eigen::Vector3d(1,2,3).normalized()).toRotationMatrix();
    Eigen::Vector3d offset(0.7,-0.2,1.5);
    if (synthetic) {
        for(double x=-.6;x<.6;x+=.006) for(double y=-.5;y<.5;y+=.006) {
            bool hole=false;
            for(double cx:{-.25,.25}) for(double cy:{-.2,.2})
                if(std::hypot(x-cx,y-cy)<.12) hole=true;
            if(hole) continue;
            Eigen::Vector3d p=rotation*Eigen::Vector3d(x,y,0)+offset;
            cloud->push_back(pcl::PointXYZ(p.x(),p.y(),p.z()));
        }
    } else if(pcl::io::loadPCDFile(argv[1],*cloud)<0) return 2;
    Params params{};
    params.x_min=params.y_min=params.z_min=-100;
    params.x_max=params.y_max=params.z_max=100;
    params.circle_radius=.12;params.delta_width_circles=.5;params.delta_height_circles=.4;
    ros::NodeHandle nh;
    LidarDetect detector(nh,params);
    pcl::PointCloud<pcl::PointXYZ>::Ptr centers(new pcl::PointCloud<pcl::PointXYZ>);
    detector.detect_lidar(cloud,centers);
    pcl::io::savePCDFileASCII(argv[2],*detector.getAlignedCloud());
    std::cout<<"Replay centers="<<centers->size()<<"\n";
    for(const auto& p:*centers) std::cout<<p<<"\n";
    if (synthetic) {
        if (centers->size()!=4) return 1;
        for(double x:{-.25,.25}) for(double y:{-.2,.2}) {
            Eigen::Vector3d expected=rotation*Eigen::Vector3d(x,y,0)+offset;
            double best=1;
            for(const auto& p:*centers) best=std::min(best,(p.getVector3fMap().cast<double>()-expected).norm());
            if(best>.01) { std::cerr<<"3D center error "<<best<<" m\n";return 1; }
        }
    }
    // Also exercise safe reuse after an empty crop; stale centers must clear.
    pcl::PointCloud<pcl::PointXYZ>::Ptr empty(new pcl::PointCloud<pcl::PointXYZ>);
    detector.detect_lidar(empty,centers);
    if(!centers->empty() || !detector.getAlignedCloud()->empty()) return 1;
}
