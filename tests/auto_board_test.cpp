#include "auto_board_detector.h"
#include <stdexcept>
int main(int argc,char** argv) {
    ros::init(argc,argv,"auto_board_test",ros::init_options::AnonymousName);
    ros::NodeHandle nh;
    Params params{};params.circle_radius=.12;params.delta_width_circles=.5;params.delta_height_circles=.4;
    // The board is deliberately outside every legacy crop coordinate.
    params.x_min=params.y_min=params.z_min=-.1;
    params.x_max=params.y_max=params.z_max=.1;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    Eigen::Matrix3d rotation=Eigen::AngleAxisd(.3,Eigen::Vector3d(1,2,0).normalized()).toRotationMatrix();
    Eigen::Vector3d offset(3,-4,6);
    for(double x=-.65;x<.65;x+=.008) for(double y=-.55;y<.55;y+=.008) {
        bool hole=false;
        for(double cx:{-.25,.25}) for(double cy:{-.2,.2}) if(std::hypot(x-cx,y-cy)<.12) hole=true;
        if(hole) continue;
        Eigen::Vector3d p=rotation*Eigen::Vector3d(x,y,0)+offset;
        cloud->push_back(pcl::PointXYZ(p.x(),p.y(),p.z()));
    }
    for(double x=-5;x<5;x+=.07) for(double y=-5;y<5;y+=.07)
        cloud->push_back(pcl::PointXYZ(x,y,-1));
    auto result=fast_calib::detectBoardAutomatically(nh,params,cloud);
    if(result.centers->size()!=4) throw std::runtime_error(result.reason);
    for(double x:{-.25,.25}) for(double y:{-.2,.2}) {
        Eigen::Vector3d expected=rotation*Eigen::Vector3d(x,y,0)+offset;
        double error=1;
        for(const auto& p:*result.centers) error=std::min(error,(p.getVector3fMap().cast<double>()-expected).norm());
        if(error>.015) throw std::runtime_error("wrong automatic board centers");
    }
    cloud->clear();
    if(!fast_calib::detectBoardAutomatically(nh,params,cloud).centers->empty()) return 1;
    std::cout<<"Automatic board outside crop, dominant ground, and empty input passed\n";
}
