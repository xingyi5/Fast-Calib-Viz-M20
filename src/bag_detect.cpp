// Read-only bag evaluation of the same per-frame edges and accumulated-cloud
// detector used by the web UI. Run under a separate ROS master/namespace.
#include "../src/lidar_detect.hpp"
#include "../src/qr_detect.hpp"
#include "scan_ring_edges.h"
#include "auto_board_detector.h"
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <fstream>
#include <iomanip>
#include <chrono>

void saveCloud(const std::string& path,const pcl::PointCloud<pcl::PointXYZ>& cloud) {
    if(!cloud.empty()) pcl::io::savePCDFileBinary(path,cloud);
}

int evaluate(int argc, char** argv) {
    ros::init(argc,argv,"bag_detector_eval",ros::init_options::AnonymousName);
    if(argc<4) {
        std::cerr<<"Usage: bag_detector_eval bag output-prefix frames [max-windows] [--auto]\n";
        return 2;
    }
    ros::NodeHandle nh("/bag_eval");
    Params params=loadParameters(nh);
    int frames=std::stoi(argv[3]);
    const int max_windows=argc>4?std::stoi(argv[4]):1000000;
    if(frames<1) return 2;
    const bool automatic=argc>5 && std::string(argv[5])=="--auto";
    const std::string prefix=argv[2];
    rosbag::Bag bag(argv[1],rosbag::bagmode::Read);
    rosbag::View view(bag,rosbag::TopicQuery({params.lidar_topic,params.camera_topic}));
    std::vector<rosbag::MessageInstance> scans,images;
    for(const auto& msg:view) {
        if(msg.getTopic()==params.lidar_topic) scans.push_back(msg);
        else if(msg.getTopic()==params.camera_topic) images.push_back(msg);
    }
    if(!scans.empty()) frames=std::min(frames,int(scans.size()));
    std::ofstream csv(prefix+".csv");
    csv<<"window,relative_start,relative_end,frames,points,cropped,plane,scan_edges,camera_dt,camera_header_dt,qr_centers,lidar_centers,reason,elapsed_ms";
    for(const auto* type:{"lidar","camera"})
        for(int i=0;i<4;++i) for(const auto* axis:{"x","y","z"}) csv<<","<<type<<i<<"_"<<axis;
    csv<<"\n"<<std::setprecision(10);
    std::cout<<"Bag scans="<<scans.size()<<" images="<<images.size()<<" frames/window="<<frames<<"\n";
    if(scans.empty()||images.empty()) return 1;
    int successful=0,windows=0;
    bool saved_success=false;
    for(size_t start=0;start+frames<=scans.size() && windows<max_windows;start+=frames,++windows) {
        auto tick=std::chrono::steady_clock::now();
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>),
            edges(new pcl::PointCloud<pcl::PointXYZ>),
            lidar(new pcl::PointCloud<pcl::PointXYZ>),qr(new pcl::PointCloud<pcl::PointXYZ>);
        double header_mid=0;
        std::vector<fast_calib::ScanRingGap> gaps;
        for(int i=0;i<frames;++i) {
            auto msg=scans[start+i].instantiate<sensor_msgs::PointCloud2>();
            if(!msg) {std::cerr<<"Expected raw PointCloud2\n";return 1;}
            fast_calib::appendScanRingEdges(*msg,*edges,&gaps);
            pcl::PointCloud<pcl::PointXYZ> frame;
            pcl::fromROSMsg(*msg,frame);
            *cloud+=frame;
            if(i==0||i==frames-1) header_mid+=msg->header.stamp.toSec()*.5;
        }
        double mid=(scans[start].getTime().toSec()+scans[start+frames-1].getTime().toSec())*.5;
        size_t image_index=0;double dt=1e100;
        for(size_t i=0;i<images.size();++i) {
            double candidate=std::abs(images[i].getTime().toSec()-mid);
            if(candidate<dt) {dt=candidate;image_index=i;}
        }
        auto image_msg=images[image_index].instantiate<sensor_msgs::Image>();
        if(!image_msg) {std::cerr<<"Expected raw Image\n";return 1;}
        cv::Mat image=cv_bridge::toCvCopy(image_msg,sensor_msgs::image_encodings::BGR8)->image;
        LidarDetect detector(nh,params);
        fast_calib::AutoBoardResult automatic_result;
        if(automatic) {
            automatic_result=fast_calib::detectBoardAutomatically(nh,params,cloud,edges,&gaps);
            *lidar=*automatic_result.centers;
            std::cout<<"AUTO planes="<<automatic_result.planes_searched<<" patches="<<automatic_result.patches_tested<<" reason="<<automatic_result.reason<<std::endl;
        } else detector.detect_lidar(cloud,lidar,edges,&gaps);
        auto detected_plane=automatic?automatic_result.plane:detector.getPlaneCloud();
        const std::string status=automatic?automatic_result.reason:detector.getDetectionStatus();
        QRDetect qr_detector(nh,params);
        qr_detector.detect_qr(image,qr);
        pcl::PointCloud<pcl::PointXYZ>::Ptr sorted_lidar(new pcl::PointCloud<pcl::PointXYZ>),
            sorted_qr(new pcl::PointCloud<pcl::PointXYZ>);
        if(lidar->size()==4) sortPatternCenters(lidar,sorted_lidar,"lidar",params.lidar_to_cam_axes);
        if(qr->size()==4) sortPatternCenters(qr,sorted_qr,"camera");
        if(lidar->size()==4&&qr->size()==4) ++successful;
        double elapsed=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-tick).count();
        csv<<windows<<","<<scans[start].getTime().toSec()-scans.front().getTime().toSec()
           <<","<<scans[start+frames-1].getTime().toSec()-scans.front().getTime().toSec()
           <<","<<frames<<","<<cloud->size()<<","<<(automatic?detected_plane->size():detector.getFilteredCloud()->size())
           <<","<<detected_plane->size()<<","<<edges->size()<<","<<dt
           <<","<<image_msg->header.stamp.toSec()-header_mid<<","<<qr->size()<<","<<lidar->size()
           <<",\""<<status<<"\","<<elapsed;
        for(const auto& centers:{sorted_lidar,sorted_qr}) for(int i=0;i<4;++i) {
            if(centers->size()==4) {const auto& p=centers->at(i);csv<<","<<p.x<<","<<p.y<<","<<p.z;}
            else csv<<",nan,nan,nan";
        }
        csv<<"\n";csv.flush();
        if(windows==0 || (!saved_success&&lidar->size()==4)) {
            const std::string save_prefix=prefix+(windows==0?"":"_first_success");
            saveCloud(save_prefix+"_filtered.pcd",*detector.getFilteredCloud());
            saveCloud(save_prefix+"_aligned.pcd",*detector.getAlignedCloud());
            saveCloud(save_prefix+"_plane.pcd",*detected_plane);
            saveCloud(save_prefix+"_scan_edges.pcd",*edges);
            cv::imwrite(save_prefix+"_camera.jpg",qr_detector.imageCopy_);
            if(!lidar->empty()) saveCloud(save_prefix+"_centers.pcd",*lidar);
            if(lidar->size()==4) saved_success=true;
        }
        std::cout<<"EVAL window="<<windows<<" lidar="<<lidar->size()<<" camera="<<qr->size()
                 <<" reason="<<status<<" ms="<<elapsed<<std::endl;
    }
    std::cout<<"EVAL SUMMARY "<<successful<<"/"<<windows<<" joint detections; "
             <<scans.size()%frames<<" trailing frames not evaluated\n";
    return 0;
}

int main(int argc,char** argv) {
    try {return evaluate(argc,argv);}
    catch(const std::exception& error) {std::cerr<<"Bag detection failed: "<<error.what()<<std::endl;return 2;}
}
