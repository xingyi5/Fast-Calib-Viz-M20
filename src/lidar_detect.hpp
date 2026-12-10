/* 
Developer: Chunran Zheng <zhengcr@connect.hku.hk>

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef LIDAR_DETECT_HPP
#define LIDAR_DETECT_HPP
#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/PointStamped.h>
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <pcl/filters/voxel_grid.h>
#include <cfloat>
#include <algorithm>
#include <cstdint>
#include <queue>
#include <vector>
#include "common_lib.h"
#include "hole_detector.h"
#include "scan_ring_edges.h"

class LidarDetect
{
private:
    double x_min_, x_max_, y_min_, y_max_, z_min_, z_max_;
    double circle_radius_, circle_width_, circle_height_;
    std::string detection_status_;

    // 存储中间结果的点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr plane_cloud_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr aligned_cloud_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr edge_cloud_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr center_z0_cloud_;

public:
    ros::Publisher filtered_pub_;
    ros::Publisher plane_pub_;
    ros::Publisher aligned_pub_;
    ros::Publisher edge_pub_;
    ros::Publisher center_z0_pub_;
    ros::Publisher center_pub_;

    LidarDetect(ros::NodeHandle &nh, Params &params)
        : filtered_cloud_(new pcl::PointCloud<pcl::PointXYZ>),
          plane_cloud_(new pcl::PointCloud<pcl::PointXYZ>),
          aligned_cloud_(new pcl::PointCloud<pcl::PointXYZ>),
          edge_cloud_(new pcl::PointCloud<pcl::PointXYZ>),
          center_z0_cloud_(new pcl::PointCloud<pcl::PointXYZ>)
    {
        x_min_ = params.x_min;
        x_max_ = params.x_max;
        y_min_ = params.y_min;
        y_max_ = params.y_max;
        z_min_ = params.z_min;
        z_max_ = params.z_max;
        circle_radius_ = params.circle_radius;
        circle_width_ = params.delta_width_circles;
        circle_height_ = params.delta_height_circles;

        filtered_pub_ = nh.advertise<sensor_msgs::PointCloud2>("filtered_cloud", 1);
        plane_pub_ = nh.advertise<sensor_msgs::PointCloud2>("plane_cloud", 1);
        aligned_pub_ = nh.advertise<sensor_msgs::PointCloud2>("aligned_cloud", 1);
        edge_pub_ = nh.advertise<sensor_msgs::PointCloud2>("edge_cloud", 1);
        center_z0_pub_ = nh.advertise<sensor_msgs::PointCloud2>("center_z0_cloud", 10);
        center_pub_ = nh.advertise<sensor_msgs::PointCloud2>("center_cloud", 10);
    }

    void detect_lidar(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, pcl::PointCloud<pcl::PointXYZ>::Ptr center_cloud,
                      pcl::PointCloud<pcl::PointXYZ>::ConstPtr scan_edges = {},
                      const std::vector<fast_calib::ScanRingGap>* scan_gaps=nullptr,
                      pcl::PointCloud<pcl::PointXYZ>::ConstPtr background_cloud = {})
    {
        // The detector may be reused: never retain points from an older scene.
        filtered_cloud_->clear(); plane_cloud_->clear(); aligned_cloud_->clear();
        edge_cloud_->clear(); center_z0_cloud_->clear(); center_cloud->clear();
        detection_status_ = "too few cropped points; check the distance filter";
        // 1. X、Y、Z方向滤波
        filtered_cloud_->reserve(cloud->size());

        pcl::PassThrough<pcl::PointXYZ> pass_x;
        pass_x.setInputCloud(cloud);
        pass_x.setFilterFieldName("x");
        pass_x.setFilterLimits(x_min_, x_max_);  // 设置X轴范围
        pass_x.filter(*filtered_cloud_);
    
        pcl::PassThrough<pcl::PointXYZ> pass_y;
        pass_y.setInputCloud(filtered_cloud_);
        pass_y.setFilterFieldName("y");
        pass_y.setFilterLimits(y_min_, y_max_);  // 设置Y轴范围
        pass_y.filter(*filtered_cloud_);
    
        pcl::PassThrough<pcl::PointXYZ> pass_z;
        pass_z.setInputCloud(filtered_cloud_);
        pass_z.setFilterFieldName("z");
        pass_z.setFilterLimits(z_min_, z_max_);  // 设置Z轴范围
        pass_z.filter(*filtered_cloud_);
    
        ROS_INFO("Filtered cloud size: %ld", filtered_cloud_->size());
        
        // Preserve sparse hole-rim samples after multi-frame accumulation.
        ROS_INFO("LiDAR detection voxel downsampling disabled; retaining %ld points",
                 filtered_cloud_->size());

        if (filtered_cloud_->size() < 50) {
            ROS_WARN("[holes] Too few cropped points (%zu); check the distance filter.", filtered_cloud_->size());
            return;
        }
        // 2. 平面分割
        detection_status_ = "no supported board plane";
        plane_cloud_->reserve(filtered_cloud_->size());

        pcl::ModelCoefficients::Ptr plane_coefficients(new pcl::ModelCoefficients);
        pcl::PointIndices::Ptr plane_inliers(new pcl::PointIndices);
        pcl::SACSegmentation<pcl::PointXYZ> plane_segmentation;
        plane_segmentation.setModelType(pcl::SACMODEL_PLANE);
        plane_segmentation.setMethodType(pcl::SAC_RANSAC);
        plane_segmentation.setDistanceThreshold(0.01);  // 平面分割阈值
        plane_segmentation.setInputCloud(filtered_cloud_);
        plane_segmentation.segment(*plane_inliers, *plane_coefficients);
    
        pcl::ExtractIndices<pcl::PointXYZ> extract;
        extract.setInputCloud(filtered_cloud_);
        extract.setIndices(plane_inliers);
        extract.filter(*plane_cloud_);
        ROS_INFO("Plane cloud size: %ld", plane_cloud_->size());
    
        if (plane_coefficients->values.size() < 4 || plane_cloud_->size() < 50) {
            ROS_WARN("[holes] No supported board plane found.");
            return;
        }
        // 3. 平面点云对齐   
        aligned_cloud_->reserve(plane_cloud_->size());

        Eigen::Vector3d normal(plane_coefficients->values[0],
            plane_coefficients->values[1],
            plane_coefficients->values[2]);
        if (!normal.allFinite() || normal.norm() < 1e-8) return;
        normal.normalize();
        Eigen::Matrix3d R = Eigen::Quaterniond::FromTwoVectors(
            normal, Eigen::Vector3d::UnitZ()).toRotationMatrix();

        // 应用旋转矩阵，将平面对齐到 Z=0 平面
        double average_z = 0.0;
        int cnt = 0;
        for (const auto& pt : *plane_cloud_) {
            Eigen::Vector3d point(pt.x, pt.y, pt.z);
            Eigen::Vector3d aligned_point = R * point;
            aligned_cloud_->push_back(pcl::PointXYZ(aligned_point.x(), aligned_point.y(), 0.0));
            average_z += aligned_point.z();
            cnt++;
        }
        average_z /= cnt;

        std::vector<Eigen::Vector2d> points;
        points.reserve(aligned_cloud_->size());
        for (const auto& p : *aligned_cloud_) points.emplace_back(p.x, p.y);
        std::vector<Eigen::Vector2d> plane_edges;
        pcl::PointCloud<pcl::PointXYZ>::Ptr corrected_edges(new pcl::PointCloud<pcl::PointXYZ>);
        if(scan_gaps && !scan_gaps->empty()) {
            *corrected_edges=fast_calib::projectScanRingGaps(*scan_gaps,normal,-average_z);
            scan_edges=corrected_edges;
        }
        if(scan_edges) for(const auto& p:*scan_edges) {
            if(p.x<x_min_||p.x>x_max_||p.y<y_min_||p.y>y_max_||p.z<z_min_||p.z>z_max_) continue;
            Eigen::Vector3d q=R*Eigen::Vector3d(p.x,p.y,p.z);
            if(q.allFinite() && std::abs(q.z()-average_z)<.02) plane_edges.emplace_back(q.x(),q.y());
        }
        ROS_INFO("[holes] %zu scan-line discontinuity points on the board plane",plane_edges.size());
        std::vector<Eigen::Vector2d> background_rays;
        for(const auto& p:*(background_cloud ? background_cloud : cloud)) {
            Eigen::Vector3d ray(p.x,p.y,p.z);
            double denominator=normal.dot(ray);
            if(!ray.allFinite()||std::abs(denominator)<1e-8) continue;
            double scale=average_z/denominator;
            if(scale<=0||scale>=1||(1-scale)*ray.norm()<.04) continue;
            Eigen::Vector3d hit=scale*ray;
            if(hit.x()<x_min_||hit.x()>x_max_||hit.y()<y_min_||hit.y()>y_max_||hit.z()<z_min_||hit.z()>z_max_) continue;
            Eigen::Vector3d q=R*hit;background_rays.emplace_back(q.x(),q.y());
        }
        ROS_INFO("[holes] %zu background rays intersect the distance-filter region",background_rays.size());
        auto result = fast_calib::detectHoles(points, circle_radius_, circle_width_, circle_height_,plane_edges,background_rays);
        detection_status_ = result.reason + " (supported hole candidates: " +
                            std::to_string(result.candidates) + ")";
        ROS_INFO("[holes] %d supported candidates; selected %zu; best layout error %.4f m (%s)",
                 result.candidates, result.holes.size(), result.layout_error, result.reason.c_str());
        const Eigen::Matrix3d R_inv = R.transpose();
        for (const auto& hole : result.holes) {
            center_z0_cloud_->push_back(pcl::PointXYZ(hole.center.x(), hole.center.y(), 0));
            Eigen::Vector3d p = R_inv * Eigen::Vector3d(hole.center.x(), hole.center.y(), average_z);
            center_cloud->push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
            for (const auto& rim : hole.rim)
                edge_cloud_->push_back(pcl::PointXYZ(rim.x(), rim.y(), 0));
            ROS_INFO("[holes] center=(%.4f, %.4f), effective radius=%.4f m, radial RMSE=%.4f m, coverage=%d/24 sectors, source=%s",
                     hole.center.x(), hole.center.y(), hole.fitted_radius, hole.residual, hole.sectors,
                     hole.from_background ? "background ray aperture" :
                         hole.from_scan ? "scan ring discontinuities" : "occupancy grid");
        }
    }

public:
    const std::string& getDetectionStatus() const { return detection_status_; }
    // 获取中间结果的点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr getFilteredCloud() const { return filtered_cloud_; }
    pcl::PointCloud<pcl::PointXYZ>::Ptr getPlaneCloud() const { return plane_cloud_; }
    pcl::PointCloud<pcl::PointXYZ>::Ptr getAlignedCloud() const { return aligned_cloud_; }
    pcl::PointCloud<pcl::PointXYZ>::Ptr getEdgeCloud() const { return edge_cloud_; }
    pcl::PointCloud<pcl::PointXYZ>::Ptr getCenterZ0Cloud() const { return center_z0_cloud_; }
};

typedef std::shared_ptr<LidarDetect> LidarDetectPtr;

#endif
