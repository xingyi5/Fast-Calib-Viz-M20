#ifndef FAST_CALIB_AUTO_BOARD_DETECTOR_H
#define FAST_CALIB_AUTO_BOARD_DETECTOR_H

#include "../src/lidar_detect.hpp"
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/extract_clusters.h>

namespace fast_calib {
struct AutoBoardResult {
    pcl::PointCloud<pcl::PointXYZ>::Ptr centers{new pcl::PointCloud<pcl::PointXYZ>};
    pcl::PointCloud<pcl::PointXYZ>::Ptr plane{new pcl::PointCloud<pcl::PointXYZ>};
    int planes_searched=0, patches_tested=0;
    std::string reason="no supported four-hole board";
};

// Automatic spatial search. XYZ limits in Params are deliberately ignored.
// Voxelization is used only for finding plane/patch hypotheses; aperture fitting
// uses original-resolution returns, including original rays behind the board.
inline AutoBoardResult detectBoardAutomatically(
        ros::NodeHandle& nh,const Params& geometry,
        pcl::PointCloud<pcl::PointXYZ>::ConstPtr cloud,
        pcl::PointCloud<pcl::PointXYZ>::ConstPtr edges={},
        const std::vector<ScanRingGap>* gaps=nullptr) {
    AutoBoardResult result;
    pcl::PointCloud<pcl::PointXYZ>::Ptr finite(new pcl::PointCloud<pcl::PointXYZ>);
    for(const auto& p:*cloud) if(pcl::isFinite(p) && p.getVector3fMap().squaredNorm()>.04)
        finite->push_back(p);
    if(finite->size()<100) {result.reason="too few finite points";return result;}
    pcl::PointCloud<pcl::PointXYZ>::Ptr remaining(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(finite);voxel.setLeafSize(.025,.025,.025);voxel.filter(*remaining);
    bool ambiguous=false;
    for(int attempt=0;attempt<12 && remaining->size()>=100;++attempt) {
        pcl::SACSegmentation<pcl::PointXYZ> segment;
        segment.setModelType(pcl::SACMODEL_PLANE);segment.setMethodType(pcl::SAC_RANSAC);
        segment.setDistanceThreshold(.015);segment.setMaxIterations(500);segment.setOptimizeCoefficients(true);
        segment.setInputCloud(remaining);
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::ModelCoefficients coefficients;segment.segment(*inliers,coefficients);
        if(inliers->indices.size()<80||coefficients.values.size()!=4) break;
        ++result.planes_searched;
        pcl::PointCloud<pcl::PointXYZ>::Ptr plane(new pcl::PointCloud<pcl::PointXYZ>),rest(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::ExtractIndices<pcl::PointXYZ> extract;
        extract.setInputCloud(remaining);extract.setIndices(inliers);extract.filter(*plane);
        extract.setNegative(true);extract.filter(*rest);remaining=rest;
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(plane);
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> cluster;
        cluster.setInputCloud(plane);cluster.setSearchMethod(tree);cluster.setClusterTolerance(.10);
        cluster.setMinClusterSize(40);cluster.setMaxClusterSize(plane->size());
        std::vector<pcl::PointIndices> components;cluster.extract(components);
        Eigen::Vector3d n(coefficients.values[0],coefficients.values[1],coefficients.values[2]);
        double norm=n.norm();if(norm<1e-8) continue;
        n/=norm;double d=coefficients.values[3]/norm;
        Eigen::Matrix3d rotation=Eigen::Quaterniond::FromTwoVectors(n,Eigen::Vector3d::UnitZ()).toRotationMatrix();
        for(const auto& component:components) {
            Eigen::Vector3d lo=Eigen::Vector3d::Constant(1e10),hi=-lo;
            std::vector<Eigen::Vector2d> projected;
            for(int i:component.indices) {
                Eigen::Vector3d p=plane->at(i).getVector3fMap().cast<double>();
                lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);
                projected.push_back((rotation*p).head<2>());
            }
            Eigen::Vector2d mean=Eigen::Vector2d::Zero();for(const auto& p:projected) mean+=p;
            mean/=projected.size();Eigen::Matrix2d covariance=Eigen::Matrix2d::Zero();
            for(const auto& p:projected) covariance+=(p-mean)*(p-mean).transpose();
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(covariance);
            Eigen::Vector2d lower=Eigen::Vector2d::Constant(1e10),upper=-lower;
            for(const auto& p:projected) {
                Eigen::Vector2d q=eig.eigenvectors().transpose()*(p-mean);
                lower=lower.cwiseMin(q);upper=upper.cwiseMax(q);
            }
            Eigen::Vector2d extent=upper-lower;
            double minimum=std::min(geometry.delta_width_circles,geometry.delta_height_circles)+2*geometry.circle_radius;
            double maximum=4*(std::max(geometry.delta_width_circles,geometry.delta_height_circles)+2*geometry.circle_radius);
            if(extent.minCoeff()<minimum*.8 || extent.maxCoeff()>maximum) continue;
            ++result.patches_tested;
            lo.array()-=.04;hi.array()+=.04;
            pcl::PointCloud<pcl::PointXYZ>::Ptr original_patch(new pcl::PointCloud<pcl::PointXYZ>);
            for(const auto& p:*finite) {
                Eigen::Vector3d q=p.getVector3fMap().cast<double>();
                if((q.array()<lo.array()).any()||(q.array()>hi.array()).any()||std::abs(n.dot(q)+d)>.02) continue;
                original_patch->push_back(p);
            }
            Params params=geometry;
            params.x_min=lo.x();params.x_max=hi.x();params.y_min=lo.y();params.y_max=hi.y();
            params.z_min=lo.z();params.z_max=hi.z();
            LidarDetect detector(nh,params);
            pcl::PointCloud<pcl::PointXYZ>::Ptr centers(new pcl::PointCloud<pcl::PointXYZ>);
            detector.detect_lidar(original_patch,centers,edges,gaps,finite);
            if(centers->size()!=4) continue;
            if(result.centers->size()==4) {
                Eigen::Vector4f a,b;pcl::compute3DCentroid(*centers,a);pcl::compute3DCentroid(*result.centers,b);
                if((a-b).head<3>().norm()>.10) {ambiguous=true;continue;}
                if(result.plane->size()>=detector.getPlaneCloud()->size()) continue;
            }
            *result.centers=*centers;*result.plane=*detector.getPlaneCloud();
        }
    }
    if(ambiguous) {result.centers->clear();result.plane->clear();result.reason="multiple distinct four-hole boards";}
    else if(result.centers->size()==4) result.reason="ok";
    return result;
}
}
#endif
