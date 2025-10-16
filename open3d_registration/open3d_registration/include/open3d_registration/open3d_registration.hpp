#pragma once

#include <iostream>
#include <tuple>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <open3d/Open3D.h>

namespace pcd_tools
{

open3d::pipelines::registration::RegistrationResult RegistrationFpfh(
    std::shared_ptr<open3d::geometry::PointCloud> source,
    std::shared_ptr<open3d::geometry::PointCloud> target,
    std::shared_ptr<open3d::pipelines::registration::Feature> source_fpfh,
    std::shared_ptr<open3d::pipelines::registration::Feature> target_fpfh,
    float voxel_size,
    open3d::utility::optional<unsigned int> seed_ = 123456,
    bool mutual_filter = true);

open3d::pipelines::registration::RegistrationResult RegistrationIcp(
    std::shared_ptr<open3d::geometry::PointCloud> source,
    std::shared_ptr<open3d::geometry::PointCloud> target,
    float icp_distance_threshold,
    Eigen::Matrix4d init_matrix = Eigen::Matrix4d::Identity(),
    int icp_method = 1, int icp_iteration = 30);

Eigen::Matrix4d RegistrationMultiScaleIcp(
    std::shared_ptr<open3d::geometry::PointCloud> source,
    std::shared_ptr<open3d::geometry::PointCloud> target,
    double voxel_size, int icp_method = 1, std::vector<double> scale = {1.5});

open3d::pipelines::registration::RegistrationResult RegistrationEvaluate(
    const std::shared_ptr<open3d::geometry::PointCloud> src,
    const std::shared_ptr<open3d::geometry::PointCloud> tgt,
    double voxel_size, Eigen::Matrix4d transformation);

class Open3dRegistration
{
public:
    Open3dRegistration();
    Open3dRegistration(const Open3dRegistration &o3d_reg);
    ~Open3dRegistration();

    void ResetParam();

    std::tuple<std::shared_ptr<open3d::geometry::PointCloud>,
               std::shared_ptr<open3d::pipelines::registration::Feature>>
    PreprocessPointCloud(
        std::shared_ptr<open3d::geometry::PointCloud> pcd,
        float voxel_size_ = 2.0,
        bool filter = true,
        open3d::geometry::OrientedBoundingBox cropbox = open3d::geometry::OrientedBoundingBox());

    bool RegistrationPipeline();

    Eigen::Matrix4d GetFinalMatrix();

    void PrintParameters();
    void PrintRegistrationResult(const open3d::pipelines::registration::RegistrationResult &result);

public:
    bool voxel_downsample = true;
    bool use_fpfh = true;
    bool use_icp = true;
    bool statistical_filter_source = true;
    bool statistical_filter_target = true;
    int neighbors = 50;
    double std_ratio = 3.0;

    std::string path_source = "";
    std::string path_target = "";
    float voxel_size = 0.05;

    int icp_iteration = 30;
    int icp_method = 1;

    open3d::utility::optional<unsigned int> seed_ = open3d::utility::nullopt;
    bool mutual_filter = true;

    Eigen::Matrix4d initial_matrix = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d fpfh_matrix = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d icp_matrix = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d final_transformation = Eigen::Matrix4d::Identity();

    std::shared_ptr<open3d::geometry::PointCloud> source, target;
    std::shared_ptr<open3d::geometry::PointCloud> source_ori, target_ori;
    std::shared_ptr<open3d::pipelines::registration::Feature> source_fpfh, target_fpfh;

    std::shared_ptr<open3d::geometry::OrientedBoundingBox> CropBox_source;
    std::shared_ptr<open3d::geometry::OrientedBoundingBox> CropBox_target;

    open3d::pipelines::registration::RegistrationResult regresult;
    double overlap = 0.0;
    double threshold_overlap = 0.8;
};

} // namespace pcd_tools
