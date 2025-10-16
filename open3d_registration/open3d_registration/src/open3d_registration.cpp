#include "open3d_registration/open3d_registration.hpp"

#include <chrono>
#include <thread>

namespace pcd_tools
{

open3d::pipelines::registration::RegistrationResult RegistrationFpfh(
    std::shared_ptr<open3d::geometry::PointCloud> source,
    std::shared_ptr<open3d::geometry::PointCloud> target,
    std::shared_ptr<open3d::pipelines::registration::Feature> source_fpfh,
    std::shared_ptr<open3d::pipelines::registration::Feature> target_fpfh,
    float voxel_size,
    open3d::utility::optional<unsigned int> seed_,
    bool mutual_filter)
{
    const float distance_threshold = 1.5f * voxel_size;

    std::vector<std::reference_wrapper<
        const open3d::pipelines::registration::CorrespondenceChecker>> checkers;
    auto checker_edge =
        open3d::pipelines::registration::CorrespondenceCheckerBasedOnEdgeLength(0.9);
    auto checker_dist =
        open3d::pipelines::registration::CorrespondenceCheckerBasedOnDistance(distance_threshold);
    checkers.push_back(checker_edge);
    checkers.push_back(checker_dist);

    return open3d::pipelines::registration::RegistrationRANSACBasedOnFeatureMatching(
        *source, *target, *source_fpfh, *target_fpfh, mutual_filter, distance_threshold,
        open3d::pipelines::registration::TransformationEstimationPointToPoint(false),
        4, checkers,
        open3d::pipelines::registration::RANSACConvergenceCriteria(1000000, 0.999));
}

open3d::pipelines::registration::RegistrationResult RegistrationIcp(
    std::shared_ptr<open3d::geometry::PointCloud> source,
    std::shared_ptr<open3d::geometry::PointCloud> target,
    float icp_distance_threshold, Eigen::Matrix4d init_matrix, int icp_method, int icp_iteration)
{
    auto source_transformed = std::make_shared<open3d::geometry::PointCloud>(*source);
    source_transformed->Transform(init_matrix);

    auto criteria = open3d::pipelines::registration::ICPConvergenceCriteria(1e-6, 1e-6, icp_iteration);

    if (icp_method == 0) {
        return open3d::pipelines::registration::RegistrationICP(
            *source_transformed, *target, icp_distance_threshold, Eigen::Matrix4d::Identity(),
            open3d::pipelines::registration::TransformationEstimationPointToPoint(), criteria);
    } else if (icp_method == 1) {
        return open3d::pipelines::registration::RegistrationICP(
            *source_transformed, *target, icp_distance_threshold, Eigen::Matrix4d::Identity(),
            open3d::pipelines::registration::TransformationEstimationPointToPlane(), criteria);
    } else {
        return open3d::pipelines::registration::RegistrationGeneralizedICP(
            *source_transformed, *target, icp_distance_threshold, Eigen::Matrix4d::Identity(),
            open3d::pipelines::registration::TransformationEstimationForGeneralizedICP(), criteria);
    }
}

Eigen::Matrix4d RegistrationMultiScaleIcp(std::shared_ptr<open3d::geometry::PointCloud> source,
                                          std::shared_ptr<open3d::geometry::PointCloud> target,
                                          double voxel_size, int icp_method, std::vector<double> scale)
{
    struct PcdPair {
        std::shared_ptr<open3d::geometry::PointCloud> pcd_src;
        std::shared_ptr<open3d::geometry::PointCloud> pcd_tgt;
        double voxel_size_{};
        double icp_threshold_{};
    };

    std::vector<PcdPair> vec_pcd_pair;
    for (double s : scale) {
        PcdPair pair{};
        pair.voxel_size_ = voxel_size * s;
        pair.icp_threshold_ = pair.voxel_size_ * 1.5;
        vec_pcd_pair.push_back(pair);
    }

    const int num_pair = static_cast<int>(vec_pcd_pair.size());
    auto pcd_preprocess = [&](int i) {
        double v = vec_pcd_pair[i].voxel_size_;
        auto src = source->VoxelDownSample(v);
        auto tgt = target->VoxelDownSample(v);
        tgt->EstimateNormals(open3d::geometry::KDTreeSearchParamHybrid(v * 2, 30));
        vec_pcd_pair[i].pcd_src = src;
        vec_pcd_pair[i].pcd_tgt = tgt;
    };

    std::vector<std::thread> threads;
    threads.reserve(num_pair);
    for (int i = 0; i < num_pair; ++i) threads.emplace_back(pcd_preprocess, i);
    for (auto &t : threads) t.join();

    Eigen::Matrix4d matrix_icp = Eigen::Matrix4d::Identity();
    for (int i = 0; i < num_pair; ++i) {
        auto &pair = vec_pcd_pair[num_pair - 1 - i];
        auto rr = RegistrationIcp(pair.pcd_src, pair.pcd_tgt,
                                  pair.icp_threshold_, matrix_icp, icp_method, 30);
        matrix_icp = rr.transformation_ * matrix_icp;
    }
    return matrix_icp;
}

open3d::pipelines::registration::RegistrationResult RegistrationEvaluate(
    const std::shared_ptr<open3d::geometry::PointCloud> src,
    const std::shared_ptr<open3d::geometry::PointCloud> tgt,
    double voxel_size, Eigen::Matrix4d transformation)
{
    auto src_down = src->VoxelDownSample(voxel_size);
    auto tgt_down = tgt->VoxelDownSample(voxel_size);
    return open3d::pipelines::registration::EvaluateRegistration(
        *src_down, *tgt_down, voxel_size * 1.5, transformation);
}

Open3dRegistration::Open3dRegistration() { ResetParam(); }

Open3dRegistration::Open3dRegistration(const Open3dRegistration &o3d_reg)
{
    ResetParam();
    this->neighbors = o3d_reg.neighbors;
    this->std_ratio = o3d_reg.std_ratio;          // fixed
    this->voxel_size = o3d_reg.voxel_size;
    this->icp_method = o3d_reg.icp_method;
    this->seed_ = o3d_reg.seed_;
    this->threshold_overlap = o3d_reg.threshold_overlap;
    this->mutual_filter = o3d_reg.mutual_filter;

    this->path_source = o3d_reg.path_source;
    this->path_target = o3d_reg.path_target;
    this->statistical_filter_source = o3d_reg.statistical_filter_source;
    this->statistical_filter_target = o3d_reg.statistical_filter_target;
    this->use_fpfh = o3d_reg.use_fpfh;

    if (o3d_reg.source_ori)   this->source_ori = std::make_shared<open3d::geometry::PointCloud>(*o3d_reg.source_ori);
    if (o3d_reg.target_ori)   this->target_ori = std::make_shared<open3d::geometry::PointCloud>(*o3d_reg.target_ori);
    if (o3d_reg.source_fpfh)  this->source_fpfh = std::make_shared<open3d::pipelines::registration::Feature>(*o3d_reg.source_fpfh);
    if (o3d_reg.target_fpfh)  this->target_fpfh = std::make_shared<open3d::pipelines::registration::Feature>(*o3d_reg.target_fpfh); // fixed
    if (o3d_reg.CropBox_source) this->CropBox_source = std::make_shared<open3d::geometry::OrientedBoundingBox>(*o3d_reg.CropBox_source);
    if (o3d_reg.CropBox_target) this->CropBox_target = std::make_shared<open3d::geometry::OrientedBoundingBox>(*o3d_reg.CropBox_target);

    this->overlap = o3d_reg.overlap;
    this->initial_matrix = o3d_reg.initial_matrix;
    this->fpfh_matrix = o3d_reg.fpfh_matrix;
    this->icp_matrix = o3d_reg.icp_matrix;
    this->final_transformation = o3d_reg.final_transformation;
    this->regresult = o3d_reg.regresult;
}

Open3dRegistration::~Open3dRegistration() = default;

void Open3dRegistration::ResetParam()
{
    voxel_downsample = true;
    use_fpfh = true;
    use_icp = true;
    statistical_filter_source = true;
    statistical_filter_target = true;
    neighbors = 50;
    std_ratio = 3.0;
    path_source.clear();
    path_target.clear();
    voxel_size = 0.05f;
    icp_iteration = 30;
    icp_method = 1;

    seed_ = open3d::utility::nullopt;
    mutual_filter = true;

    initial_matrix = Eigen::Matrix4d::Identity();
    fpfh_matrix = Eigen::Matrix4d::Identity();
    icp_matrix = Eigen::Matrix4d::Identity();
    final_transformation = Eigen::Matrix4d::Identity();

    source = std::make_shared<open3d::geometry::PointCloud>();
    target = std::make_shared<open3d::geometry::PointCloud>();
    source_ori = std::make_shared<open3d::geometry::PointCloud>();
    target_ori = std::make_shared<open3d::geometry::PointCloud>();

    source_fpfh.reset();
    target_fpfh.reset();

    CropBox_source = std::make_shared<open3d::geometry::OrientedBoundingBox>();
    CropBox_target = std::make_shared<open3d::geometry::OrientedBoundingBox>();

    regresult = open3d::pipelines::registration::RegistrationResult();
    overlap = 0.0;
    threshold_overlap = 0.8;
}

std::tuple<std::shared_ptr<open3d::geometry::PointCloud>,
           std::shared_ptr<open3d::pipelines::registration::Feature>>
Open3dRegistration::PreprocessPointCloud(std::shared_ptr<open3d::geometry::PointCloud> pcd,
                                         float voxel_size,
                                         bool filter,
                                         open3d::geometry::OrientedBoundingBox cropbox)
{
    if (!pcd || pcd->IsEmpty()) {
        std::cerr << "no data in pcd" << std::endl;
        return std::make_tuple(pcd, std::make_shared<open3d::pipelines::registration::Feature>());
    }

    *pcd = pcd->RemoveNonFinitePoints(true, true);

    if (cropbox.extent_[0] > 0) {
        pcd = pcd->Crop(cropbox);
    }

    if (filter) {
        auto res = pcd->RemoveStatisticalOutliers(neighbors, std_ratio, false);
        pcd = std::get<0>(res);
    }

    if (voxel_downsample) {
        pcd = pcd->VoxelDownSample(voxel_size);
    }

    pcd->EstimateNormals(open3d::geometry::KDTreeSearchParamHybrid(voxel_size * 2, 30));
    pcd->OrientNormalsToAlignWithDirection();

    auto pcd_fpfh = open3d::pipelines::registration::ComputeFPFHFeature(
        *pcd, open3d::geometry::KDTreeSearchParamHybrid(voxel_size * 5, 100));

    return std::make_tuple(pcd, pcd_fpfh);
}

bool Open3dRegistration::RegistrationPipeline()
{
    if (!source_ori || source_ori->IsEmpty() || !target_ori || target_ori->IsEmpty()) {
        std::cerr << "no data in pcd need to be registration" << std::endl;
        return false;
    }
    source = std::make_shared<open3d::geometry::PointCloud>(*source_ori);
    target = std::make_shared<open3d::geometry::PointCloud>(*target_ori);

    source->Transform(initial_matrix);

    if (use_fpfh) {
        std::tie(source, source_fpfh) = PreprocessPointCloud(source, voxel_size, statistical_filter_source, *CropBox_source);
        std::tie(target, target_fpfh) = PreprocessPointCloud(target, voxel_size, statistical_filter_target, *CropBox_target);

        auto registration_result = pcd_tools::RegistrationFpfh(source, target, source_fpfh, target_fpfh, voxel_size, seed_, true);
        fpfh_matrix = registration_result.transformation_;
    } else {
        fpfh_matrix.setIdentity();
    }

    if (use_icp) {
        source->Transform(fpfh_matrix);
        icp_matrix = pcd_tools::RegistrationMultiScaleIcp(source, target, voxel_size, icp_method);
        final_transformation = icp_matrix * fpfh_matrix * initial_matrix;
    } else {
        final_transformation = fpfh_matrix * initial_matrix;
    }

    regresult = RegistrationEvaluate(source_ori, target_ori, voxel_size, final_transformation);
    overlap = regresult.fitness_;
    return true;
}

Eigen::Matrix4d Open3dRegistration::GetFinalMatrix()
{
    return (icp_matrix * fpfh_matrix * initial_matrix);
}

void Open3dRegistration::PrintParameters()
{
    std::cout << "voxel_downsample: " << voxel_downsample << "\n"
              << "use_fpfh: " << use_fpfh << ", use_icp: " << use_icp << "\n"
              << "neighbors: " << neighbors << ", std_ratio: " << std_ratio << "\n"
              << "voxel_size: " << voxel_size << ", icp_method: " << icp_method
              << ", icp_iteration: " << icp_iteration << "\n";
}

void Open3dRegistration::PrintRegistrationResult(
    const open3d::pipelines::registration::RegistrationResult &result)
{
    std::cout << "matrix:\n" << result.transformation_ << std::endl;
    std::cout << "inlier(correspondence_set size): " << result.correspondence_set_.size() << std::endl;
    std::cout << "fitness_: " << result.fitness_ << ", inlier_rmse: " << result.inlier_rmse_ << std::endl;
}

} // namespace pcd_tools
