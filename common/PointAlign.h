#ifndef SLAM_LYJ_COMMON_POINTALIGN_H
#define SLAM_LYJ_COMMON_POINTALIGN_H

#include "base/Base.h"
#include <Eigen/Dense>
#include <vector>

namespace COMMON_LYJ
{
    class Cloud;

    struct PointAlignResult;

    struct PointCorrespondence
    {
        Eigen::Vector3d source;
        Eigen::Vector3d target;
        int source_index = -1;
        int target_index = -1;
        double squared_distance = 0.0;
    };

    class PointAlignObserver
    {
    public:
        virtual ~PointAlignObserver() = default;
        virtual void begin(const std::vector<Eigen::Vector3f>& source,
                           const std::vector<Eigen::Vector3f>& target) = 0;
        // Return false to continue solving without further notifications.
        virtual bool iteration(const std::vector<PointCorrespondence>& matches,
                               const PointAlignResult& transform, int iteration,
                               bool solved, double rmse, int used) = 0;
    };

    struct SLAM_LYJ_API PointAlignOptions
    {
        int max_iterations = 30;
        int min_correspondences = 20;
        int sample_step = 1;
        double max_match_distance = 0.0;
        double keep_ratio = 0.5;
        double mad_sigma = 3.0;
        double convergence_translation = 1e-5;
        double convergence_rotation = 1e-6;
        double convergence_scale = 1e-6;
        PointAlignObserver* observer = nullptr;
    };

    struct SLAM_LYJ_API PointCloudCoarseAlignOptions
    {
        int sample_step = 1;
        int max_feature_points = 5000;
        int feature_neighbor_count = 8;
        double feature_match_ratio = 0.85;
        int max_feature_matches = 8000;
        int max_ransac_iterations = 2000;
        int min_inliers = 12;
        double inlier_threshold = 0.0;
        uint32_t random_seed = 0;
        bool mutual_feature_check = true;
        bool refine_with_inliers = true;
    };

    struct SLAM_LYJ_API PointAlignResult
    {
        double scale = 1.0;
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        Eigen::Vector3d t = Eigen::Vector3d::Zero();
        double rmse = 0.0;
        int iterations = 0;
        int correspondences = 0;
        bool converged = false;

        Eigen::Matrix4d matrix() const;
        Eigen::Vector3d transform(const Eigen::Vector3d& point) const;
        Eigen::Vector3f transform(const Eigen::Vector3f& point) const;
    };

    class SLAM_LYJ_API PointAlign
    {
    public:
        static bool alignWithScale(
            const std::vector<Eigen::Vector3f>& source,
            const std::vector<Eigen::Vector3f>& target,
            PointAlignResult& result,
            const PointAlignOptions& options = PointAlignOptions());

        static bool coarseAlign(
            const std::vector<Eigen::Vector3f>& source,
            const std::vector<Eigen::Vector3f>& target,
            PointAlignResult& result,
            const PointCloudCoarseAlignOptions& options = PointCloudCoarseAlignOptions());

        static bool coarseAlignWithScale(
            const std::vector<Eigen::Vector3f>& source,
            const std::vector<Eigen::Vector3f>& target,
            PointAlignResult& result,
            const PointCloudCoarseAlignOptions& options = PointCloudCoarseAlignOptions());

        static bool coarseAlign(
            const Cloud& source,
            const Cloud& target,
            PointAlignResult& result,
            const PointCloudCoarseAlignOptions& options = PointCloudCoarseAlignOptions());

        static bool coarseAlignWithScale(
            const Cloud& source,
            const Cloud& target,
            PointAlignResult& result,
            const PointCloudCoarseAlignOptions& options = PointCloudCoarseAlignOptions());
    };
}

#endif
