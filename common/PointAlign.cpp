#include "PointAlign.h"

#include "Cloud.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>
#include <opencv2/core.hpp>
#include <opencv2/flann.hpp>

namespace COMMON_LYJ
{
    namespace
    {
        struct CoarseFeature
        {
            int original_index = -1;
            Eigen::Vector3f point = Eigen::Vector3f::Zero();
            std::vector<float> descriptor;
            double local_scale = 0.0;
        };

        struct CoarseFeatureMatch
        {
            int source_feature = -1;
            int target_feature = -1;
            float descriptor_distance = 0.0f;
        };

        bool isFinitePoint(const Eigen::Vector3f& point)
        {
            return point.allFinite();
        }

        bool estimateSimilarity(
            const std::vector<Eigen::Vector3d>& source,
            const std::vector<Eigen::Vector3d>& target,
            double& scale,
            Eigen::Matrix3d& R,
            Eigen::Vector3d& t)
        {
            const int count = static_cast<int>(source.size());
            if (count < 3 || target.size() != source.size()) {
                return false;
            }

            Eigen::Vector3d mean_source = Eigen::Vector3d::Zero();
            Eigen::Vector3d mean_target = Eigen::Vector3d::Zero();
            for (int i = 0; i < count; ++i) {
                mean_source += source[i];
                mean_target += target[i];
            }
            mean_source /= static_cast<double>(count);
            mean_target /= static_cast<double>(count);

            Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
            double source_variance = 0.0;
            for (int i = 0; i < count; ++i) {
                const Eigen::Vector3d src_centered = source[i] - mean_source;
                const Eigen::Vector3d dst_centered = target[i] - mean_target;
                covariance += dst_centered * src_centered.transpose();
                source_variance += src_centered.squaredNorm();
            }
            if (source_variance <= std::numeric_limits<double>::epsilon()) {
                return false;
            }

            Eigen::JacobiSVD<Eigen::Matrix3d> svd(
                covariance,
                Eigen::ComputeFullU | Eigen::ComputeFullV);
            Eigen::Matrix3d U = svd.matrixU();
            Eigen::Matrix3d V = svd.matrixV();

            Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
            if ((U * V.transpose()).determinant() < 0.0) {
                D(2, 2) = -1.0;
            }

            R = U * D * V.transpose();
            double numerator = 0.0;
            for (int i = 0; i < count; ++i) {
                numerator += (target[i] - mean_target).dot(R * (source[i] - mean_source));
            }
            scale = numerator / source_variance;
            if (!std::isfinite(scale) || std::abs(scale) <= std::numeric_limits<double>::epsilon()) {
                return false;
            }
            t = mean_target - scale * R * mean_source;
            return R.allFinite() && t.allFinite();
        }

        bool estimateRigid(
            const std::vector<Eigen::Vector3d>& source,
            const std::vector<Eigen::Vector3d>& target,
            Eigen::Matrix3d& R,
            Eigen::Vector3d& t)
        {
            const int count = static_cast<int>(source.size());
            if (count < 3 || target.size() != source.size()) {
                return false;
            }

            Eigen::Vector3d mean_source = Eigen::Vector3d::Zero();
            Eigen::Vector3d mean_target = Eigen::Vector3d::Zero();
            for (int i = 0; i < count; ++i) {
                mean_source += source[i];
                mean_target += target[i];
            }
            mean_source /= static_cast<double>(count);
            mean_target /= static_cast<double>(count);

            Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
            double source_variance = 0.0;
            for (int i = 0; i < count; ++i) {
                const Eigen::Vector3d src_centered = source[i] - mean_source;
                const Eigen::Vector3d dst_centered = target[i] - mean_target;
                covariance += dst_centered * src_centered.transpose();
                source_variance += src_centered.squaredNorm();
            }
            if (source_variance <= std::numeric_limits<double>::epsilon()) {
                return false;
            }

            Eigen::JacobiSVD<Eigen::Matrix3d> svd(
                covariance,
                Eigen::ComputeFullU | Eigen::ComputeFullV);
            Eigen::Matrix3d U = svd.matrixU();
            Eigen::Matrix3d V = svd.matrixV();

            Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
            if ((U * V.transpose()).determinant() < 0.0) {
                D(2, 2) = -1.0;
            }

            R = U * D * V.transpose();
            t = mean_target - R * mean_source;
            return R.allFinite() && t.allFinite();
        }

        cv::Mat buildTargetMat(const std::vector<Eigen::Vector3f>& points)
        {
            cv::Mat mat(static_cast<int>(points.size()), 3, CV_32F);
            for (int i = 0; i < static_cast<int>(points.size()); ++i) {
                mat.at<float>(i, 0) = points[i](0);
                mat.at<float>(i, 1) = points[i](1);
                mat.at<float>(i, 2) = points[i](2);
            }
            return mat;
        }

        double percentileValue(std::vector<double> values, double ratio)
        {
            if (values.empty()) {
                return std::numeric_limits<double>::infinity();
            }
            ratio = std::clamp(ratio, 0.0, 1.0);
            const size_t index = std::min(
                values.size() - 1,
                static_cast<size_t>(std::round(ratio * static_cast<double>(values.size() - 1))));
            std::nth_element(values.begin(), values.begin() + index, values.end());
            return values[index];
        }

        double medianValue(std::vector<double> values)
        {
            return percentileValue(std::move(values), 0.5);
        }

        std::vector<int> collectFiniteSampleIndices(
            const std::vector<Eigen::Vector3f>& points,
            const PointCloudCoarseAlignOptions& options)
        {
            std::vector<int> indices;
            const int sample_step = std::max(1, options.sample_step);
            indices.reserve(points.size() / sample_step + 1);
            for (int i = 0; i < static_cast<int>(points.size()); i += sample_step) {
                if (isFinitePoint(points[i])) {
                    indices.push_back(i);
                }
            }

            const int max_feature_points = std::max(3, options.max_feature_points);
            if (static_cast<int>(indices.size()) <= max_feature_points) {
                return indices;
            }

            std::vector<int> limited;
            limited.reserve(max_feature_points);
            const double stride = static_cast<double>(indices.size()) / static_cast<double>(max_feature_points);
            for (int i = 0; i < max_feature_points; ++i) {
                const int index = std::min(
                    static_cast<int>(indices.size()) - 1,
                    static_cast<int>(std::floor(static_cast<double>(i) * stride)));
                limited.push_back(indices[index]);
            }
            return limited;
        }

        cv::Mat buildFeaturePointMat(
            const std::vector<Eigen::Vector3f>& points,
            const std::vector<int>& indices)
        {
            cv::Mat mat(static_cast<int>(indices.size()), 3, CV_32F);
            for (int i = 0; i < static_cast<int>(indices.size()); ++i) {
                const Eigen::Vector3f& point = points[indices[i]];
                mat.at<float>(i, 0) = point(0);
                mat.at<float>(i, 1) = point(1);
                mat.at<float>(i, 2) = point(2);
            }
            return mat;
        }

        bool computeCoarseFeatures(
            const std::vector<Eigen::Vector3f>& points,
            const PointCloudCoarseAlignOptions& options,
            int descriptor_size,
            bool normalize_scale,
            std::vector<CoarseFeature>& features)
        {
            features.clear();
            const std::vector<int> indices = collectFiniteSampleIndices(points, options);
            if (static_cast<int>(indices.size()) <= descriptor_size) {
                return false;
            }

            cv::Mat point_mat = buildFeaturePointMat(points, indices);
            cv::flann::Index flann_index(
                point_mat,
                cv::flann::KDTreeIndexParams(4),
                cvflann::FLANN_DIST_EUCLIDEAN);

            const int query_count = descriptor_size + 1;
            cv::Mat neighbor_indices(1, query_count, CV_32S);
            cv::Mat neighbor_distances(1, query_count, CV_32F);

            features.reserve(indices.size());
            for (int row = 0; row < static_cast<int>(indices.size()); ++row) {
                cv::Mat query = point_mat.row(row);
                flann_index.knnSearch(
                    query,
                    neighbor_indices,
                    neighbor_distances,
                    query_count,
                    cv::flann::SearchParams(64));

                CoarseFeature feature;
                feature.original_index = indices[row];
                feature.point = points[indices[row]];
                feature.descriptor.reserve(descriptor_size);

                for (int i = 1; i < query_count; ++i) {
                    const float squared_distance = neighbor_distances.at<float>(0, i);
                    if (!std::isfinite(squared_distance) || squared_distance < 0.0f) {
                        return false;
                    }
                    feature.descriptor.push_back(std::sqrt(squared_distance));
                }

                feature.local_scale = feature.descriptor.empty() ? 0.0 : feature.descriptor.back();
                if (normalize_scale) {
                    const float norm = std::max(
                        feature.descriptor.back(),
                        static_cast<float>(std::numeric_limits<float>::epsilon()));
                    for (float& value : feature.descriptor) {
                        value /= norm;
                    }
                }
                features.push_back(std::move(feature));
            }
            return !features.empty();
        }

        cv::Mat buildDescriptorMat(const std::vector<CoarseFeature>& features)
        {
            if (features.empty()) {
                return cv::Mat();
            }
            const int descriptor_size = static_cast<int>(features.front().descriptor.size());
            cv::Mat mat(static_cast<int>(features.size()), descriptor_size, CV_32F);
            for (int i = 0; i < static_cast<int>(features.size()); ++i) {
                for (int j = 0; j < descriptor_size; ++j) {
                    mat.at<float>(i, j) = features[i].descriptor[j];
                }
            }
            return mat;
        }

        std::vector<int> computeBestFeatureTargets(
            const cv::Mat& query_descriptors,
            const cv::Mat& target_descriptors)
        {
            std::vector<int> best(query_descriptors.rows, -1);
            if (query_descriptors.rows <= 0 || target_descriptors.rows <= 0) {
                return best;
            }

            cv::flann::Index flann_index(
                target_descriptors,
                cv::flann::KDTreeIndexParams(4),
                cvflann::FLANN_DIST_EUCLIDEAN);
            cv::Mat indices(1, 1, CV_32S);
            cv::Mat distances(1, 1, CV_32F);
            for (int row = 0; row < query_descriptors.rows; ++row) {
                flann_index.knnSearch(
                    query_descriptors.row(row),
                    indices,
                    distances,
                    1,
                    cv::flann::SearchParams(64));
                best[row] = indices.at<int>(0, 0);
            }
            return best;
        }

        bool matchCoarseFeatures(
            const std::vector<CoarseFeature>& source_features,
            const std::vector<CoarseFeature>& target_features,
            const PointCloudCoarseAlignOptions& options,
            std::vector<CoarseFeatureMatch>& matches)
        {
            matches.clear();
            if (source_features.empty() || target_features.size() < 2) {
                return false;
            }

            const cv::Mat source_descriptors = buildDescriptorMat(source_features);
            const cv::Mat target_descriptors = buildDescriptorMat(target_features);
            if (source_descriptors.empty() || target_descriptors.empty()) {
                return false;
            }

            std::vector<int> target_to_source;
            if (options.mutual_feature_check) {
                target_to_source = computeBestFeatureTargets(target_descriptors, source_descriptors);
            }

            cv::flann::Index flann_index(
                target_descriptors,
                cv::flann::KDTreeIndexParams(4),
                cvflann::FLANN_DIST_EUCLIDEAN);
            cv::Mat indices(1, 2, CV_32S);
            cv::Mat distances(1, 2, CV_32F);
            const double ratio = std::clamp(options.feature_match_ratio, 0.05, 1.0);
            const double ratio_squared = ratio * ratio;

            for (int row = 0; row < source_descriptors.rows; ++row) {
                flann_index.knnSearch(
                    source_descriptors.row(row),
                    indices,
                    distances,
                    2,
                    cv::flann::SearchParams(64));

                const int best_index = indices.at<int>(0, 0);
                const float best_distance = distances.at<float>(0, 0);
                const float second_distance = distances.at<float>(0, 1);
                if (best_index < 0 || best_index >= static_cast<int>(target_features.size())) {
                    continue;
                }
                if (second_distance > 0.0f &&
                    static_cast<double>(best_distance) > ratio_squared * static_cast<double>(second_distance)) {
                    continue;
                }
                if (options.mutual_feature_check &&
                    (best_index >= static_cast<int>(target_to_source.size()) ||
                        target_to_source[best_index] != row)) {
                    continue;
                }

                CoarseFeatureMatch match;
                match.source_feature = row;
                match.target_feature = best_index;
                match.descriptor_distance = best_distance;
                matches.push_back(match);
            }

            std::sort(matches.begin(), matches.end(),
                [](const CoarseFeatureMatch& lhs, const CoarseFeatureMatch& rhs) {
                    return lhs.descriptor_distance < rhs.descriptor_distance;
                });
            const int max_matches = std::max(3, options.max_feature_matches);
            if (static_cast<int>(matches.size()) > max_matches) {
                matches.resize(max_matches);
            }
            return matches.size() >= 3;
        }

        double inferCoarseInlierThreshold(
            const std::vector<CoarseFeature>& source_features,
            const std::vector<CoarseFeature>& target_features,
            const std::vector<CoarseFeatureMatch>& matches,
            bool estimate_scale)
        {
            std::vector<double> scales;
            scales.reserve(matches.size());
            for (const CoarseFeatureMatch& match : matches) {
                const CoarseFeature& source = source_features[match.source_feature];
                const CoarseFeature& target = target_features[match.target_feature];
                const double scale = estimate_scale
                    ? target.local_scale
                    : std::max(source.local_scale, target.local_scale);
                if (std::isfinite(scale) && scale > std::numeric_limits<double>::epsilon()) {
                    scales.push_back(scale);
                }
            }
            if (scales.empty()) {
                return 1.0;
            }
            return std::max(1e-6, 2.5 * medianValue(scales));
        }

        bool estimateFromMatches(
            const std::vector<CoarseFeature>& source_features,
            const std::vector<CoarseFeature>& target_features,
            const std::vector<CoarseFeatureMatch>& matches,
            const std::vector<int>& match_indices,
            bool estimate_scale,
            PointAlignResult& result)
        {
            std::vector<Eigen::Vector3d> source_points;
            std::vector<Eigen::Vector3d> target_points;
            source_points.reserve(match_indices.size());
            target_points.reserve(match_indices.size());
            for (int match_index : match_indices) {
                const CoarseFeatureMatch& match = matches[match_index];
                source_points.push_back(source_features[match.source_feature].point.cast<double>());
                target_points.push_back(target_features[match.target_feature].point.cast<double>());
            }

            PointAlignResult candidate;
            if (estimate_scale) {
                if (!estimateSimilarity(
                    source_points,
                    target_points,
                    candidate.scale,
                    candidate.R,
                    candidate.t)) {
                    return false;
                }
            } else {
                candidate.scale = 1.0;
                if (!estimateRigid(
                    source_points,
                    target_points,
                    candidate.R,
                    candidate.t)) {
                    return false;
                }
            }

            result = candidate;
            return true;
        }

        int collectInliers(
            const std::vector<CoarseFeature>& source_features,
            const std::vector<CoarseFeature>& target_features,
            const std::vector<CoarseFeatureMatch>& matches,
            const PointAlignResult& result,
            double inlier_threshold,
            std::vector<int>& inlier_indices,
            double& rmse)
        {
            inlier_indices.clear();
            const double threshold_squared = inlier_threshold * inlier_threshold;
            double squared_error_sum = 0.0;

            for (int i = 0; i < static_cast<int>(matches.size()); ++i) {
                const CoarseFeatureMatch& match = matches[i];
                const Eigen::Vector3d source =
                    source_features[match.source_feature].point.cast<double>();
                const Eigen::Vector3d target =
                    target_features[match.target_feature].point.cast<double>();
                const double squared_error = (result.transform(source) - target).squaredNorm();
                if (squared_error <= threshold_squared) {
                    inlier_indices.push_back(i);
                    squared_error_sum += squared_error;
                }
            }

            rmse = inlier_indices.empty()
                ? std::numeric_limits<double>::infinity()
                : std::sqrt(squared_error_sum / static_cast<double>(inlier_indices.size()));
            return static_cast<int>(inlier_indices.size());
        }

        bool runCoarseAlignment(
            const std::vector<Eigen::Vector3f>& source,
            const std::vector<Eigen::Vector3f>& target,
            PointAlignResult& result,
            const PointCloudCoarseAlignOptions& options,
            bool estimate_scale)
        {
            result = PointAlignResult();
            if (source.size() < 3 || target.size() < 3) {
                return false;
            }

            const int min_point_count = static_cast<int>(std::min(source.size(), target.size()));
            const int descriptor_size = std::min(
                std::max(3, options.feature_neighbor_count),
                std::max(3, min_point_count - 1));

            std::vector<CoarseFeature> source_features;
            std::vector<CoarseFeature> target_features;
            if (!computeCoarseFeatures(source, options, descriptor_size, estimate_scale, source_features) ||
                !computeCoarseFeatures(target, options, descriptor_size, estimate_scale, target_features)) {
                return false;
            }

            std::vector<CoarseFeatureMatch> matches;
            if (!matchCoarseFeatures(source_features, target_features, options, matches)) {
                return false;
            }

            const int min_inliers = std::max(3, options.min_inliers);
            if (static_cast<int>(matches.size()) < min_inliers) {
                return false;
            }

            const double inlier_threshold = options.inlier_threshold > 0.0
                ? options.inlier_threshold
                : inferCoarseInlierThreshold(source_features, target_features, matches, estimate_scale);

            std::mt19937 rng(options.random_seed == 0 ? std::random_device{}() : options.random_seed);
            std::uniform_int_distribution<int> distribution(0, static_cast<int>(matches.size()) - 1);

            int best_inlier_count = 0;
            double best_rmse = std::numeric_limits<double>::infinity();
            PointAlignResult best_result;
            std::vector<int> best_inlier_indices;

            const int max_iterations = std::max(1, options.max_ransac_iterations);
            for (int iteration = 0; iteration < max_iterations; ++iteration) {
                std::vector<int> sample_indices;
                sample_indices.reserve(3);
                for (int attempt = 0; attempt < 32 && static_cast<int>(sample_indices.size()) < 3; ++attempt) {
                    const int candidate = distribution(rng);
                    if (std::find(sample_indices.begin(), sample_indices.end(), candidate) == sample_indices.end()) {
                        sample_indices.push_back(candidate);
                    }
                }
                if (sample_indices.size() < 3) {
                    continue;
                }

                PointAlignResult candidate_result;
                if (!estimateFromMatches(
                    source_features,
                    target_features,
                    matches,
                    sample_indices,
                    estimate_scale,
                    candidate_result)) {
                    continue;
                }

                std::vector<int> inlier_indices;
                double rmse = 0.0;
                const int inlier_count = collectInliers(
                    source_features,
                    target_features,
                    matches,
                    candidate_result,
                    inlier_threshold,
                    inlier_indices,
                    rmse);
                if (inlier_count < min_inliers) {
                    continue;
                }
                if (inlier_count > best_inlier_count ||
                    (inlier_count == best_inlier_count && rmse < best_rmse)) {
                    best_inlier_count = inlier_count;
                    best_rmse = rmse;
                    best_result = candidate_result;
                    best_result.iterations = iteration + 1;
                    best_inlier_indices = std::move(inlier_indices);
                }
            }

            if (best_inlier_count < min_inliers) {
                return false;
            }

            if (options.refine_with_inliers) {
                PointAlignResult refined_result;
                if (estimateFromMatches(
                    source_features,
                    target_features,
                    matches,
                    best_inlier_indices,
                    estimate_scale,
                    refined_result)) {
                    std::vector<int> refined_inlier_indices;
                    double refined_rmse = 0.0;
                    const int refined_inlier_count = collectInliers(
                        source_features,
                        target_features,
                        matches,
                        refined_result,
                        inlier_threshold,
                        refined_inlier_indices,
                        refined_rmse);
                    if (refined_inlier_count >= best_inlier_count || refined_rmse <= best_rmse) {
                        best_result = refined_result;
                        best_result.rmse = refined_rmse;
                        best_result.correspondences = refined_inlier_count;
                    }
                }
            }

            if (best_result.correspondences == 0) {
                best_result.rmse = best_rmse;
                best_result.correspondences = best_inlier_count;
            }
            best_result.converged = true;
            result = best_result;
            return true;
        }
    }

    Eigen::Matrix4d PointAlignResult::matrix() const
    {
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        T.block<3, 3>(0, 0) = scale * R;
        T.block<3, 1>(0, 3) = t;
        return T;
    }

    Eigen::Vector3d PointAlignResult::transform(const Eigen::Vector3d& point) const
    {
        return scale * R * point + t;
    }

    Eigen::Vector3f PointAlignResult::transform(const Eigen::Vector3f& point) const
    {
        const Eigen::Vector3d point_d = point.cast<double>();
        return transform(point_d).cast<float>();
    }

    bool PointAlign::alignWithScale(
        const std::vector<Eigen::Vector3f>& source,
        const std::vector<Eigen::Vector3f>& target,
        PointAlignResult& result,
        const PointAlignOptions& options)
    {
        result = PointAlignResult();
        if (source.size() < 3 || target.size() < 3) {
            return false;
        }

        const int sample_step = std::max(1, options.sample_step);
        const int min_correspondences = std::max(3, options.min_correspondences);
        const double keep_ratio = std::clamp(options.keep_ratio, 0.05, 1.0);
        const double mad_sigma = std::max(0.0, options.mad_sigma);
        const double max_sq_distance = options.max_match_distance > 0.0
            ? options.max_match_distance * options.max_match_distance
            : std::numeric_limits<double>::infinity();

        std::vector<Eigen::Vector3f> finite_target;
        std::vector<int> finite_target_indices;
        finite_target.reserve(target.size());
        finite_target_indices.reserve(target.size());
        for (int target_index = 0; target_index < static_cast<int>(target.size()); ++target_index) {
            if (isFinitePoint(target[target_index])) {
                finite_target.push_back(target[target_index]);
                finite_target_indices.push_back(target_index);
            }
        }
        if (static_cast<int>(finite_target.size()) < min_correspondences) {
            return false;
        }

        cv::Mat target_mat = buildTargetMat(finite_target);
        cv::flann::Index flann_index(
            target_mat,
            cv::flann::KDTreeIndexParams(4),
            cvflann::FLANN_DIST_EUCLIDEAN);

        auto* observer = options.observer;
        if (observer)
            observer->begin(source, target);

        PointAlignResult current;
        double last_rmse = std::numeric_limits<double>::infinity();

        for (int iter = 0; iter < std::max(1, options.max_iterations); ++iter) {
            std::vector<PointCorrespondence> correspondences;
            correspondences.reserve(source.size() / sample_step + 1);

            for (int i = 0; i < static_cast<int>(source.size()); i += sample_step) {
                if (!isFinitePoint(source[i])) {
                    continue;
                }

                const Eigen::Vector3f transformed = current.transform(source[i]);
                cv::Mat query(1, 3, CV_32F);
                query.at<float>(0, 0) = transformed(0);
                query.at<float>(0, 1) = transformed(1);
                query.at<float>(0, 2) = transformed(2);

                int nearest_index = -1;
                float nearest_distance = 0.0f;
                cv::Mat indices(1, 1, CV_32S, &nearest_index);
                cv::Mat distances(1, 1, CV_32F, &nearest_distance);
                flann_index.knnSearch(query, indices, distances, 1, cv::flann::SearchParams(64));

                if (nearest_index < 0 ||
                    nearest_index >= static_cast<int>(finite_target.size()) ||
                    static_cast<double>(nearest_distance) > max_sq_distance) {
                    continue;
                }

                PointCorrespondence correspondence;
                correspondence.source = source[i].cast<double>();
                correspondence.target = finite_target[nearest_index].cast<double>();
                correspondence.source_index = i;
                correspondence.target_index = finite_target_indices[nearest_index];
                correspondence.squared_distance = static_cast<double>(nearest_distance);
                correspondences.push_back(std::move(correspondence));
            }

            if (static_cast<int>(correspondences.size()) < min_correspondences) {
                return false;
            }

            std::vector<double> squared_distances;
            squared_distances.reserve(correspondences.size());
            for (const PointCorrespondence& correspondence : correspondences) {
                squared_distances.push_back(correspondence.squared_distance);
            }
            double distance_threshold = percentileValue(squared_distances, keep_ratio);
            if (mad_sigma > 0.0) {
                std::vector<double> distances;
                distances.reserve(correspondences.size());
                for (const PointCorrespondence& correspondence : correspondences) {
                    distances.push_back(std::sqrt(correspondence.squared_distance));
                }
                const double median = medianValue(distances);
                std::vector<double> deviations;
                deviations.reserve(distances.size());
                for (double distance : distances) {
                    deviations.push_back(std::abs(distance - median));
                }
                const double mad = medianValue(deviations);
                const double robust_distance_threshold = median + mad_sigma * 1.4826 * mad;
                if (std::isfinite(robust_distance_threshold)) {
                    distance_threshold = std::min(
                        distance_threshold,
                        robust_distance_threshold * robust_distance_threshold);
                }
            }

            std::vector<Eigen::Vector3d> matched_source;
            std::vector<Eigen::Vector3d> matched_target;
            std::vector<PointCorrespondence> debug_matched_correspondences;
            matched_source.reserve(correspondences.size());
            matched_target.reserve(correspondences.size());
            debug_matched_correspondences.reserve(correspondences.size());
            double squared_error_sum = 0.0;
            for (const PointCorrespondence& correspondence : correspondences) {
                if (correspondence.squared_distance > distance_threshold) {
                    continue;
                }
                matched_source.push_back(correspondence.source);
                matched_target.push_back(correspondence.target);
                if (observer) {
                    debug_matched_correspondences.push_back(correspondence);
                }
                squared_error_sum += correspondence.squared_distance;
            }

            if (static_cast<int>(matched_source.size()) < min_correspondences) {
                std::sort(correspondences.begin(), correspondences.end(),
                    [](const PointCorrespondence& lhs, const PointCorrespondence& rhs) {
                        return lhs.squared_distance < rhs.squared_distance;
                });
                matched_source.clear();
                matched_target.clear();
                debug_matched_correspondences.clear();
                squared_error_sum = 0.0;
                const int fallback_count = std::min(
                    static_cast<int>(correspondences.size()),
                    min_correspondences);
                for (int i = 0; i < fallback_count; ++i) {
                    matched_source.push_back(correspondences[i].source);
                    matched_target.push_back(correspondences[i].target);
                    if (observer) {
                        debug_matched_correspondences.push_back(correspondences[i]);
                    }
                    squared_error_sum += correspondences[i].squared_distance;
                }
            }

            if (observer && !observer->iteration(debug_matched_correspondences,
                    current, iter + 1, false, last_rmse, static_cast<int>(matched_source.size())))
                observer = nullptr;

            PointAlignResult next;
            if (!estimateSimilarity(matched_source, matched_target, next.scale, next.R, next.t)) {
                return false;
            }
            next.rmse = std::sqrt(squared_error_sum / static_cast<double>(matched_source.size()));
            next.iterations = iter + 1;
            next.correspondences = static_cast<int>(matched_source.size());

            if (observer && !observer->iteration(debug_matched_correspondences,
                    next, iter + 1, true, next.rmse, next.correspondences))
                observer = nullptr;

            const Eigen::Matrix3d delta_R = next.R * current.R.transpose();
            const double rotation_delta = Eigen::AngleAxisd(delta_R).angle();
            const double translation_delta = (next.t - current.t).norm();
            const double scale_delta = std::abs(next.scale - current.scale);
            const double rmse_delta = std::abs(last_rmse - next.rmse);

            current = next;
            last_rmse = current.rmse;
            if (translation_delta < options.convergence_translation &&
                rotation_delta < options.convergence_rotation &&
                scale_delta < options.convergence_scale &&
                rmse_delta < options.convergence_translation) {
                current.converged = true;
                break;
            }
        }

        result = current;
        return result.correspondences >= min_correspondences;
    }

    bool PointAlign::coarseAlign(
        const std::vector<Eigen::Vector3f>& source,
        const std::vector<Eigen::Vector3f>& target,
        PointAlignResult& result,
        const PointCloudCoarseAlignOptions& options)
    {
        return runCoarseAlignment(source, target, result, options, false);
    }

    bool PointAlign::coarseAlignWithScale(
        const std::vector<Eigen::Vector3f>& source,
        const std::vector<Eigen::Vector3f>& target,
        PointAlignResult& result,
        const PointCloudCoarseAlignOptions& options)
    {
        return runCoarseAlignment(source, target, result, options, true);
    }

    bool PointAlign::coarseAlign(
        const Cloud& source,
        const Cloud& target,
        PointAlignResult& result,
        const PointCloudCoarseAlignOptions& options)
    {
        return coarseAlign(source.getVertexs(), target.getVertexs(), result, options);
    }

    bool PointAlign::coarseAlignWithScale(
        const Cloud& source,
        const Cloud& target,
        PointAlignResult& result,
        const PointCloudCoarseAlignOptions& options)
    {
        return coarseAlignWithScale(source.getVertexs(), target.getVertexs(), result, options);
    }
}
