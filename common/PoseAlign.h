#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <iostream>
#include <stdexcept>
#include <vector>
#include <cmath>
#include "base/Pose.h"

struct PoseW2C {
    Eigen::Matrix3d Rcw;
    Eigen::Vector3d tcw;
};

struct Sim3Alignment {
    double scale = 1.0;
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t = Eigen::Vector3d::Zero();
};

SLAM_LYJ_API Eigen::Vector3d CameraCenterFromW2C(const PoseW2C& p);

SLAM_LYJ_API Sim3Alignment AlignWorldToCameraPosesSim3(const std::vector<PoseW2C>& A,
    const std::vector<PoseW2C>& B);

SLAM_LYJ_API PoseW2C TransformW2CPose(const Sim3Alignment& X, const PoseW2C& A);

SLAM_LYJ_API double CameraCenterRMSE(const std::vector<PoseW2C>& A,
    const std::vector<PoseW2C>& B,
    const Sim3Alignment& X);

SLAM_LYJ_API bool alignPose(const std::vector<COMMON_LYJ::Pose3D>& TcwsRef, std::vector<COMMON_LYJ::Pose3D>& Tcws, std::vector<Eigen::Vector3f>* Pws = nullptr);

SLAM_LYJ_API bool alignPoseRANSAC(const std::vector<COMMON_LYJ::Pose3D>& TcwsRef, std::vector<COMMON_LYJ::Pose3D>& Tcws, std::vector<Eigen::Vector3f>* Pws = nullptr);

SLAM_LYJ_API bool alignPoseRANSAC(const std::vector<COMMON_LYJ::Pose3D>& reference,
    std::vector<COMMON_LYJ::Pose3D>& poses, std::vector<Eigen::Vector3f>* points, bool refineInliers);
