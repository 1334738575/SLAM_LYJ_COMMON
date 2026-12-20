#ifndef SLAM_LYJ_MESH_SIMPLIFIER_H
#define SLAM_LYJ_MESH_SIMPLIFIER_H

#include "common/BaseTriMesh.h"

#include <cstddef>
#include <limits>

namespace COMMON_LYJ
{
    struct SLAM_LYJ_API MeshSimplifyOptions
    {
        // targetFaceCount takes precedence. A value of zero uses targetRatio.
        size_t targetFaceCount = 0;
        double targetRatio = 0.5;
        bool preserveBoundary = true;
        bool preserveVertexColors = true;
        bool allowTextureLoss = false;
        double maxNormalDeviationDegrees = 75.0;
        double maxQuadricError = std::numeric_limits<double>::infinity();
        // Zero selects a hardware-dependent default; one disables parallel work.
        size_t threadCount = 0;
        // Zero selects threadCount * 256 independent collapses per batch.
        size_t parallelBatchSize = 0;
    };

    struct SLAM_LYJ_API MeshSimplifyResult
    {
        size_t inputVertexCount = 0;
        size_t inputFaceCount = 0;
        size_t outputVertexCount = 0;
        size_t outputFaceCount = 0;
        size_t collapsedEdgeCount = 0;
        size_t threadCountUsed = 1;
        bool reachedTarget = false;
    };

    // Simplifies a triangle mesh with quadric-error edge collapses. The input and
    // output may refer to the same mesh. Returns false for invalid input/options,
    // or when simplifying a textured mesh without allowTextureLoss.
    SLAM_LYJ_API bool simplifyMesh(
        const BaseTriMesh& input,
        BaseTriMesh& output,
        const MeshSimplifyOptions& options = MeshSimplifyOptions(),
        MeshSimplifyResult* result = nullptr);
}

#endif // SLAM_LYJ_MESH_SIMPLIFIER_H


