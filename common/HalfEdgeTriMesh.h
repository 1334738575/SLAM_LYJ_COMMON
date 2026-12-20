#ifndef SLAM_LYJ_HALF_EDGE_TRI_MESH_H
#define SLAM_LYJ_HALF_EDGE_TRI_MESH_H

#include "common/BaseTriMesh.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace COMMON_LYJ
{
    class SLAM_LYJ_API HalfEdgeTriMesh
    {
    public:
        struct HalfEdge;
        struct Face;

        struct Vertex
        {
            const Eigen::Vector3f* sourcePosition = nullptr;
            HalfEdge* outgoing = nullptr;
            uint32_t sourceIndex = 0;
            bool boundary = false;
        };

        struct Face
        {
            const BaseTriFace* sourceFace = nullptr;
            HalfEdge* edge = nullptr;
            uint32_t sourceIndex = 0;
        };

        struct HalfEdge
        {
            Vertex* origin = nullptr;
            Face* face = nullptr;
            HalfEdge* next = nullptr;
            HalfEdge* opposite = nullptr;
            uint32_t index = 0;

            Vertex* destination() const
            {
                return next == nullptr ? nullptr : next->origin;
            }

            bool isBoundary() const
            {
                return opposite == nullptr;
            }
        };

        HalfEdgeTriMesh() = default;
        explicit HalfEdgeTriMesh(const BaseTriMesh& source);
        HalfEdgeTriMesh(const HalfEdgeTriMesh&) = delete;
        HalfEdgeTriMesh& operator=(const HalfEdgeTriMesh&) = delete;
        HalfEdgeTriMesh(HalfEdgeTriMesh&&) = delete;
        HalfEdgeTriMesh& operator=(HalfEdgeTriMesh&&) = delete;

        // The source mesh owns all sourcePosition/sourceFace objects and must
        // remain alive and structurally unchanged while this view is in use.
        bool build(const BaseTriMesh& source, std::string* error = nullptr);
        void clear();

        const BaseTriMesh* sourceMesh() const;
        const std::vector<Vertex>& vertices() const;
        const std::vector<Face>& faces() const;
        const std::vector<HalfEdge>& halfEdges() const;
        size_t edgeCount() const;
        size_t boundaryEdgeCount() const;

    private:
        const BaseTriMesh* source_ = nullptr;
        std::vector<Vertex> vertices_;
        std::vector<Face> faces_;
        std::vector<HalfEdge> halfEdges_;
        size_t edgeCount_ = 0;
        size_t boundaryEdgeCount_ = 0;
    };
}

#endif // SLAM_LYJ_HALF_EDGE_TRI_MESH_H


