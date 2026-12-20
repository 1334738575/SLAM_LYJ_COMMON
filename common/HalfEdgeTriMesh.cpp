#include "HalfEdgeTriMesh.h"

#include <limits>
#include <unordered_map>
#include <utility>

namespace COMMON_LYJ
{
    namespace
    {
        struct EdgeRecord
        {
            size_t halfEdgeIndex = 0;
            bool paired = false;
        };

        uint64_t undirectedEdgeKey(uint32_t vertex0, uint32_t vertex1)
        {
            if (vertex0 > vertex1)
                std::swap(vertex0, vertex1);
            return (static_cast<uint64_t>(vertex0) << 32U) | vertex1;
        }

        bool failBuild(HalfEdgeTriMesh& mesh, std::string* error, const std::string& message)
        {
            mesh.clear();
            if (error != nullptr)
                *error = message;
            return false;
        }
    }

    HalfEdgeTriMesh::HalfEdgeTriMesh(const BaseTriMesh& source)
    {
        build(source);
    }

    bool HalfEdgeTriMesh::build(const BaseTriMesh& source, std::string* error)
    {
        clear();
        if (error != nullptr)
            error->clear();

        const auto& sourceVertices = source.getVertexs();
        const auto& sourceFaces = source.getFaces();
        if (sourceVertices.size() > std::numeric_limits<uint32_t>::max() ||
            sourceFaces.size() > std::numeric_limits<uint32_t>::max() ||
            sourceFaces.size() > std::numeric_limits<size_t>::max() / 3)
        {
            return failBuild(*this, error, "mesh is too large for 32-bit indices");
        }

        source_ = &source;
        vertices_.resize(sourceVertices.size());
        faces_.resize(sourceFaces.size());
        halfEdges_.resize(sourceFaces.size() * 3);
        for (size_t vertexId = 0; vertexId < sourceVertices.size(); ++vertexId)
        {
            Vertex& vertex = vertices_[vertexId];
            vertex.sourcePosition = &sourceVertices[vertexId];
            vertex.sourceIndex = static_cast<uint32_t>(vertexId);
        }

        for (size_t faceId = 0; faceId < sourceFaces.size(); ++faceId)
        {
            const BaseTriFace& sourceFace = sourceFaces[faceId];
            const uint32_t vertex0 = sourceFace.vId_[0];
            const uint32_t vertex1 = sourceFace.vId_[1];
            const uint32_t vertex2 = sourceFace.vId_[2];
            if (vertex0 >= sourceVertices.size() ||
                vertex1 >= sourceVertices.size() ||
                vertex2 >= sourceVertices.size())
            {
                return failBuild(*this, error, "face references an invalid vertex index");
            }
            if (vertex0 == vertex1 || vertex1 == vertex2 || vertex0 == vertex2)
                return failBuild(*this, error, "face contains duplicate vertex indices");

            Face& face = faces_[faceId];
            face.sourceFace = &sourceFace;
            face.sourceIndex = static_cast<uint32_t>(faceId);
            face.edge = &halfEdges_[faceId * 3];
            for (size_t corner = 0; corner < 3; ++corner)
            {
                HalfEdge& halfEdge = halfEdges_[faceId * 3 + corner];
                halfEdge.index = static_cast<uint32_t>(faceId * 3 + corner);
                halfEdge.origin = &vertices_[sourceFace.vId_[corner]];
                halfEdge.face = &face;
                halfEdge.next = &halfEdges_[faceId * 3 + (corner + 1) % 3];
                if (halfEdge.origin->outgoing == nullptr)
                    halfEdge.origin->outgoing = &halfEdge;
            }
        }

        std::unordered_map<uint64_t, EdgeRecord> edges;
        edges.reserve(sourceFaces.size() * 2);
        for (size_t halfEdgeId = 0; halfEdgeId < halfEdges_.size(); ++halfEdgeId)
        {
            HalfEdge& halfEdge = halfEdges_[halfEdgeId];
            const uint32_t origin = halfEdge.origin->sourceIndex;
            const uint32_t destination = halfEdge.destination()->sourceIndex;
            const uint64_t edgeKey = undirectedEdgeKey(origin, destination);
            const auto inserted = edges.emplace(edgeKey, EdgeRecord{halfEdgeId, false});
            if (!inserted.second)
            {
                EdgeRecord& record = inserted.first->second;
                if (record.paired)
                    return failBuild(*this, error, "non-manifold edge has more than two faces");
                HalfEdge& oppositeHalfEdge = halfEdges_[record.halfEdgeIndex];
                if (oppositeHalfEdge.origin->sourceIndex != destination ||
                    oppositeHalfEdge.destination()->sourceIndex != origin)
                {
                    return failBuild(*this, error, "duplicate directed edge detected");
                }
                halfEdge.opposite = &oppositeHalfEdge;
                oppositeHalfEdge.opposite = &halfEdge;
                record.paired = true;
            }
        }

        edgeCount_ = edges.size();
        for (HalfEdge& halfEdge : halfEdges_)
        {
            if (!halfEdge.isBoundary())
                continue;
            ++boundaryEdgeCount_;
            halfEdge.origin->boundary = true;
            halfEdge.destination()->boundary = true;
        }
        return true;
    }

    void HalfEdgeTriMesh::clear()
    {
        source_ = nullptr;
        vertices_.clear();
        faces_.clear();
        halfEdges_.clear();
        edgeCount_ = 0;
        boundaryEdgeCount_ = 0;
    }

    const BaseTriMesh* HalfEdgeTriMesh::sourceMesh() const
    {
        return source_;
    }

    const std::vector<HalfEdgeTriMesh::Vertex>& HalfEdgeTriMesh::vertices() const
    {
        return vertices_;
    }

    const std::vector<HalfEdgeTriMesh::Face>& HalfEdgeTriMesh::faces() const
    {
        return faces_;
    }

    const std::vector<HalfEdgeTriMesh::HalfEdge>& HalfEdgeTriMesh::halfEdges() const
    {
        return halfEdges_;
    }

    size_t HalfEdgeTriMesh::edgeCount() const
    {
        return edgeCount_;
    }

    size_t HalfEdgeTriMesh::boundaryEdgeCount() const
    {
        return boundaryEdgeCount_;
    }
}


