#include "MeshSimplifier.h"

#include "HalfEdgeTriMesh.h"
#include "ThreadPool.h"

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace COMMON_LYJ
{
    namespace
    {
        struct WorkingVertex
        {
            Eigen::Vector3d position = Eigen::Vector3d::Zero();
            Eigen::Matrix4d quadric = Eigen::Matrix4d::Zero();
            Eigen::Vector3f color = Eigen::Vector3f::Zero();
            std::vector<int> incidentFaces;
            uint64_t version = 0;
            bool active = true;
            bool boundary = false;
        };

        struct WorkingFace
        {
            std::array<int, 3> vertices{};
            Eigen::Vector3d normal = Eigen::Vector3d::Zero();
            bool active = true;
        };

        struct EdgeCandidate
        {
            double cost = std::numeric_limits<double>::infinity();
            int vertex0 = -1;
            int vertex1 = -1;
            uint64_t version0 = 0;
            uint64_t version1 = 0;
            uint8_t adjacentFaceCount = 0;
            Eigen::Vector3d position = Eigen::Vector3d::Zero();

            bool operator<(const EdgeCandidate& other) const
            {
                if (cost != other.cost)
                    return cost > other.cost;
                if (vertex0 != other.vertex0)
                    return vertex0 > other.vertex0;
                return vertex1 > other.vertex1;
            }
        };

        bool hasVertex(const WorkingFace& face, int vertex)
        {
            return face.vertices[0] == vertex ||
                   face.vertices[1] == vertex ||
                   face.vertices[2] == vertex;
        }

        bool calculateFaceNormal(
            const std::array<int, 3>& indices,
            const std::vector<WorkingVertex>& vertices,
            int replacedVertex,
            const Eigen::Vector3d& replacement,
            double minDoubleArea,
            Eigen::Vector3d& normal)
        {
            Eigen::Vector3d points[3];
            for (int corner = 0; corner < 3; ++corner)
            {
                points[corner] = indices[corner] == replacedVertex
                                     ? replacement
                                     : vertices[static_cast<size_t>(indices[corner])].position;
            }
            normal = (points[1] - points[0]).cross(points[2] - points[0]);
            const double norm = normal.norm();
            if (!std::isfinite(norm) || norm <= minDoubleArea)
                return false;
            normal /= norm;
            return normal.allFinite();
        }

        std::vector<int> collectNeighbors(
            int vertex,
            const std::vector<WorkingVertex>& vertices,
            const std::vector<WorkingFace>& faces)
        {
            std::vector<int> neighbors;
            neighbors.reserve(vertices[static_cast<size_t>(vertex)].incidentFaces.size() * 2);
            for (int faceId : vertices[static_cast<size_t>(vertex)].incidentFaces)
            {
                const WorkingFace& face = faces[static_cast<size_t>(faceId)];
                if (!face.active)
                    continue;
                for (int adjacent : face.vertices)
                {
                    if (adjacent != vertex &&
                        vertices[static_cast<size_t>(adjacent)].active &&
                        std::find(neighbors.begin(), neighbors.end(), adjacent) == neighbors.end())
                    {
                        neighbors.push_back(adjacent);
                    }
                }
            }
            std::sort(neighbors.begin(), neighbors.end());
            return neighbors;
        }

        std::vector<int> collectAffectedFaces(
            int vertex0,
            int vertex1,
            const std::vector<WorkingVertex>& vertices)
        {
            std::vector<int> affected = vertices[static_cast<size_t>(vertex0)].incidentFaces;
            const auto& incident1 = vertices[static_cast<size_t>(vertex1)].incidentFaces;
            affected.insert(affected.end(), incident1.begin(), incident1.end());
            std::sort(affected.begin(), affected.end());
            affected.erase(std::unique(affected.begin(), affected.end()), affected.end());
            return affected;
        }

        void eraseIncidentFace(WorkingVertex& vertex, int faceId)
        {
            const auto position = std::find(vertex.incidentFaces.begin(), vertex.incidentFaces.end(), faceId);
            if (position != vertex.incidentFaces.end())
                vertex.incidentFaces.erase(position);
        }

        std::vector<int> collectEdgeFaces(
            int vertex0,
            int vertex1,
            const std::vector<WorkingVertex>& vertices,
            const std::vector<WorkingFace>& faces)
        {
            const auto& incident0 = vertices[static_cast<size_t>(vertex0)].incidentFaces;
            const auto& incident1 = vertices[static_cast<size_t>(vertex1)].incidentFaces;
            const auto& smaller = incident0.size() <= incident1.size() ? incident0 : incident1;
            std::vector<int> edgeFaces;
            for (int faceId : smaller)
            {
                const WorkingFace& face = faces[static_cast<size_t>(faceId)];
                if (face.active && hasVertex(face, vertex0) && hasVertex(face, vertex1))
                    edgeFaces.push_back(faceId);
            }
            return edgeFaces;
        }

        bool isBoundaryVertex(
            int vertex,
            const std::vector<WorkingVertex>& vertices,
            const std::vector<WorkingFace>& faces)
        {
            const std::vector<int> neighbors = collectNeighbors(vertex, vertices, faces);
            for (int neighbor : neighbors)
            {
                if (collectEdgeFaces(vertex, neighbor, vertices, faces).size() == 1)
                    return true;
            }
            return false;
        }

        double quadricCost(const Eigen::Matrix4d& quadric, const Eigen::Vector3d& position)
        {
            Eigen::Vector4d homogeneous;
            homogeneous << position, 1.0;
            return homogeneous.dot(quadric * homogeneous);
        }

        Eigen::Vector3d optimalPosition(
            int vertex0,
            int vertex1,
            bool boundaryEdge,
            const std::vector<WorkingVertex>& vertices,
            const Eigen::Matrix4d& quadric)
        {
            const Eigen::Vector3d& point0 = vertices[static_cast<size_t>(vertex0)].position;
            const Eigen::Vector3d& point1 = vertices[static_cast<size_t>(vertex1)].position;
            if (boundaryEdge)
            {
                Eigen::Vector4d origin;
                Eigen::Vector4d direction;
                origin << point0, 1.0;
                direction << point1 - point0, 0.0;
                const double denominator = direction.dot(quadric * direction);
                double parameter = 0.5;
                if (std::abs(denominator) > 1e-15)
                {
                    parameter = -direction.dot(quadric * origin) / denominator;
                    parameter = std::clamp(parameter, 0.0, 1.0);
                }
                return point0 + parameter * (point1 - point0);
            }

            const Eigen::Matrix3d system = quadric.block<3, 3>(0, 0);
            const Eigen::Vector3d rhs = -quadric.block<3, 1>(0, 3);
            Eigen::FullPivLU<Eigen::Matrix3d> lu(system);
            if (lu.rank() == 3)
            {
                const Eigen::Vector3d position = lu.solve(rhs);
                if (position.allFinite())
                    return position;
            }

            const Eigen::Vector3d midpoint = 0.5 * (point0 + point1);
            const std::array<Eigen::Vector3d, 3> alternatives = {point0, point1, midpoint};
            size_t best = 0;
            double bestCost = quadricCost(quadric, alternatives[0]);
            for (size_t index = 1; index < alternatives.size(); ++index)
            {
                const double cost = quadricCost(quadric, alternatives[index]);
                if (cost < bestCost)
                {
                    best = index;
                    bestCost = cost;
                }
            }
            return alternatives[best];
        }

        bool makeCandidate(
            int vertex0,
            int vertex1,
            const std::vector<WorkingVertex>& vertices,
            const std::vector<WorkingFace>& faces,
            const MeshSimplifyOptions& options,
            EdgeCandidate& candidate)
        {
            if (vertex0 == vertex1)
                return false;
            if (vertex0 > vertex1)
                std::swap(vertex0, vertex1);
            if (!vertices[static_cast<size_t>(vertex0)].active ||
                !vertices[static_cast<size_t>(vertex1)].active)
            {
                return false;
            }

            const std::vector<int> edgeFaces = collectEdgeFaces(vertex0, vertex1, vertices, faces);
            if (edgeFaces.empty() || edgeFaces.size() > 2)
                return false;

            const bool boundary0 = vertices[static_cast<size_t>(vertex0)].boundary;
            const bool boundary1 = vertices[static_cast<size_t>(vertex1)].boundary;
            const bool boundaryEdge = edgeFaces.size() == 1;
            if (options.preserveBoundary &&
                (boundary0 != boundary1 || (boundary0 && boundary1 && !boundaryEdge)))
            {
                return false;
            }

            const Eigen::Matrix4d quadric =
                vertices[static_cast<size_t>(vertex0)].quadric +
                vertices[static_cast<size_t>(vertex1)].quadric;
            const Eigen::Vector3d position = optimalPosition(
                vertex0,
                vertex1,
                options.preserveBoundary && boundaryEdge,
                vertices,
                quadric);
            double cost = quadricCost(quadric, position);
            if (!std::isfinite(cost) || cost > options.maxQuadricError)
                return false;
            cost = std::max(0.0, cost);

            candidate.cost = cost;
            candidate.vertex0 = vertex0;
            candidate.vertex1 = vertex1;
            candidate.version0 = vertices[static_cast<size_t>(vertex0)].version;
            candidate.version1 = vertices[static_cast<size_t>(vertex1)].version;
            candidate.adjacentFaceCount = static_cast<uint8_t>(edgeFaces.size());
            candidate.position = position;
            return true;
        }

        bool canCollapse(
            const EdgeCandidate& candidate,
            const std::vector<WorkingVertex>& vertices,
            const std::vector<WorkingFace>& faces,
            const std::vector<int>& neighborsKeep,
            const std::vector<int>& neighborsRemove,
            double minDoubleArea,
            double minNormalDot)
        {
            const int keep = candidate.vertex0;
            const int remove = candidate.vertex1;
            if (candidate.adjacentFaceCount == 0 || candidate.adjacentFaceCount > 2)
                return false;

            size_t sharedNeighborCount = 0;
            for (int neighbor : neighborsKeep)
            {
                if (neighbor != remove &&
                    std::binary_search(neighborsRemove.begin(), neighborsRemove.end(), neighbor))
                {
                    ++sharedNeighborCount;
                }
            }
            if (sharedNeighborCount != candidate.adjacentFaceCount)
                return false;

            const std::vector<int> affectedFaces = collectAffectedFaces(keep, remove, vertices);
            std::vector<std::array<int, 3>> resultingFaces;
            resultingFaces.reserve(affectedFaces.size());
            for (int faceId : affectedFaces)
            {
                const WorkingFace& face = faces[static_cast<size_t>(faceId)];
                if (!face.active)
                    continue;
                if (hasVertex(face, keep) && hasVertex(face, remove))
                    continue;

                std::array<int, 3> replaced = face.vertices;
                for (int& vertex : replaced)
                {
                    if (vertex == remove)
                        vertex = keep;
                }
                std::array<int, 3> sorted = replaced;
                std::sort(sorted.begin(), sorted.end());
                if (sorted[0] == sorted[1] || sorted[1] == sorted[2] ||
                    std::find(resultingFaces.begin(), resultingFaces.end(), sorted) !=
                        resultingFaces.end())
                {
                    return false;
                }
                resultingFaces.push_back(sorted);

                Eigen::Vector3d newNormal;
                if (!calculateFaceNormal(
                        replaced,
                        vertices,
                        keep,
                        candidate.position,
                        minDoubleArea,
                        newNormal))
                {
                    return false;
                }
                if (face.normal.dot(newNormal) < minNormalDot)
                    return false;
            }
            return !resultingFaces.empty();
        }

        size_t collapseEdge(
            const EdgeCandidate& candidate,
            std::vector<WorkingVertex>& vertices,
            std::vector<WorkingFace>& faces,
            bool blendColors,
            double minDoubleArea,
            std::vector<int>& changedVertices)
        {
            const int keep = candidate.vertex0;
            const int remove = candidate.vertex1;
            WorkingVertex& keptVertex = vertices[static_cast<size_t>(keep)];
            WorkingVertex& removedVertex = vertices[static_cast<size_t>(remove)];

            const std::vector<int> affectedFaces = collectAffectedFaces(keep, remove, vertices);
            for (int faceId : affectedFaces)
            {
                WorkingFace& face = faces[static_cast<size_t>(faceId)];
                if (!face.active)
                    continue;
                for (int vertex : face.vertices)
                    eraseIncidentFace(vertices[static_cast<size_t>(vertex)], faceId);
            }

            keptVertex.position = candidate.position;
            keptVertex.quadric += removedVertex.quadric;
            if (blendColors)
                keptVertex.color = 0.5f * (keptVertex.color + removedVertex.color);
            removedVertex.active = false;
            removedVertex.incidentFaces.clear();

            size_t removedFaceCount = 0;
            for (int faceId : affectedFaces)
            {
                WorkingFace& face = faces[static_cast<size_t>(faceId)];
                if (!face.active)
                    continue;
                for (int& vertex : face.vertices)
                {
                    if (vertex == remove)
                        vertex = keep;
                }
                std::array<int, 3> sorted = face.vertices;
                std::sort(sorted.begin(), sorted.end());
                if (sorted[0] == sorted[1] || sorted[1] == sorted[2] ||
                    !calculateFaceNormal(
                        face.vertices,
                        vertices,
                        -1,
                        Eigen::Vector3d::Zero(),
                        minDoubleArea,
                        face.normal))
                {
                    face.active = false;
                    ++removedFaceCount;
                    continue;
                }
                for (int vertex : face.vertices)
                {
                    vertices[static_cast<size_t>(vertex)].incidentFaces.push_back(faceId);
                    if (std::find(changedVertices.begin(), changedVertices.end(), vertex) ==
                        changedVertices.end())
                    {
                        changedVertices.push_back(vertex);
                    }
                }
            }

            for (int vertex : changedVertices)
                ++vertices[static_cast<size_t>(vertex)].version;
            return removedFaceCount;
        }

        void copyMesh(const BaseTriMesh& input, BaseTriMesh& output)
        {
            if (&input == &output)
                return;
            output.reset();
            output.disableTexture();
            output.getTriUVs().clear();
            output.setVertexs(input.getVertexs());
            output.setFaces(input.getFaces());
            if (input.isEnableVColors())
            {
                output.enableVColors();
                output.setVColors(input.getVColors());
            }
            if (input.isEnableFNormals())
            {
                output.enableFNormals();
                output.setFNormals(input.getFNormals());
            }
            if (input.isEnableVNormals())
            {
                output.enableVNormals();
                output.setVNormals(input.getVNormals());
            }
            if (input.hasFCenters())
            {
                output.enableFCenters();
                output.setFCenters(input.getFCenters());
            }
            if (input.hasTexture())
                output.setTexture(input.getTextureCoords(), input.getTriUVs(), input.getTexture());
        }
    }

    bool simplifyMesh(
        const BaseTriMesh& input,
        BaseTriMesh& output,
        const MeshSimplifyOptions& options,
        MeshSimplifyResult* result)
    {
        MeshSimplifyResult localResult;
        localResult.inputVertexCount = static_cast<size_t>(std::max(0, input.getVn()));
        localResult.inputFaceCount = static_cast<size_t>(std::max(0, input.getFn()));
        if (result != nullptr)
            *result = localResult;

        const auto& inputVertices = input.getVertexs();
        const auto& inputFaces = input.getFaces();
        const bool usesTargetRatio = options.targetFaceCount == 0;
        if (inputVertices.empty() || inputFaces.empty() ||
            inputVertices.size() > static_cast<size_t>(std::numeric_limits<int>::max()) ||
            inputFaces.size() > static_cast<size_t>(std::numeric_limits<int>::max()) ||
            (usesTargetRatio &&
             (!std::isfinite(options.targetRatio) || options.targetRatio <= 0.0 ||
              options.targetRatio > 1.0)) ||
            !std::isfinite(options.maxNormalDeviationDegrees) ||
            options.maxNormalDeviationDegrees < 0.0 ||
            options.maxNormalDeviationDegrees > 180.0 ||
            std::isnan(options.maxQuadricError) || options.maxQuadricError < 0.0)
        {
            return false;
        }
        for (const Eigen::Vector3f& vertex : inputVertices)
        {
            if (!vertex.allFinite())
                return false;
        }
        for (const BaseTriFace& face : inputFaces)
        {
            if (face.vId_[0] >= inputVertices.size() ||
                face.vId_[1] >= inputVertices.size() ||
                face.vId_[2] >= inputVertices.size())
            {
                return false;
            }
        }

        size_t requestedTarget = options.targetFaceCount;
        if (requestedTarget == 0)
        {
            requestedTarget = static_cast<size_t>(
                std::floor(options.targetRatio * static_cast<double>(inputFaces.size())));
        }
        requestedTarget = std::max<size_t>(1, requestedTarget);
        if (requestedTarget >= inputFaces.size())
        {
            copyMesh(input, output);
            localResult.outputVertexCount = localResult.inputVertexCount;
            localResult.outputFaceCount = localResult.inputFaceCount;
            localResult.reachedTarget = true;
            if (result != nullptr)
                *result = localResult;
            return true;
        }
        if (input.hasTexture() && !options.allowTextureLoss)
            return false;

        Eigen::Vector3d minimum = inputVertices.front().cast<double>();
        Eigen::Vector3d maximum = minimum;
        for (const Eigen::Vector3f& vertex : inputVertices)
        {
            minimum = minimum.cwiseMin(vertex.cast<double>());
            maximum = maximum.cwiseMax(vertex.cast<double>());
        }
        const double diagonalSquared = (maximum - minimum).squaredNorm();
        const double minDoubleArea = std::max(1e-15, diagonalSquared * 1e-12);
        const double minNormalDot = std::cos(
            options.maxNormalDeviationDegrees * 3.14159265358979323846 / 180.0);

        std::vector<WorkingVertex> vertices(inputVertices.size());
        const bool preserveColors = options.preserveVertexColors &&
                                    input.isEnableVColors() &&
                                    input.getVColors().size() == inputVertices.size();
        for (size_t vertexId = 0; vertexId < inputVertices.size(); ++vertexId)
        {
            vertices[vertexId].position = inputVertices[vertexId].cast<double>();
            if (preserveColors)
                vertices[vertexId].color = input.getVColors()[vertexId];
        }

        std::vector<WorkingFace> faces;
        faces.reserve(inputFaces.size());
        for (const BaseTriFace& inputFace : inputFaces)
        {
            WorkingFace face;
            for (int corner = 0; corner < 3; ++corner)
            {
                if (inputFace.vId_[corner] >= inputVertices.size())
                    return false;
                face.vertices[corner] = static_cast<int>(inputFace.vId_[corner]);
            }
            std::array<int, 3> sorted = face.vertices;
            std::sort(sorted.begin(), sorted.end());
            if (sorted[0] == sorted[1] || sorted[1] == sorted[2] ||
                !calculateFaceNormal(
                    face.vertices,
                    vertices,
                    -1,
                    Eigen::Vector3d::Zero(),
                    minDoubleArea,
                    face.normal))
            {
                return false;
            }

            const int faceId = static_cast<int>(faces.size());
            faces.push_back(face);
            for (int vertex : face.vertices)
                vertices[static_cast<size_t>(vertex)].incidentFaces.push_back(faceId);

            const Eigen::Vector3d& point = vertices[static_cast<size_t>(face.vertices[0])].position;
            Eigen::Vector4d plane;
            plane << face.normal, -face.normal.dot(point);
            const Eigen::Matrix4d faceQuadric = plane * plane.transpose();
            for (int vertex : face.vertices)
                vertices[static_cast<size_t>(vertex)].quadric += faceQuadric;
        }
        if (faces.empty())
            return false;

        requestedTarget = std::min(requestedTarget, faces.size());
        size_t activeFaceCount = faces.size();
        const size_t requestedThreadCount = std::min<size_t>(
            options.threadCount,
            static_cast<size_t>(std::numeric_limits<int>::max()));
        ThreadPool threadPool(static_cast<int>(requestedThreadCount));
        localResult.threadCountUsed = static_cast<size_t>(threadPool.currentThreadNum());
        const size_t configuredBatchSize = options.parallelBatchSize == 0
                                               ? localResult.threadCountUsed * 256
                                               : options.parallelBatchSize;
        const size_t batchSize = localResult.threadCountUsed > 1
                                     ? std::clamp<size_t>(configuredBatchSize, 1, vertices.size())
                                     : 1;

        std::priority_queue<EdgeCandidate> candidates;
        auto enqueueEdges = [&](const std::vector<std::pair<int, int>>& edges)
        {
            std::vector<EdgeCandidate> evaluated(edges.size());
            std::vector<uint8_t> valid(edges.size(), 0);
            threadPool.process(
                [&](uint64_t begin, uint64_t end)
                {
                    for (uint64_t index = begin; index < end; ++index)
                    {
                        const auto& edge = edges[static_cast<size_t>(index)];
                        valid[static_cast<size_t>(index)] = static_cast<uint8_t>(makeCandidate(
                            edge.first,
                            edge.second,
                            vertices,
                            faces,
                            options,
                            evaluated[static_cast<size_t>(index)]));
                    }
                },
                0,
                edges.size());
            for (size_t index = 0; index < edges.size(); ++index)
            {
                if (valid[index] != 0)
                    candidates.push(evaluated[index]);
            }
        };

        std::vector<std::pair<int, int>> initialEdges;
        {
            HalfEdgeTriMesh halfEdgeMesh;
            if (!halfEdgeMesh.build(input))
                return false;
            for (const HalfEdgeTriMesh::Vertex& vertex : halfEdgeMesh.vertices())
                vertices[vertex.sourceIndex].boundary = vertex.boundary;
            initialEdges.reserve(halfEdgeMesh.edgeCount());
            for (const HalfEdgeTriMesh::HalfEdge& halfEdge : halfEdgeMesh.halfEdges())
            {
                if (halfEdge.opposite != nullptr && halfEdge.index > halfEdge.opposite->index)
                    continue;
                int vertex0 = static_cast<int>(halfEdge.origin->sourceIndex);
                int vertex1 = static_cast<int>(halfEdge.destination()->sourceIndex);
                if (vertex0 > vertex1)
                    std::swap(vertex0, vertex1);
                initialEdges.emplace_back(vertex0, vertex1);
            }
        }
        enqueueEdges(initialEdges);
        initialEdges.clear();
        initialEdges.shrink_to_fit();

        std::vector<uint64_t> lockedVertices(vertices.size(), 0);
        uint64_t lockEpoch = 0;
        while (activeFaceCount > requestedTarget && !candidates.empty())
        {
            if (++lockEpoch == 0)
            {
                std::fill(lockedVertices.begin(), lockedVertices.end(), 0);
                ++lockEpoch;
            }

            std::vector<EdgeCandidate> batch;
            std::vector<std::vector<int>> changedVertices;
            std::vector<EdgeCandidate> deferred;
            batch.reserve(batchSize);
            changedVertices.reserve(batchSize);
            size_t plannedRemovedFaces = 0;
            while (!candidates.empty() && batch.size() < batchSize)
            {
                const EdgeCandidate candidate = candidates.top();
                candidates.pop();
                if (candidate.vertex0 < 0 || candidate.vertex1 < 0)
                    continue;
                const WorkingVertex& vertex0 = vertices[static_cast<size_t>(candidate.vertex0)];
                const WorkingVertex& vertex1 = vertices[static_cast<size_t>(candidate.vertex1)];
                if (!vertex0.active || !vertex1.active ||
                    vertex0.version != candidate.version0 ||
                    vertex1.version != candidate.version1)
                {
                    continue;
                }

                const std::vector<int> keepNeighbors =
                    collectNeighbors(candidate.vertex0, vertices, faces);
                const std::vector<int> removeNeighbors =
                    collectNeighbors(candidate.vertex1, vertices, faces);
                std::vector<int> affectedVertices = keepNeighbors;
                affectedVertices.insert(
                    affectedVertices.end(), removeNeighbors.begin(), removeNeighbors.end());
                affectedVertices.push_back(candidate.vertex0);
                affectedVertices.push_back(candidate.vertex1);
                std::sort(affectedVertices.begin(), affectedVertices.end());
                affectedVertices.erase(
                    std::unique(affectedVertices.begin(), affectedVertices.end()),
                    affectedVertices.end());

                bool conflicts = false;
                for (int vertex : affectedVertices)
                {
                    if (lockedVertices[static_cast<size_t>(vertex)] == lockEpoch)
                    {
                        conflicts = true;
                        break;
                    }
                }
                if (conflicts)
                {
                    deferred.push_back(candidate);
                    continue;
                }
                if (!canCollapse(
                        candidate,
                        vertices,
                        faces,
                        keepNeighbors,
                        removeNeighbors,
                        minDoubleArea,
                        minNormalDot))
                {
                    continue;
                }

                for (int vertex : affectedVertices)
                    lockedVertices[static_cast<size_t>(vertex)] = lockEpoch;
                batch.push_back(candidate);
                changedVertices.push_back(std::move(affectedVertices));
                plannedRemovedFaces += candidate.adjacentFaceCount;
                if (plannedRemovedFaces >= activeFaceCount - requestedTarget)
                    break;
            }
            for (const EdgeCandidate& candidate : deferred)
                candidates.push(candidate);
            if (batch.empty())
                break;

            std::vector<size_t> removedFaceCounts(batch.size(), 0);
            std::atomic<bool> collapseFailed(false);
            threadPool.process(
                [&](uint64_t begin, uint64_t end)
                {
                    for (uint64_t index = begin; index < end; ++index)
                    {
                        const size_t batchIndex = static_cast<size_t>(index);
                        removedFaceCounts[batchIndex] = collapseEdge(
                            batch[batchIndex],
                            vertices,
                            faces,
                            preserveColors,
                            minDoubleArea,
                            changedVertices[batchIndex]);
                        if (removedFaceCounts[batchIndex] == 0)
                            collapseFailed.store(true, std::memory_order_relaxed);
                    }
                },
                0,
                batch.size());
            if (collapseFailed.load(std::memory_order_relaxed))
                return false;

            size_t removedFaces = 0;
            for (size_t count : removedFaceCounts)
                removedFaces += count;
            if (removedFaces > activeFaceCount)
                return false;
            activeFaceCount -= removedFaces;
            localResult.collapsedEdgeCount += batch.size();

            if (options.preserveBoundary)
            {
                threadPool.process(
                    [&](uint64_t begin, uint64_t end)
                    {
                        for (uint64_t index = begin; index < end; ++index)
                        {
                            const size_t batchIndex = static_cast<size_t>(index);
                            if (batch[batchIndex].adjacentFaceCount != 1)
                                continue;
                            for (int vertex : changedVertices[batchIndex])
                            {
                                WorkingVertex& changedVertex = vertices[static_cast<size_t>(vertex)];
                                if (changedVertex.active)
                                    changedVertex.boundary = isBoundaryVertex(vertex, vertices, faces);
                            }
                        }
                    },
                    0,
                    changedVertices.size());
            }

            std::vector<std::pair<int, int>> changedEdges;
            changedEdges.reserve(changedVertices.size() * 48);
            for (const std::vector<int>& changedSet : changedVertices)
            {
                for (int changedVertex : changedSet)
                {
                    if (!vertices[static_cast<size_t>(changedVertex)].active)
                        continue;
                    const std::vector<int> neighbors =
                        collectNeighbors(changedVertex, vertices, faces);
                    for (int neighbor : neighbors)
                    {
                        int vertexA = changedVertex;
                        int vertexB = neighbor;
                        if (vertexA > vertexB)
                            std::swap(vertexA, vertexB);
                        changedEdges.emplace_back(vertexA, vertexB);
                    }
                }
            }
            std::sort(changedEdges.begin(), changedEdges.end());
            changedEdges.erase(std::unique(changedEdges.begin(), changedEdges.end()), changedEdges.end());
            enqueueEdges(changedEdges);
        }

        std::vector<int> vertexRemap(vertices.size(), -1);
        std::vector<Eigen::Vector3f> outputVertices;
        std::vector<Eigen::Vector3f> outputColors;
        std::vector<BaseTriFace> outputFaces;
        outputFaces.reserve(activeFaceCount);
        for (const WorkingFace& face : faces)
        {
            if (!face.active)
                continue;
            BaseTriFace outputFace;
            for (int corner = 0; corner < 3; ++corner)
            {
                const int oldVertex = face.vertices[corner];
                int& newVertex = vertexRemap[static_cast<size_t>(oldVertex)];
                if (newVertex < 0)
                {
                    newVertex = static_cast<int>(outputVertices.size());
                    outputVertices.push_back(vertices[static_cast<size_t>(oldVertex)].position.cast<float>());
                    if (preserveColors)
                        outputColors.push_back(vertices[static_cast<size_t>(oldVertex)].color);
                }
                outputFace.vId_[corner] = static_cast<uint32_t>(newVertex);
            }
            outputFaces.push_back(outputFace);
        }
        if (outputFaces.empty() || outputVertices.empty())
            return false;

        const bool keepFaceNormals = input.isEnableFNormals();
        const bool keepVertexNormals = input.isEnableVNormals();
        const bool keepFaceCenters = input.hasFCenters();
        output.reset();
        output.disableTexture();
        output.getTriUVs().clear();
        output.setVertexs(outputVertices);
        output.setFaces(outputFaces);
        if (preserveColors)
        {
            output.enableVColors();
            output.setVColors(outputColors);
        }
        if (keepFaceNormals || keepVertexNormals)
        {
            output.enableFNormals();
            output.calculateFNormals();
        }
        if (keepVertexNormals)
        {
            output.enableVNormals();
            output.calculateVNormals();
        }
        if (!keepFaceNormals && output.isEnableFNormals())
            output.disableFNormals();
        if (keepFaceCenters)
        {
            output.enableFCenters();
            output.calculateFCenters();
        }

        localResult.outputVertexCount = outputVertices.size();
        localResult.outputFaceCount = outputFaces.size();
        localResult.reachedTarget = outputFaces.size() <= requestedTarget;
        if (result != nullptr)
            *result = localResult;
        return true;
    }
}


