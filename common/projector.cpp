#include "projector.h"

#include <algorithm>
#include <cmath>
#include <iostream>

#include <opencv2/imgproc.hpp>

#if COMMON_LYJ_PROJECTOR_BACKEND_VULKAN
#include <VulkanInclude.h>
#endif

namespace COMMON_LYJ
{
    namespace
    {
        constexpr double kVisibilityDepthThresholdToMeanEdgeRatio = 0.15;
        constexpr float kMinimumVisibilityDepthThreshold = 1e-6f;
        constexpr int kDepthEdgeErosionKernelSize = 10;
        constexpr int kDepthEdgeErosionIterations = 1;

        float estimateVisibilityDepthThreshold(const BaseTriMesh& mesh)
        {
            const std::vector<Eigen::Vector3f>& vertices = mesh.getVertexs();
            const std::vector<BaseTriFace>& faces = mesh.getFaces();
            double edgeLengthSum = 0.0;
            std::size_t validEdgeCount = 0;
            for (const BaseTriFace& face : faces)
            {
                for (int edge = 0; edge < 3; ++edge)
                {
                    const std::uint32_t vertexId0 = face.vId_[edge];
                    const std::uint32_t vertexId1 = face.vId_[(edge + 1) % 3];
                    if (vertexId0 >= vertices.size() || vertexId1 >= vertices.size())
                        continue;
                    const double edgeLength = static_cast<double>(
                        (vertices[vertexId1] - vertices[vertexId0]).norm());
                    if (!std::isfinite(edgeLength) || edgeLength <= 0.0)
                        continue;
                    edgeLengthSum += edgeLength;
                    ++validEdgeCount;
                }
            }

            if (validEdgeCount == 0)
                return kMinimumVisibilityDepthThreshold;
            const double meanEdgeLength = edgeLengthSum / static_cast<double>(validEdgeCount);
            const double threshold = meanEdgeLength * kVisibilityDepthThresholdToMeanEdgeRatio;
            if (!std::isfinite(threshold) || threshold <= 0.0)
                return kMinimumVisibilityDepthThreshold;
            return static_cast<float>(std::max(
                threshold, static_cast<double>(kMinimumVisibilityDepthThreshold)));
        }

        void erodeDepthEdges(ProBuffer& buffer)
        {
            if (buffer.depthsM.empty())
                return;

            cv::Mat validMask(buffer.depthsM.rows, buffer.depthsM.cols, CV_8UC1, cv::Scalar(0));
            for (int row = 0; row < buffer.depthsM.rows; ++row)
            {
                const float* depthRow = buffer.depthsM.ptr<float>(row);
                uchar* maskRow = validMask.ptr<uchar>(row);
                for (int col = 0; col < buffer.depthsM.cols; ++col)
                {
                    const float depth = depthRow[col];
                    if (std::isfinite(depth) && depth > kMinimumVisibilityDepthThreshold &&
                        depth < std::numeric_limits<float>::max() * 0.5f)
                    {
                        maskRow[col] = 255;
                    }
                }
            }

            cv::Mat erodedMask;
            const cv::Mat kernel = cv::getStructuringElement(
                cv::MORPH_RECT,
                cv::Size(kDepthEdgeErosionKernelSize, kDepthEdgeErosionKernelSize));
            cv::erode(
                validMask,
                erodedMask,
                kernel,
                cv::Point(-1, -1),
                kDepthEdgeErosionIterations);

            for (int row = 0; row < buffer.depthsM.rows; ++row)
            {
                float* depthRow = buffer.depthsM.ptr<float>(row);
                const uchar* maskRow = erodedMask.ptr<uchar>(row);
                for (int col = 0; col < buffer.depthsM.cols; ++col)
                {
                    if (maskRow[col] != 0)
                        continue;
                    depthRow[col] = std::numeric_limits<float>::quiet_NaN();
                    const size_t index = static_cast<size_t>(row) *
                        static_cast<size_t>(buffer.depthsM.cols) + static_cast<size_t>(col);
                    if (index < buffer.fIds.size())
                        buffer.fIds[index] = UINT32_MAX;
                }
            }
        }
    }

    Projector::Projector(BaseTriMesh* mesh, PinholeCamera* camera, int threadNum)
        : Projector(mesh, static_cast<CameraModule*>(camera), threadNum)
    {
    }

    bool Projector::valid() const
    {
#if COMMON_LYJ_PROJECTOR_BACKEND_CUDA
		return proHandle_ != nullptr;
#elif COMMON_LYJ_PROJECTOR_BACKEND_VULKAN
		return proHandle_ != nullptr && !proCaches_.empty() && proCaches_[0] != nullptr;
#else
		return false;
#endif
    }

    Projector::Projector(BaseTriMesh* mesh, CameraModule* camera, int threadNum)
        : btm_(mesh), cam_(camera), threadNum_(threadNum)
    {
		btm_->enableFCenters();
		btm_->calculateFCenters();
		btm_->enableFNormals();
		btm_->calculateFNormals();
		// Pinhole: fx,fy,cx,cy. Fisheye: fx,fy,cx,cy,k1..k4 (same layout the
		// CUDA/Vulkan fisheye projection shaders expect).
		const bool fisheye = camera->getType() == COMMON_LYJ::FISHEYE;
		const std::size_t paramCount = fisheye ? 8 : 4;
		std::vector<float> camParams(paramCount, 0.0f);
		const std::vector<double>& camValues = camera->parameters();
		for (std::size_t i = 0; i < paramCount && i < camValues.size(); ++i)
			camParams[i] = static_cast<float>(camValues[i]);
		int w = camera->wide();
		int h = camera->height();
#if COMMON_LYJ_PROJECTOR_BACKEND_CUDA
		proHandle_ = CUDA_LYJ::initProjector(btm_->getVertexs()[0].data(), btm_->getVn(), btm_->getFCenters()[0].data(), btm_->getFNormals()[0].data(), btm_->getFaces()[0].vId_, btm_->getFn(), camParams.data(), w, h,
			fisheye ? CUDA_LYJ::CameraModel::Fisheye : CUDA_LYJ::CameraModel::Pinhole);
		proCaches_.resize(threadNum_);
#elif COMMON_LYJ_PROJECTOR_BACKEND_VULKAN
		meshMin_.setConstant(std::numeric_limits<float>::max());
		meshMax_.setConstant(std::numeric_limits<float>::lowest());
		for (const Eigen::Vector3f& vertex : btm_->getVertexs())
		{
			meshMin_ = meshMin_.cwiseMin(vertex);
			meshMax_ = meshMax_.cwiseMax(vertex);
		}
		proHandle_ = LYJ_VK::initProjectorVK(
			btm_->getVertexs()[0].data(), btm_->getVn(),
			btm_->getFCenters()[0].data(), btm_->getFNormals()[0].data(),
			btm_->getFaces()[0].vId_, btm_->getFn(), camParams.data(), w, h,
			fisheye ? LYJ_VK::CameraModel::Fisheye : LYJ_VK::CameraModel::Pinhole);
		proCaches_.assign(static_cast<size_t>(threadNum_), nullptr);
		const unsigned int queue_count = LYJ_VK::getProjectorVKQueueCount(proHandle_);
		for (int i = 0; i < threadNum_ && queue_count > 0; ++i)
		{
			proCaches_[static_cast<size_t>(i)] =
				LYJ_VK::initProjectorVKCache(proHandle_, static_cast<unsigned int>(i) % queue_count);
		}
#endif
		pBuffers_.resize(threadNum_);
		const float visibility_depth_threshold = estimateVisibilityDepthThreshold(*btm_);
		std::cout << "[projector] visibility depth threshold="
			<< visibility_depth_threshold << " (0.15 x mean mesh edge length)\n";
		for (int i = 0; i < threadNum_; ++i)
		{
#if COMMON_LYJ_PROJECTOR_BACKEND_CUDA
			proCaches_[i].init(btm_->getVn(), btm_->getFn(), w, h);
#endif
			pBuffers_[i].init(w, h, btm_);
			pBuffers_[i].detDTh = visibility_depth_threshold;
		}
    }

	Projector::~Projector()
	{
#if COMMON_LYJ_PROJECTOR_BACKEND_CUDA
		if (proHandle_)
			CUDA_LYJ::release(proHandle_);
		proHandle_ = nullptr;
#elif COMMON_LYJ_PROJECTOR_BACKEND_VULKAN
		for (void* cache : proCaches_)
		{
			if (cache)
				LYJ_VK::releaseProjectorVKCache(cache);
		}
		proCaches_.clear();
		if (proHandle_)
			LYJ_VK::releaseVK(proHandle_);
		proHandle_ = nullptr;
#endif
	}

    ProBuffer* Projector::project(const Pose3D& Tcw, int i)
    {
		pBuffers_[i].updateTcw(Tcw);
#if COMMON_LYJ_PROJECTOR_BACKEND_CUDA
		CUDA_LYJ::project(proHandle_, proCaches_[i], pBuffers_[i].Tcw.data(), (float*)pBuffers_[i].depthsM.data, pBuffers_[i].fIds.data(), pBuffers_[i].allVisiblePIds.data(), pBuffers_[i].allVisibleFIds.data(), pBuffers_[i].minD, pBuffers_[i].maxD, pBuffers_[i].csTh, pBuffers_[i].detDTh);
#elif COMMON_LYJ_PROJECTOR_BACKEND_VULKAN
		if (proHandle_ && proCaches_[static_cast<size_t>(i)])
		{
			float max_depth = pBuffers_[i].maxD;
			if (!std::isfinite(max_depth) ||
				max_depth >= std::numeric_limits<float>::max() * 0.5f)
			{
				max_depth = pBuffers_[i].Tcw(2, 3);
				for (int axis = 0; axis < 3; ++axis)
				{
					const float coefficient = pBuffers_[i].Tcw(2, axis);
					max_depth += std::max(
						coefficient * meshMin_(axis),
						coefficient * meshMax_(axis));
				}
				max_depth = std::max(
					pBuffers_[i].minD * 2.0f,
					max_depth * 1.01f + 1.0f);
			}
			LYJ_VK::projectVK(
				proHandle_, proCaches_[static_cast<size_t>(i)], pBuffers_[i].Tcw.data(),
				reinterpret_cast<float*>(pBuffers_[i].depthsM.data), pBuffers_[i].fIds.data(),
				pBuffers_[i].allVisiblePIds.data(), pBuffers_[i].allVisibleFIds.data(),
				pBuffers_[i].minD, max_depth, pBuffers_[i].csTh, pBuffers_[i].detDTh);
		}
		else
		{
			pBuffers_[i].depthsM.setTo(std::numeric_limits<float>::quiet_NaN());
			std::fill(pBuffers_[i].fIds.begin(), pBuffers_[i].fIds.end(), UINT32_MAX);
			std::fill(pBuffers_[i].allVisiblePIds.begin(), pBuffers_[i].allVisiblePIds.end(), 0);
			std::fill(pBuffers_[i].allVisibleFIds.begin(), pBuffers_[i].allVisibleFIds.end(), 0);
		}
#else
		static bool warned = false;
		if (!warned) {
			std::cerr << "No mesh projector backend is enabled; mesh depth projection will be empty.\n";
			warned = true;
		}
		pBuffers_[i].depthsM.setTo(std::numeric_limits<float>::quiet_NaN());
		std::fill(pBuffers_[i].fIds.begin(), pBuffers_[i].fIds.end(), UINT32_MAX);
		std::fill(pBuffers_[i].allVisiblePIds.begin(), pBuffers_[i].allVisiblePIds.end(), 0);
		std::fill(pBuffers_[i].allVisibleFIds.begin(), pBuffers_[i].allVisibleFIds.end(), 0);
#endif
        erodeDepthEdges(pBuffers_[i]);
        return &pBuffers_[i];
    }

	ProBuffer* Projector::projectVisibleFaces(const Pose3D& Tcw, int i)
	{
		if (i < 0 || i >= static_cast<int>(pBuffers_.size()))
			return nullptr;
		ProBuffer* buffer = &pBuffers_[static_cast<size_t>(i)];
		buffer->updateTcw(Tcw);
#if COMMON_LYJ_PROJECTOR_BACKEND_VULKAN
		if (proHandle_ && proCaches_[static_cast<size_t>(i)])
		{
			float max_depth = buffer->maxD;
			if (!std::isfinite(max_depth) ||
				max_depth >= std::numeric_limits<float>::max() * 0.5f)
			{
				max_depth = buffer->Tcw(2, 3);
				for (int axis = 0; axis < 3; ++axis)
				{
					const float coefficient = buffer->Tcw(2, axis);
					max_depth += std::max(
						coefficient * meshMin_(axis),
						coefficient * meshMax_(axis));
				}
				max_depth = std::max(
					buffer->minD * 2.0f,
					max_depth * 1.01f + 1.0f);
			}
			// VisibleFaces-only output: the GPU still renders the mesh depth /
			// face images, but only the face-visible flags are copied to the host.
			LYJ_VK::projectVK(proHandle_, proCaches_[static_cast<size_t>(i)],
				buffer->Tcw.data(), nullptr, nullptr, nullptr,
				buffer->allVisibleFIds.data(), buffer->minD, max_depth,
				buffer->csTh, buffer->detDTh);
		}
		else
		{
			std::fill(buffer->allVisibleFIds.begin(), buffer->allVisibleFIds.end(), 0);
		}
#elif COMMON_LYJ_PROJECTOR_BACKEND_CUDA
		if (proHandle_)
		{
			// VisibleFaces-only output: the CUDA projector still rasterizes
			// depth / faceId for occlusion, but only the face flags are copied
			// back to the host.
			CUDA_LYJ::project(proHandle_, proCaches_[static_cast<size_t>(i)],
				buffer->Tcw.data(), nullptr, nullptr, nullptr,
				buffer->allVisibleFIds.data(), buffer->minD, buffer->maxD,
				buffer->csTh, buffer->detDTh);
		}
		else
		{
			std::fill(buffer->allVisibleFIds.begin(), buffer->allVisibleFIds.end(), 0);
		}
#else
		std::fill(buffer->allVisibleFIds.begin(), buffer->allVisibleFIds.end(), 0);
#endif
		return buffer;
	}

	ProBuffer* Projector::projectSparse(const Pose3D& Tcw, int i,
		const std::vector<uint32_t>* faceIds,
		const std::vector<int>& pixelIndices,
		std::vector<float>& outDepths,
		std::vector<unsigned int>& outIds)
	{
		if (i < 0 || i >= static_cast<int>(pBuffers_.size()))
			return nullptr;
		ProBuffer* buffer = &pBuffers_[static_cast<size_t>(i)];
		buffer->updateTcw(Tcw);
		outDepths.assign(pixelIndices.size(), std::numeric_limits<float>::max());
		outIds.assign(pixelIndices.size(), std::numeric_limits<unsigned int>::max());
#if COMMON_LYJ_PROJECTOR_BACKEND_VULKAN
		if (proHandle_ && proCaches_[static_cast<size_t>(i)])
		{
			float max_depth = buffer->maxD;
			if (!std::isfinite(max_depth) ||
				max_depth >= std::numeric_limits<float>::max() * 0.5f)
			{
				max_depth = buffer->Tcw(2, 3);
				for (int axis = 0; axis < 3; ++axis)
				{
					const float coefficient = buffer->Tcw(2, axis);
					max_depth += std::max(
						coefficient * meshMin_(axis),
						coefficient * meshMax_(axis));
				}
				max_depth = std::max(
					buffer->minD * 2.0f,
					max_depth * 1.01f + 1.0f);
			}
			std::vector<uint32_t> faceCopy;
			if (faceIds != nullptr)
				faceCopy = *faceIds;
			LYJ_VK::projectVKPoints(proHandle_, proCaches_[static_cast<size_t>(i)],
				buffer->Tcw.data(), pixelIndices.data(), static_cast<int>(pixelIndices.size()),
				outDepths.data(), outIds.data(), buffer->minD, max_depth, buffer->csTh,
				buffer->detDTh, faceIds != nullptr ? &faceCopy : nullptr);
		}
#elif COMMON_LYJ_PROJECTOR_BACKEND_CUDA
		if (proHandle_ && !pixelIndices.empty())
		{
			const long long pixelCount =
				static_cast<long long>(buffer->w) * static_cast<long long>(buffer->h);
			std::vector<int2> pixels(pixelIndices.size());
			for (size_t k = 0; k < pixelIndices.size(); ++k)
			{
				const long long index = pixelIndices[k];
				if (index >= 0 && index < pixelCount)
				{
					pixels[k] = make_int2(static_cast<int>(index % buffer->w),
						static_cast<int>(index / buffer->w));
				}
				else
				{
					pixels[k] = make_int2(-1, -1);
				}
			}
			std::vector<CUDA_LYJ::DepthID2> samples(pixelIndices.size());
			CUDA_LYJ::projectKeypoints(proHandle_, proCaches_[static_cast<size_t>(i)],
				buffer->Tcw.data(), pixels.data(), static_cast<unsigned int>(pixels.size()),
				samples.data(), buffer->minD, buffer->maxD, buffer->csTh, faceIds, true);
			for (size_t k = 0; k < samples.size(); ++k)
			{
				outDepths[k] = samples[k].depth;
				outIds[k] = samples[k].fid;
			}
		}
#else
		(void)faceIds;
#endif
		return buffer;
	}
}
