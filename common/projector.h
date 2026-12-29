#ifndef COMMON_LYJ_PROJECTOR_H
#define COMMON_LYJ_PROJECTOR_H

#include "base/CameraModule.h"
#include "base/Pose.h"
#include "common/BaseTriMesh.h"

#include <cstdint>
#include <limits>
#include <vector>

#if defined(COMMON_LYJ_USE_CUDA_PROJECTOR) && COMMON_LYJ_USE_CUDA_PROJECTOR
#define COMMON_LYJ_PROJECTOR_BACKEND_CUDA 1
#else
#define COMMON_LYJ_PROJECTOR_BACKEND_CUDA 0
#endif

#if !COMMON_LYJ_PROJECTOR_BACKEND_CUDA && \
	defined(COMMON_LYJ_USE_VULKAN_PROJECTOR) && COMMON_LYJ_USE_VULKAN_PROJECTOR
#define COMMON_LYJ_PROJECTOR_BACKEND_VULKAN 1
#else
#define COMMON_LYJ_PROJECTOR_BACKEND_VULKAN 0
#endif

#if COMMON_LYJ_PROJECTOR_BACKEND_CUDA
#include <CUDAInclude.h>
#endif

namespace COMMON_LYJ
{
	struct ProBuffer
	{
		ProBuffer() {}
		ProBuffer(const int& _w, const int& _h, COMMON_LYJ::BaseTriMesh* _btmPtr, const float& _minD = 0.01f, const float& _maxD = FLT_MAX, const float& _csTh = 0.5f, const float& _detDTh = 0.01f)
		{
			init(_w, _h, _btmPtr, _minD, _maxD, _csTh, _detDTh);
		}
		void updateTcw(const COMMON_LYJ::Pose3D& _Tcw)
		{
			_Tcw.getMatrix34f(Tcw);
		}

		void init(const int& _w, const int& _h, COMMON_LYJ::BaseTriMesh* _btmPtr, const float& _minD = 0.01f, const float& _maxD = FLT_MAX, const float& _csTh = 0.5f, const float& _detDTh = 0.01f)
		{
			w = _w;
			h = _h;
			btmPtr = _btmPtr;
			minD = _minD;
			maxD = _maxD;
			csTh = _csTh;
			detDTh = _detDTh;
			depthsM = cv::Mat(h, w, CV_32FC1);
			fIds.assign(w * h, UINT32_MAX);
			allVisiblePIds.assign(_btmPtr->getVn(), 0);
			allVisibleFIds.assign(_btmPtr->getFn(), 0);
		}

		int w = 0;
		int h = 0;
		COMMON_LYJ::BaseTriMesh* btmPtr = nullptr;
		Eigen::Matrix<float, 3, 4> Tcw;
		cv::Mat depthsM;
		std::vector<uint> fIds;
		std::vector<char> allVisiblePIds;
		std::vector<char> allVisibleFIds;
		float minD = 0.01f;
		float maxD = FLT_MAX;
		float csTh = 0.5f;
		float detDTh = 0.01f;

	};

    class SLAM_LYJ_API Projector
    {
    public:
        Projector() = default;
        Projector(BaseTriMesh* mesh, PinholeCamera* camera, int threadNum=1);
        // Camera-model aware overload: the CUDA/Vulkan backends also project
        // fisheye cameras (fx,fy,cx,cy,k1..k4).
        Projector(BaseTriMesh* mesh, CameraModule* camera, int threadNum=1);
        // True when a GPU projector handle/cache was actually created.
        bool valid() const;
		~Projector();
		// CUDA_LYJ::ProjectorCache is non-copyable; explicitly delete the copy
		// operations (otherwise MSVC dllexport instantiates the implicit
		// Projector::operator= and the CUDA build fails on the deleted
		// ProjectorCache copy-assignment).
		Projector(const Projector&) = delete;
		Projector& operator=(const Projector&) = delete;

		ProBuffer* project(const Pose3D& Tcw, int i);
		// Sparse projection for the texture-mesh joint optimizer: project only
		// the given face subset (nullptr = all faces) and return depth / faceId
		// only for the requested image pixel indices (row * width + column).
		ProBuffer* projectSparse(const Pose3D& Tcw, int i,
			const std::vector<uint32_t>* faceIds,
			const std::vector<int>& pixelIndices,
			std::vector<float>& outDepths,
			std::vector<unsigned int>& outIds);
		// Lightweight visible-face query for keyframe selection: renders the
		// mesh with the given pose but returns only the visible-face flags
		// (buffer->allVisibleFIds), without the depth / faceId image readback.
		ProBuffer* projectVisibleFaces(const Pose3D& Tcw, int i);
		// Last projection buffer of thread i (depths / fIds / size).
		const ProBuffer* lastBuffer(int i) const
		{
			return (i >= 0 && i < static_cast<int>(pBuffers_.size()))
				? &pBuffers_[static_cast<size_t>(i)] : nullptr;
		}

    private:
        BaseTriMesh* btm_ = nullptr;
        CameraModule* cam_ = nullptr;
#if COMMON_LYJ_PROJECTOR_BACKEND_CUDA
		CUDA_LYJ::ProHandle proHandle_ = nullptr;
		std::vector<CUDA_LYJ::ProjectorCache> proCaches_;
#elif COMMON_LYJ_PROJECTOR_BACKEND_VULKAN
		void* proHandle_ = nullptr;
		std::vector<void*> proCaches_;
		Eigen::Vector3f meshMin_ = Eigen::Vector3f::Zero();
		Eigen::Vector3f meshMax_ = Eigen::Vector3f::Zero();
#endif
		std::vector<ProBuffer> pBuffers_;
		int threadNum_ = 1;
	};
}

#endif // COMMON_LYJ_PROJECTOR_H
