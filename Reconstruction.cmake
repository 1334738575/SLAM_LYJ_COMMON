slam_shared_library(COMMON_LYJ
    base/Triangler.cpp
    common/BaseTriMesh.cpp
    common/Cloud.cpp
    common/CommonAlgorithm.cpp
    common/CompressedImage.cpp
    common/HalfEdgeTriMesh.cpp
    common/MeshSimplifier.cpp
    common/PointAlign.cpp
    common/PoseAlign.cpp
    common/PossionSolver.cpp
    common/projector.cpp
    common/RANSAC.cpp
    common/ThreadPool.cpp
    IO/DataWin2D.cpp
    IO/MeshIO.cpp
    IO/SimpleIO.cpp)
set_target_properties(COMMON_LYJ PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS OFF)
slam_headers(COMMON_LYJ
    base/Base.h base/CameraModule.h base/FisheyeGeometry.h base/Pose.h base/Triangler.h
    common/BaseTriMesh.h common/Cloud.h common/CommonAlgorithm.h common/CompressedImage.h
    common/HalfEdgeTriMesh.h common/Line.h common/MeshSimplifier.h common/Plane.h
    common/PointAlign.h common/PoseAlign.h common/PossionSolver.h common/projector.h
    common/RANSAC.h common/ThreadPool.h common/Timer.h
    IO/BaseIO2.h IO/DataWin2D.h IO/MeshIO.h IO/SimpleIO.h)
target_compile_definitions(COMMON_LYJ PUBLIC NOMINMAX PRIVATE SLAM_LYJ_API_EXPORTS)
target_link_libraries(COMMON_LYJ
    PUBLIC Eigen3::Eigen Threads::Threads opencv_core
    PRIVATE libjpeg-turbo::turbojpeg opencv_imgproc opencv_imgcodecs opencv_flann)
if(SLAM_LYJ_USE_MKL_PARDISO)
    target_compile_definitions(COMMON_LYJ PUBLIC EIGEN_USE_MKL_ALL SLAM_LYJ_USE_MKL_PARDISO=1)
    target_link_libraries(COMMON_LYJ PUBLIC MKL::MKL)
endif()
if(SLAM_LYJ_USE_CUDA_PROJECTOR)
    target_link_libraries(COMMON_LYJ PUBLIC CUDA_LYJ CUDA::cudart)
    target_compile_definitions(COMMON_LYJ PUBLIC COMMON_LYJ_USE_CUDA_PROJECTOR=1)
elseif(SLAM_LYJ_USE_VULKAN_PROJECTOR)
    target_link_libraries(COMMON_LYJ PRIVATE slam_vulkan)
    target_compile_definitions(COMMON_LYJ PUBLIC COMMON_LYJ_USE_VULKAN_PROJECTOR=1)
endif()
