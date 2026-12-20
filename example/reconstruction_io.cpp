#include "IO/DataWin2D.h"
#include "IO/SimpleIO.h"

#include <filesystem>
#include <iostream>
#include <stdexcept>

using namespace COMMON_LYJ;

namespace
{
    void require(bool ok, const char* message)
    {
        if (!ok)
            throw std::runtime_error(message);
    }

    void checkPoses(const std::string& path)
    {
        for (const auto* text : {
                 "1 0 0\n0 1 0\n0 0 1\n-0.32 0 1\n",
                 "1 0 0\n0 1 0\n0 0 1\n-0.32\n0\n1\n",
                 "1 0 0 -0.32\n0 1 0 0\n0 0 1 1\n",
                 "1 0 0 0 1 0 0 0 1 -0.32 0 1\n"})
        {
            std::ofstream(path) << text;
            Pose3D pose;
            require(readT34(path, pose, PoseLayout::RotationThenTranslation), "read rig pose");
            require(pose.getR().isIdentity() && pose.gett().isApprox(Eigen::Vector3d(-0.32, 0, 1)),
                    "rig rotation or translation changed");
            require(writeT34(path, pose), "write pose");
            Pose3D restored;
            require(readT34(path, restored) && restored.getR().isApprox(pose.getR()) &&
                    restored.gett().isApprox(pose.gett()), "flat pose round trip");
        }
    }

    void checkCameras(const std::string& path)
    {
        const std::vector<double> intrinsics{500, 501, 320, 240};
        const std::vector<double> fisheye{310, 311, 320, 240, 0.01, -0.02, 0.03, -0.04};
        {
            std::ofstream output(path, std::ios::binary);
            const int header[] = {PINHOLE, 640, 480};
            output.write(reinterpret_cast<const char*>(header), sizeof(header));
            output.write(reinterpret_cast<const char*>(intrinsics.data()), 4 * sizeof(double));
            FisheyeCamera(640, 480, fisheye).write_binary(output);
            PinholeCamera(640, 480, intrinsics).write_binary(output);
        }
        std::ifstream input(path, std::ios::binary);
        for (const auto model : {PINHOLE, FISHEYE, PINHOLE})
        {
            const auto camera = CameraModule::read_binary_shared(input);
            require(camera && camera->getType() == model && camera->wide() == 640 &&
                    camera->height() == 480, "camera header");
            require(camera->parameters() == (model == PINHOLE ? intrinsics : fisheye),
                    "camera parameter layout");
        }
    }

    void checkMatches(const std::string& path)
    {
        Data2DPoint data;
        const int64_t forward = imagePair2Int64(0, 1);
        const int64_t reverse = imagePair2Int64Inv(0, 1);
        data.m_allPointMatches[reverse].emplace_back(7, 3);
        for (int pass = 0; pass < 2; ++pass)
        {
            {
                std::ofstream output(path, std::ios::binary);
                data.write_binary(output);
            }
            std::ifstream input(path, std::ios::binary);
            data.read_binary(input);
            require(input && data.m_allPointMatches.at(forward).at(0) == Mth(3, 7) &&
                    data.m_allPointMatches.at(reverse).at(0) == Mth(7, 3), "match orientation");
            require(data.m_allKPImgPairs.at(0).size() == 1 && data.m_allKPImgPairs.at(1).size() == 1,
                    "duplicate pair after saving both directions");
        }
    }
}

int main()
{
    const std::string path = "reconstruction_io_test.bin";
    try
    {
        checkPoses(path);
        checkCameras(path);
        checkMatches(path);
        std::filesystem::remove(path);
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
