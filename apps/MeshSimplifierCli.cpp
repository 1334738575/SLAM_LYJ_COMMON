#include "IO/MeshIO.h"
#include "common/MeshSimplifier.h"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>

int main(int argc, char** argv)
{
    if (argc != 4 && argc != 5)
    {
        std::cerr << "Usage: mesh_simplifier <input.ply|input.stl|input.obj> "
                     "<output.ply> <target-ratio> [threads]\n";
        return 2;
    }

    const std::filesystem::path inputPath(argv[1]);
    const std::filesystem::path outputPath(argv[2]);
    double targetRatio = 0.0;
    try
    {
        size_t parsedLength = 0;
        targetRatio = std::stod(argv[3], &parsedLength);
        if (parsedLength != std::string(argv[3]).size() ||
            !std::isfinite(targetRatio) || targetRatio <= 0.0 || targetRatio > 1.0)
        {
            throw std::invalid_argument("ratio out of range");
        }
    }
    catch (const std::exception&)
    {
        std::cerr << "target-ratio must be in the range (0, 1].\n";
        return 2;
    }

    if (!std::filesystem::is_regular_file(inputPath))
    {
        std::cerr << "Input mesh does not exist: " << inputPath.string() << '\n';
        return 1;
    }

    COMMON_LYJ::BaseTriMesh input;
    if (!COMMON_LYJ::readMeshAuto(inputPath.string(), input) ||
        input.getVn() <= 0 || input.getFn() <= 0)
    {
        std::cerr << "Failed to read a non-empty triangle mesh.\n";
        return 1;
    }

    COMMON_LYJ::MeshSimplifyOptions options;
    options.targetRatio = targetRatio;
    if (argc == 5)
    {
        try
        {
            size_t parsedLength = 0;
            const unsigned long long threadCount = std::stoull(argv[4], &parsedLength);
            if (parsedLength != std::string(argv[4]).size() || threadCount == 0)
                throw std::invalid_argument("invalid thread count");
            options.threadCount = static_cast<size_t>(threadCount);
        }
        catch (const std::exception&)
        {
            std::cerr << "threads must be a positive integer.\n";
            return 2;
        }
    }
    COMMON_LYJ::MeshSimplifyResult result;
    COMMON_LYJ::BaseTriMesh output;
    const auto start = std::chrono::steady_clock::now();
    if (!COMMON_LYJ::simplifyMesh(input, output, options, &result))
    {
        std::cerr << "Mesh simplification failed.\n";
        return 1;
    }

    const std::filesystem::path parentPath = outputPath.parent_path();
    if (!parentPath.empty())
    {
        std::error_code error;
        std::filesystem::create_directories(parentPath, error);
        if (error)
        {
            std::cerr << "Failed to create output directory: " << error.message() << '\n';
            return 1;
        }
    }
    COMMON_LYJ::writePLYMesh(outputPath.string(), output);
    if (!std::filesystem::is_regular_file(outputPath))
    {
        std::cerr << "Failed to write output mesh.\n";
        return 1;
    }

    const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
    std::cout << "Simplified " << result.inputVertexCount << " vertices / "
              << result.inputFaceCount << " faces to " << result.outputVertexCount
              << " vertices / " << result.outputFaceCount << " faces in "
              << elapsed.count() << " seconds using " << result.threadCountUsed
              << " thread(s).\n"
              << "Output: " << outputPath.string() << '\n';
    return result.reachedTarget ? 0 : 3;
}
