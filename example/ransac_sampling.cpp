#include "common/RANSAC.h"

#include <iostream>
#include <vector>

int main()
{
    using Sample = std::vector<int>;
    const Sample data{10, 20, 30, 40, 50, 60};
    // Triangulation uses pairs, while pose alignment uses four observations.
    for (const int sampleSize : {2, 4})
    {
        COMMON_LYJ::RANSACWithInd<double, Sample> ransac(0.5, sampleSize, 8);
        ransac.setCallBack(
            [](const Sample&, const Sample& data, std::vector<double>& errors, std::vector<bool>& inliers) {
                errors.assign(data.size(), 0.0);
                inliers.assign(data.size(), true);
                return static_cast<int>(data.size());
            },
            [sampleSize](const Sample& sample, Sample& model) {
                model = sample;
                return static_cast<int>(sample.size()) == sampleSize;
            });

        Sample model, indices;
        std::vector<double> errors;
        std::vector<bool> inliers;
        if (ransac.run(data, errors, inliers, model, indices) != 1.0 ||
            static_cast<int>(indices.size()) != sampleSize || model.size() != indices.size())
        {
            std::cerr << "Unexpected RANSAC sample size for " << sampleSize << " observations\n";
            return 1;
        }
        for (int i = 0; i < sampleSize; ++i)
        {
            if (model[i] != data.at(indices[i]))
            {
                std::cerr << "Model was fitted with different indices from the reported sample\n";
                return 1;
            }
        }
    }
}
