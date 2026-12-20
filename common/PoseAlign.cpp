#include "PoseAlign.h"
#include "common/RANSAC.h"

#include <algorithm>

Eigen::Vector3d CameraCenterFromW2C(const PoseW2C& p) {
    return -p.Rcw.transpose() * p.tcw;
}

bool AlignWorldToCameraPosesSim3WithInd(const std::vector<PoseW2C>& A,
    const std::vector<PoseW2C>& B, const std::vector<int>& inds, Sim3Alignment& X) {
    if (A.size() != B.size() || A.empty() || inds.empty()) {
        throw std::runtime_error("Input pose sets must have same non-zero size.");
    }

    const int n = static_cast<int>(inds.size());

    Eigen::Vector3d meanA = Eigen::Vector3d::Zero();
    Eigen::Vector3d meanB = Eigen::Vector3d::Zero();
    std::vector<Eigen::Vector3d> CA(n), CB(n);

    for (int i = 0; i < n; ++i) {
        CA[i] = CameraCenterFromW2C(A[inds[i]]);
        CB[i] = CameraCenterFromW2C(B[inds[i]]);
        meanA += CA[i];
        meanB += CB[i];
    }
    meanA /= double(n);
    meanB /= double(n);

    Eigen::Matrix3d M = Eigen::Matrix3d::Zero();
    double denom = 0.0;

    for (int i = 0; i < n; ++i) {
        Eigen::Vector3d xa = CA[i] - meanA;
        Eigen::Vector3d yb = CB[i] - meanB;
        M += yb * xa.transpose();
        denom += xa.squaredNorm();
    }

    if (denom < 1e-15) {
        return false;
    }

    Eigen::JacobiSVD<Eigen::Matrix3d> svd(
        M, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d U = svd.matrixU();
    Eigen::Matrix3d V = svd.matrixV();

    Eigen::Matrix3d R = U * V.transpose();
    if (R.determinant() < 0.0) {
        Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
        D(2, 2) = -1.0;
        R = U * D * V.transpose();
    }

    double numer = 0.0;
    for (int i = 0; i < n; ++i) {
        numer += (CB[i] - meanB).dot(R * (CA[i] - meanA));
    }

    double s = numer / denom;
    Eigen::Vector3d t = meanB - s * R * meanA;
    if (!std::isfinite(s) || s <= 0.0 || !R.allFinite() || !t.allFinite()) {
        return false;
    }

    X = { s, R, t };
    return true;
}
Sim3Alignment AlignWorldToCameraPosesSim3(const std::vector<PoseW2C>& A,
    const std::vector<PoseW2C>& B)
{
    std::vector<int> inds(A.size());
    for (int i = 0; i < A.size(); ++i)
    {
        inds[i] = i;
    }
    Sim3Alignment X;
    AlignWorldToCameraPosesSim3WithInd(A, B, inds, X);
    return X;
}

double CameraCenterRMSEOne(const PoseW2C& A,
    const PoseW2C& B,
    const Sim3Alignment& X) {
    Eigen::Vector3d ca = CameraCenterFromW2C(A);
    Eigen::Vector3d cb = CameraCenterFromW2C(B);
    Eigen::Vector3d ca2 = X.scale * X.R * ca + X.t;
    return (ca2 - cb).squaredNorm();
}
double CameraCenterRMSE(const std::vector<PoseW2C>& A,
    const std::vector<PoseW2C>& B,
    const Sim3Alignment& X) {
    double err2 = 0.0;
    for (size_t i = 0; i < A.size(); ++i) {
        err2 += CameraCenterRMSEOne(A[i], B[i], X);
    }
    return std::sqrt(err2 / double(A.size()));
}

PoseW2C TransformW2CPose(const Sim3Alignment& X, const PoseW2C& A)
{
    PoseW2C B;
    B.Rcw = A.Rcw * X.R.transpose();
    B.tcw = X.scale * A.tcw - B.Rcw * X.t;
    return B;
}

bool alignPose(const std::vector<COMMON_LYJ::Pose3D>& TcwsRef, std::vector<COMMON_LYJ::Pose3D>& Tcws, std::vector<Eigen::Vector3f>* Pws)
{
    int sz = TcwsRef.size();
    if (Tcws.size() != sz)
        return false;

    std::vector<PoseW2C> A(sz), B(sz);

    for (int i = 0; i < sz; ++i) {
        A[i].Rcw = Tcws[i].getR();
        A[i].tcw = Tcws[i].gett();

        B[i].Rcw = TcwsRef[i].getR();
        B[i].tcw = TcwsRef[i].gett();
    }

    Sim3Alignment X = AlignWorldToCameraPosesSim3(A, B);//T_wb_wa, T_c_wa, T_c_wb: T_c_wb = T_c_wa * T_wa_wb

    for (int i = 0; i < sz; ++i)
    {
        PoseW2C tmp = TransformW2CPose(X, A[i]);
        Tcws[i].setR(tmp.Rcw);
        Tcws[i].sett(tmp.tcw);
    }

    if (Pws)
    {
        int pSize = Pws->size();
        float sss = X.scale;
        Eigen::Matrix3f R = X.R.cast<float>();
        Eigen::Vector3f t = X.t.cast<float>();
        for (int i = 0; i < pSize; ++i)
        {
            Eigen::Vector3f ptmp = sss * R * Pws->at(i) + t;
            Pws->at(i) = ptmp;
        }
    }

    std::cout << "scale = " << X.scale << "\n";
    std::cout << "R =\n" << X.R << "\n";
    std::cout << "t = " << X.t.transpose() << "\n";
    std::cout << "camera center RMSE = " << CameraCenterRMSE(A, B, X) << "\n";

    return true;
}

bool alignPoseRANSAC(const std::vector<COMMON_LYJ::Pose3D>& TcwsRef, std::vector<COMMON_LYJ::Pose3D>& Tcws, std::vector<Eigen::Vector3f>* Pws)
{
    return alignPoseRANSAC(TcwsRef, Tcws, Pws, false);
}

bool alignPoseRANSAC(const std::vector<COMMON_LYJ::Pose3D>& TcwsRef,
    std::vector<COMMON_LYJ::Pose3D>& Tcws, std::vector<Eigen::Vector3f>* Pws, bool refineInliers)
{
    int sz = TcwsRef.size();
    if (Tcws.size() != sz || sz < 4)
        return false;
    std::vector<PoseW2C> A(sz), B(sz);
    std::vector<int> inds;
    inds.reserve(sz);

    for (int i = 0; i < sz; ++i) {
        A[i].Rcw = Tcws[i].getR();
        A[i].tcw = Tcws[i].gett();

        B[i].Rcw = TcwsRef[i].getR();
        B[i].tcw = TcwsRef[i].gett();
        inds.push_back(i);
    }

    typedef double ERRORTYPE;
    typedef Sim3Alignment MODULE;
    std::vector<ERRORTYPE> errs;
    std::vector<bool> bInlines;
    Sim3Alignment X;
    if (!AlignWorldToCameraPosesSim3WithInd(A, B, inds, X)) {
        return false;
    }
    const double initial_rmse = CameraCenterRMSE(A, B, X);
    std::vector<double> initialErrs;
    initialErrs.reserve(sz);
    for (int i = 0; i < sz; ++i) {
        initialErrs.push_back(CameraCenterRMSEOne(A[i], B[i], X));
    }
    std::nth_element(initialErrs.begin(), initialErrs.begin() + initialErrs.size() / 2, initialErrs.end());
    const double median_initial_err_sq = initialErrs[initialErrs.size() / 2];
    const double inlier_threshold_sq = 1000;// std::max(10.0 * 10.0, median_initial_err_sq * 9.0);
    std::cout << "inlier_threshold_sq " << inlier_threshold_sq << std::endl;
    auto funcCalError = [&](const MODULE& mdl, const std::vector<int>& datas, std::vector<ERRORTYPE>& errs, std::vector<bool>& bInls) ->int
        {
            int dSz = datas.size();
            errs.assign(dSz, 0);
            bInls.assign(dSz, false);
            int cnt = 0;
            for (size_t i = 0; i < dSz; ++i)
            {
                errs[i] = CameraCenterRMSEOne(A[datas[i]], B[datas[i]], mdl);
                if (errs[i] < inlier_threshold_sq)
                {
                    bInls[i] = true;
                    ++cnt;
                }
            }
            return cnt;
        };
    auto funcCalModule = [&](const std::vector<int>& samples, MODULE& mdl)->bool
        {
            return AlignWorldToCameraPosesSim3WithInd(A, B, samples, mdl);
        };

    std::vector<int> bestSample;
    COMMON_LYJ::RANSACWithInd<ERRORTYPE, MODULE> ransac(0.2, 4, INT_MAX, 0.99, 0.1);
    ransac.setCallBack(funcCalError, funcCalModule);
    const double r = ransac.run(inds, errs, bInlines, X, bestSample);
    if (r < 0.1) {
        std::cout << "[pose-align] low ransac ratio=" << r
            << ", fallback to all-pose sim3. initial_rmse=" << initial_rmse << "\n";
        return false;
    }

    if (refineInliers)
    {
        // RANSAC returns a minimal sample. Refit the similarity on its consensus
        // set before applying it to both camera poses and the point cloud.
        std::vector<int> inliers;
        for (int i = 0; i < sz; ++i)
            if (bInlines[i])
                inliers.push_back(i);
        Sim3Alignment refined;
        if (inliers.size() > bestSample.size() &&
            AlignWorldToCameraPosesSim3WithInd(A, B, inliers, refined))
        {
            std::vector<double> refinedErrors;
            std::vector<bool> refinedMask;
            const int count = funcCalError(refined, inds, refinedErrors, refinedMask);
            if (count >= static_cast<int>(inliers.size()))
            {
                X = refined;
                errs.swap(refinedErrors);
                bInlines.swap(refinedMask);
            }
        }
    }

    const int bestInlierCount = static_cast<int>(std::count(bInlines.begin(), bInlines.end(), true));
    double bestInlierError = 0.0;
    for (size_t i = 0; i < errs.size(); ++i) {
        if (bInlines[i])
            bestInlierError += errs[i];
    }
    std::cout << "[pose-align] ransac_inliers=" << bestInlierCount << "/" << sz
              << ", inlier_rmse="
              << std::sqrt(bestInlierError / std::max(1, bestInlierCount)) << "\n";

    for (int i = 0; i < sz; ++i)
    {
        PoseW2C tmp = TransformW2CPose(X, A[i]);
        Tcws[i].setR(tmp.Rcw);
        Tcws[i].sett(tmp.tcw);
    }

    if (Pws)
    {
        int pSize = Pws->size();
        float sss = X.scale;
        Eigen::Matrix3f R = X.R.cast<float>();
        Eigen::Vector3f t = X.t.cast<float>();
        for (int i = 0; i < pSize; ++i)
        {
            Eigen::Vector3f ptmp = sss * R * Pws->at(i) + t;
            Pws->at(i) = ptmp;
        }
    }

    std::cout << "scale = " << X.scale << "\n";
    std::cout << "R =\n" << X.R << "\n";
    std::cout << "t = " << X.t.transpose() << "\n";
    std::cout << "camera center RMSE = " << CameraCenterRMSE(A, B, X) << "\n";

    return true;
}
