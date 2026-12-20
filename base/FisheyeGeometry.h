#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>
#include <Eigen/Core>

namespace COMMON_LYJ::fisheye_geometry
{
    constexpr double pi = 3.14159265358979323846;

    inline double polynomial(const std::vector<double>& c, double x)
    {
        double y = 0.0;
        for (auto it = c.rbegin(); it != c.rend(); ++it) y = y * x + *it;
        return y;
    }

    // Isolate all real roots on an interval using derivative roots. Unlike
    // angular sampling this also detects narrow folds and stationary roots.
    inline std::vector<double> roots(std::vector<double> c, double lo, double hi)
    {
        while (c.size() > 1 && c.back() == 0.0) c.pop_back();
        if (c.size() < 2) return {};
        if (c.size() == 2)
        {
            const double x = -c[0] / c[1];
            return x >= lo && x <= hi ? std::vector<double>{x} : std::vector<double>{};
        }
        std::vector<double> d;
        for (size_t i = 1; i < c.size(); ++i) d.push_back(i * c[i]);
        auto cuts = roots(d, lo, hi);
        cuts.insert(cuts.begin(), lo);
        cuts.push_back(hi);
        std::vector<double> result;
        for (double x : cuts)
            if (std::abs(polynomial(c, x)) < 1e-12) result.push_back(x);
        for (size_t i = 1; i < cuts.size(); ++i)
        {
            double a = cuts[i - 1], b = cuts[i];
            double fa = polynomial(c, a), fb = polynomial(c, b);
            if ((fa < 0.0) == (fb < 0.0) || fa == 0.0 || fb == 0.0) continue;
            for (int j = 0; j < 64; ++j)
            {
                const double m = (a + b) * 0.5, fm = polynomial(c, m);
                if ((fm < 0.0) == (fa < 0.0)) { a = m; fa = fm; }
                else b = m;
            }
            result.push_back((a + b) * 0.5);
        }
        std::sort(result.begin(), result.end());
        return result;
    }

    inline bool validCalibration(const double* p)
    {
        for (int i = 0; i < 8; ++i) if (!std::isfinite(p[i])) return false;
        return p[0] > 0.0 && p[1] > 0.0;
    }

    inline double radius(const double* p, double theta)
    {
        const double t = theta * theta;
        return theta * (1.0 + t * (p[4] + t * (p[5] + t * (p[6] + t * p[7]))));
    }

    inline double derivative(const double* p, double theta)
    {
        const double t = theta * theta;
        return 1.0 + t * (3*p[4] + t * (5*p[5] + t * (7*p[6] + t * 9*p[7])));
    }

    inline double thetaLimit(const double* p)
    {
        // Parameters may be changed through non-const references or BA. Cache
        // by value and per thread rather than storing stale state in a camera.
        thread_local std::array<double, 4> key = {{NAN, NAN, NAN, NAN}};
        thread_local double limit = pi;
        const std::array<double, 4> k = {{p[4], p[5], p[6], p[7]}};
        if (key != k)
        {
            const auto r = roots({1.0, 3*k[0], 5*k[1], 7*k[2], 9*k[3]}, 0.0, pi*pi);
            limit = r.empty() ? pi : std::sqrt(r.front());
            key = k;
        }
        return limit;
    }

    inline bool project(const double* p, const Eigen::Vector3d& x, Eigen::Vector2d& uv)
    {
        uv.setConstant(std::numeric_limits<double>::quiet_NaN());
        if (!validCalibration(p) || !x.allFinite() || x.norm() <= 1e-12) return false;
        const double r = std::hypot(x.x(), x.y());
        const double theta = std::atan2(r, x.z());
        if (theta >= thetaLimit(p) - 1e-8) return false;
        const double s = r > 1e-12 ? radius(p, theta) / r : 1.0 / x.z();
        uv = Eigen::Vector2d(p[0]*x.x()*s+p[2], p[1]*x.y()*s+p[3]);
        return uv.allFinite();
    }

    inline bool unproject(const double* p, double u, double v, Eigen::Vector3d& ray)
    {
        ray.setConstant(std::numeric_limits<double>::quiet_NaN());
        if (!validCalibration(p) || !std::isfinite(u) || !std::isfinite(v)) return false;
        const double x = (u-p[2])/p[0], y = (v-p[3])/p[1], rd = std::hypot(x,y);
        double lo = 0.0, hi = thetaLimit(p) - 1e-8;
        if (!std::isfinite(rd) || rd >= radius(p,hi)) return false;
        if (rd < 1e-14) { ray = Eigen::Vector3d::UnitZ(); return true; }
        double theta = std::min(rd, hi * 0.5);
        bool converged = false;
        for (int i = 0; i < 64; ++i)
        {
            const double residual = radius(p,theta)-rd;
            if (std::abs(residual) <= 1e-13) { converged = true; break; }
            if (residual < 0) lo = theta; else hi = theta;
            const double slope = derivative(p,theta);
            const double next = theta - residual / slope;
            theta = std::isfinite(next) && next > lo && next < hi ? next : (lo+hi)*0.5;
        }
        if (!converged) return false;
        ray = Eigen::Vector3d(x/rd*std::sin(theta), y/rd*std::sin(theta), std::cos(theta));
        return ray.allFinite();
    }
}
