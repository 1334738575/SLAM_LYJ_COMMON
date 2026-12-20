#ifndef SLAM_LYJ_CAMERAMODULE_H
#define SLAM_LYJ_CAMERAMODULE_H

#include "Base.h"
#include "FisheyeGeometry.h"
#include <cstring>

#include <cmath>
#include <cstdint>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

namespace COMMON_LYJ
{
    enum CameraType { DEFAULT = 0, PINHOLE = 1, FISHEYE = 2 };

    class CameraModule
    {
    protected:
        CameraType type = DEFAULT;
        int w = -1;
        int h = -1;
        std::vector<double> params;

    public:
        CameraModule(CameraType camera_type, int width, int height,
                     const std::vector<double>& values)
            : type(camera_type), w(width), h(height), params(values) {}
        explicit CameraModule(CameraType camera_type) : type(camera_type) {}
        virtual ~CameraModule() = default;

        virtual std::shared_ptr<CameraModule> clone() const = 0;
        virtual void world2Image(const Eigen::Vector3d&, Eigen::Vector2d&) const = 0;
        virtual void world2Image(const Eigen::Vector3f&, Eigen::Vector2f&) const = 0;
        virtual void world2Image(const Eigen::Vector3d&, double&, double&) const = 0;
        virtual void image2World(const Eigen::Vector2d&, double, Eigen::Vector3d&) const = 0;
        virtual void image2World(double, double, double, Eigen::Vector3d&) const = 0;
        virtual void image2World(float, float, float, Eigen::Vector3f&) const = 0;
        virtual void image2World(const Eigen::Vector3d&, Eigen::Vector3d&) const = 0;
        virtual void image2Ray(double, double, Eigen::Vector3d&) const = 0;
        virtual Eigen::Matrix3d getK() const = 0;
        virtual const double& fx() const = 0; virtual const double& fy() const = 0;
        virtual const double& cx() const = 0; virtual const double& cy() const = 0;
        virtual double& fx() = 0; virtual double& fy() = 0;
        virtual double& cx() = 0; virtual double& cy() = 0;

        virtual void write_binary(std::ofstream& stream) const
        {
            const int type_value = static_cast<int>(type);
            const std::uint64_t count = static_cast<std::uint64_t>(params.size());
            stream.write(reinterpret_cast<const char*>(&type_value), sizeof(type_value));
            stream.write(reinterpret_cast<const char*>(&w), sizeof(w));
            stream.write(reinterpret_cast<const char*>(&h), sizeof(h));
            stream.write(reinterpret_cast<const char*>(&count), sizeof(count));
            if (count != 0)
                stream.write(reinterpret_cast<const char*>(params.data()),
                             static_cast<std::streamsize>(count * sizeof(double)));
        }
        virtual bool read_binary(std::ifstream& stream)
        {
            int model, width, height;
            std::uint64_t count;
            if (!stream.read(reinterpret_cast<char*>(&model), sizeof(model)) ||
                !stream.read(reinterpret_cast<char*>(&width), sizeof(width)) ||
                !stream.read(reinterpret_cast<char*>(&height), sizeof(height)) ||
                !stream.read(reinterpret_cast<char*>(&count), sizeof(count)))
                return false;

            const std::size_t expected = model == PINHOLE ? 4 : 8;
            std::vector<double> values(expected);
            std::size_t first = 0;
            // Older SLAM_LYJ pinhole records stored fx directly after the dimensions.
            if (model == PINHOLE && count != expected)
            {
                std::memcpy(values.data(), &count, sizeof(double));
                if (!std::isnormal(values[0]) || values[0] <= 0)
                {
                    stream.setstate(std::ios::failbit);
                    return false;
                }
                first = 1;
            }
            else if (count != expected)
            {
                stream.setstate(std::ios::failbit);
                return false;
            }
            if (model != type || !stream.read(reinterpret_cast<char*>(values.data() + first),
                                              (expected - first) * sizeof(double)))
                return false;
            w = width;
            h = height;
            params = std::move(values);
            return true;
        }
        static std::shared_ptr<CameraModule> read_binary_shared(std::ifstream& stream);

        CameraType getType() const { return type; }
        int wide() const { return w; }
        int height() const { return h; }
        bool inImage(int u, int v) const { return u >= 0 && u < w && v >= 0 && v < h; }
        const std::vector<double>& parameters() const { return params; }
        std::vector<double>& parameters() { return params; }
    };

    class PinholeCamera final : public CameraModule
    {
    public:
        PinholeCamera() : CameraModule(PINHOLE, -1, -1, std::vector<double>(4, 0.0)) {}
        PinholeCamera(int width, int height, double fx_value, double fy_value,
                      double cx_value, double cy_value)
            : CameraModule(PINHOLE, width, height,
                           {fx_value, fy_value, cx_value, cy_value}) {}
        PinholeCamera(int width, int height, const std::vector<double>& values)
            : CameraModule(PINHOLE, width, height, values) { params.resize(4, 0.0); }
        PinholeCamera(const std::string& path)
            : CameraModule(PINHOLE, -1, -1, std::vector<double>(4, 0.0))
        { std::ifstream stream(path); if (!(stream >> w >> h >> params[0] >> params[1] >> params[2] >> params[3])) type = DEFAULT; }

        friend std::ostream& operator<<(std::ostream& os, const PinholeCamera& camera)
        {
            return os << camera.getType() << std::endl << camera.getK();
        }
        std::shared_ptr<CameraModule> clone() const override { return std::make_shared<PinholeCamera>(*this); }
        void downSample() { w /= 2; h /= 2; for (double& value : params) value *= 0.5; }
        PinholeCamera downSample() const { return PinholeCamera(w / 2, h / 2, fx() / 2, fy() / 2, cx() / 2, cy() / 2); }
        void world2Image(const Eigen::Vector3d& p, Eigen::Vector2d& uv) const override { world2Image(p, uv.x(), uv.y()); }
        void world2Image(const Eigen::Vector3f& p, Eigen::Vector2f& uv) const override { uv.x() = static_cast<float>(fx() * p.x() / p.z() + cx()); uv.y() = static_cast<float>(fy() * p.y() / p.z() + cy()); }
        void world2Image(const Eigen::Vector3d& p, double& u, double& v) const override { u = fx() * p.x() / p.z() + cx(); v = fy() * p.y() / p.z() + cy(); }
        void image2World(const Eigen::Vector2d& uv, double d, Eigen::Vector3d& p) const override { image2World(uv.x(), uv.y(), d, p); }
        void image2World(double u, double v, double d, Eigen::Vector3d& p) const override { p = Eigen::Vector3d((u - cx()) * d / fx(), (v - cy()) * d / fy(), d); }
        void image2World(float u, float v, float d, Eigen::Vector3f& p) const override { p = Eigen::Vector3f(static_cast<float>((u - cx()) * d / fx()), static_cast<float>((v - cy()) * d / fy()), d); }
        void image2World(const Eigen::Vector3d& uv_d, Eigen::Vector3d& p) const override { image2World(uv_d.x(), uv_d.y(), uv_d.z(), p); }
        void image2Ray(double u, double v, Eigen::Vector3d& ray) const override
        {
            ray = Eigen::Vector3d((u - cx()) / fx(), (v - cy()) / fy(), 1.0);
            ray.normalize();
        }
        Eigen::Matrix3d getK() const override { Eigen::Matrix3d K = Eigen::Matrix3d::Identity(); K(0,0)=fx(); K(1,1)=fy(); K(0,2)=cx(); K(1,2)=cy(); return K; }
        const double& fx() const override { return params[0]; } const double& fy() const override { return params[1]; }
        const double& cx() const override { return params[2]; } const double& cy() const override { return params[3]; }
        double& fx() override { return params[0]; } double& fy() override { return params[1]; }
        double& cx() override { return params[2]; } double& cy() override { return params[3]; }
    };

    class FisheyeCamera final : public CameraModule
    {
    public:
        FisheyeCamera() : CameraModule(FISHEYE, -1, -1, std::vector<double>(8, 0.0)) {}
        FisheyeCamera(int width, int height, const std::vector<double>& values)
            : CameraModule(FISHEYE, width, height, values) { params.resize(8, 0.0); }
        FisheyeCamera(int width, int height, double fx_value, double fy_value,
                      double cx_value, double cy_value, const Eigen::Vector4d& distortion)
            : CameraModule(FISHEYE, width, height,
                           {fx_value, fy_value, cx_value, cy_value,
                            distortion[0], distortion[1], distortion[2], distortion[3]}) {}
        std::shared_ptr<CameraModule> clone() const override { return std::make_shared<FisheyeCamera>(*this); }
        const double& k1() const { return params[4]; } const double& k2() const { return params[5]; }
        const double& k3() const { return params[6]; } const double& k4() const { return params[7]; }
        double& k1() { return params[4]; } double& k2() { return params[5]; }
        double& k3() { return params[6]; } double& k4() { return params[7]; }
        void world2Image(const Eigen::Vector3d& p, Eigen::Vector2d& uv) const override { world2Image(p, uv.x(), uv.y()); }
        void world2Image(const Eigen::Vector3f& p, Eigen::Vector2f& uv) const override { Eigen::Vector2d result; world2Image(p.cast<double>(), result); uv = result.cast<float>(); }
        void world2Image(const Eigen::Vector3d& p, double& u, double& v) const override
        {
            Eigen::Vector2d uv;
            fisheye_geometry::project(params.data(), p, uv);
            u = uv.x();
            v = uv.y();
        }
        void image2World(const Eigen::Vector2d& uv, double d, Eigen::Vector3d& p) const override { image2World(uv.x(), uv.y(), d, p); }
        void image2World(double u, double v, double d, Eigen::Vector3d& p) const override
        {
            Eigen::Vector3d ray;
            image2Ray(u, v, ray);
            p = ray * (d / (std::abs(ray.z()) > 1e-12 ? ray.z() : 1.0));
        }
        void image2World(float u, float v, float d, Eigen::Vector3f& p) const override { Eigen::Vector3d result; image2World(static_cast<double>(u), static_cast<double>(v), static_cast<double>(d), result); p = result.cast<float>(); }
        void image2World(const Eigen::Vector3d& uv_d, Eigen::Vector3d& p) const override { image2World(uv_d.x(), uv_d.y(), uv_d.z(), p); }
        void image2Ray(double u, double v, Eigen::Vector3d& ray) const override
        {
            fisheye_geometry::unproject(params.data(), u, v, ray);
        }
        Eigen::Matrix3d getK() const override { Eigen::Matrix3d K = Eigen::Matrix3d::Identity(); K(0,0)=fx(); K(1,1)=fy(); K(0,2)=cx(); K(1,2)=cy(); return K; }
        const double& fx() const override { return params[0]; } const double& fy() const override { return params[1]; }
        const double& cx() const override { return params[2]; } const double& cy() const override { return params[3]; }
        double& fx() override { return params[0]; } double& fy() override { return params[1]; }
        double& cx() override { return params[2]; } double& cy() override { return params[3]; }
    };

    inline std::shared_ptr<CameraModule> CameraModule::read_binary_shared(std::ifstream& stream)
    {
        const std::streampos begin = stream.tellg(); int type_value = 0;
        if (!stream.read(reinterpret_cast<char*>(&type_value), sizeof(type_value))) return nullptr;
        stream.seekg(begin);
        std::shared_ptr<CameraModule> camera;
        if (type_value == PINHOLE) camera = std::make_shared<PinholeCamera>();
        else if (type_value == FISHEYE) camera = std::make_shared<FisheyeCamera>();
        else return nullptr;
        if (!camera->read_binary(stream)) return nullptr;
        const std::size_t expected = type_value == PINHOLE ? 4u : 8u;
        if (camera->parameters().size() != expected) return nullptr;
        return camera;
    }
}

#endif
