#include "SimpleIO.h"

#include <cctype>
#include <sstream>
#include <vector>


namespace COMMON_LYJ
{
    bool readCameraFile(const std::string &path,
                        CameraType requested_type,
                        CameraType &resolved_type,
                        std::vector<double> &params)
    {
        std::ifstream camf(path);
        if (!camf.is_open())
            return false;
        params.clear();
        std::string line;
        std::string stored_model;
        while (std::getline(camf, line))
        {
            std::replace(line.begin(), line.end(), '=', ' ');
            std::replace(line.begin(), line.end(), ',', ' ');
            std::istringstream values(line);
            std::string key;
            if (!(values >> key))
                continue;
            if (key == "fisheye" || key == "FISHEYE" || key == "pinhole" || key == "PINHOLE")
            {
                stored_model = (key == "fisheye" || key == "FISHEYE") ? "fisheye" : "pinhole";
                double value = 0.0;
                while (values >> value)
                    params.push_back(value);
                continue;
            }
            if (key == "model" || key == "camera_model")
            {
                values >> stored_model;
                std::transform(stored_model.begin(), stored_model.end(), stored_model.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                continue;
            }
            if (key == "params" || key == "camera_params")
            {
                params.clear();
                double value = 0.0;
                while (values >> value)
                    params.push_back(value);
                continue;
            }
            double value = 0.0;
            if ((key == "fx" || key == "fy" || key == "cx" || key == "cy" ||
                 key == "k1" || key == "k2" || key == "k3" || key == "k4") &&
                (values >> value))
            {
                params.push_back(value);
            }
            else
            {
                values.clear();
                values.str(line);
                std::vector<double> numeric_values;
                while (values >> value)
                    numeric_values.push_back(value);
                if (!numeric_values.empty())
                    params.insert(params.end(), numeric_values.begin(), numeric_values.end());
            }
        }
        if (stored_model.empty())
            stored_model = params.size() == 8 ? "fisheye" : "pinhole";
        resolved_type = requested_type == DEFAULT
                            ? (stored_model == "fisheye" ? FISHEYE : PINHOLE)
                            : requested_type;
        const size_t expected = resolved_type == FISHEYE ? 8U : 4U;
        if ((stored_model != "fisheye" && stored_model != "pinhole") ||
            params.size() != expected ||
            (requested_type != DEFAULT &&
             ((requested_type == FISHEYE) != (stored_model == "fisheye"))))
        {
            return false;
        }
        return true;
    }

    bool readT34(const std::string& path, Pose3D& pose)
    {
        return readT34(path, pose, PoseLayout::Matrix3x4);
    }

    bool readT34(const std::string& path, Pose3D& pose, PoseLayout flatLayout)
    {
        std::ifstream input(path);
        if (!input)
            return false;

        // Row breaks disambiguate a 3x4 matrix and a 3x3 rotation followed
        // by a translation row or column. A flat record needs the caller's layout.
        std::vector<double> values;
        std::vector<size_t> widths;
        std::string line;
        while (values.size() < 12 && std::getline(input, line))
        {
            std::istringstream row(line);
            const size_t start = values.size();
            double value;
            while (row >> value)
                values.push_back(value);
            if (values.size() > start)
                widths.push_back(values.size() - start);
        }
        if (values.size() < 12)
            return false;
        if (widths.size() >= 3 && widths[0] == 3 && widths[1] == 3 && widths[2] == 3)
            flatLayout = PoseLayout::RotationThenTranslation;
        else if (widths.size() >= 3 && widths[0] == 4 && widths[1] == 4 && widths[2] == 4)
            flatLayout = PoseLayout::Matrix3x4;

        const bool separate = flatLayout == PoseLayout::RotationThenTranslation;
        const int stride = separate ? 3 : 4;
        Eigen::Matrix3d rotation;
        Eigen::Vector3d translation;
        for (int r = 0; r < 3; ++r)
        {
            for (int c = 0; c < 3; ++c)
                rotation(r, c) = values[stride * r + c];
            translation(r) = values[separate ? 9 + r : 4 * r + 3];
        }
        if (!rotation.allFinite() || !translation.allFinite())
            return false;
        pose = Pose3D(rotation, translation);
        return true;
    }

    bool writeT34(const std::string& _file, const  Pose3D& _T)
    {
        std::ofstream f(_file);
        if (!f.is_open())
        {
            std::cout << "read pose failed!" << std::endl;
            return false;
        }
        f << _T.getR()(0, 0) << " " << _T.getR()(0, 1) << " " << _T.getR()(0, 2) << " " << _T.gett()(0) << " " << _T.getR()(1, 0) << " " << _T.getR()(1, 1) << " " << _T.getR()(1, 2) << " " << _T.gett()(1) << " " << _T.getR()(2, 0) << " " << _T.getR()(2, 1) << " " << _T.getR()(2, 2) << " " << _T.gett()(2);
        f.close();
        return true;
    }
    bool writePinCamera(const std::string& _filename, const  PinholeCamera& _cam)
    {
        std::ofstream of(_filename);
        if (!of.is_open())
            return false;
        of << _cam.wide() << " " << _cam.height() << " " << _cam.fx() << " " << _cam.fy() << " " << _cam.cx() << " " << _cam.cy() << std::endl;
        of.close();
        return true;
    }
    bool readPinCamera(const std::string& _filename,  PinholeCamera& _cam)
    {
        std::vector<double> params(4, 0);
        int w, h;
        std::ifstream f(_filename);
        if (!f.is_open())
            return false;
        f >> w >> h;
        for (int i = 0; i < 4; ++i)
            f >> params[i];
        f.close();
        _cam =  PinholeCamera(w, h, params);
        return true;
    }

    SLAM_LYJ_API bool drawCam(const std::string& _file, const  PinholeCamera& _cam, const  Pose3D& _Twc, const double _depth)
    {
        Eigen::Vector3d p1(0, 0, _depth);
        Eigen::Vector3d p2(_cam.wide(), 0, _depth);
        Eigen::Vector3d p3(_cam.wide(), _cam.height(), _depth);
        Eigen::Vector3d p4(0, _cam.height(), _depth);
        Eigen::Vector3d P0(0, 0, 0);
        Eigen::Vector3d P1;
        Eigen::Vector3d P2;
        Eigen::Vector3d P3;
        Eigen::Vector3d P4;
        _cam.image2World(p1, P1);
        _cam.image2World(p2, P2);
        _cam.image2World(p3, P3);
        _cam.image2World(p4, P4);
        P0 = _Twc * P0;
        P1 = _Twc * P1;
        P2 = _Twc * P2;
        P3 = _Twc * P3;
        P4 = _Twc * P4;
        BaseTriMesh btmTmp;
        std::vector<Eigen::Vector3f> psTmp;
        psTmp.push_back(P0.cast<float>());
        psTmp.push_back(P1.cast<float>());
        psTmp.push_back(P2.cast<float>());
        psTmp.push_back(P3.cast<float>());
        psTmp.push_back(P4.cast<float>());
        std::vector<BaseTriFace> fsTmp;
        fsTmp.emplace_back(0, 1, 2);
        fsTmp.emplace_back(0, 2, 3);
        fsTmp.emplace_back(0, 3, 4);
        fsTmp.emplace_back(0, 4, 1);
        btmTmp.setVertexs(psTmp);
        btmTmp.setFaces(fsTmp);
         writePLYMesh(_file, btmTmp);
        return true;
    }
    SLAM_LYJ_API bool drawCoordinateSystem(const std::string& _file, const  Pose3D& _Twc, const double _step)
    {
        int num = 5;
        Eigen::Vector3d P0(0, 0, 0);
        Eigen::Vector3d P1(_step, 0, 0);
        Eigen::Vector3d P2(0, _step, 0);
        Eigen::Vector3d P3(0, 0, _step); 
        P0 = _Twc * P0;
        P1 = _Twc * P1;
        P2 = _Twc * P2;
        P3 = _Twc * P3;
        BaseTriMesh btmTmp;
        std::vector<Eigen::Vector3f> psTmp;
        std::vector<Eigen::Vector3f> clrsTmp;
        psTmp.push_back(P0.cast<float>());
        clrsTmp.push_back(Eigen::Vector3f(1, 1, 1));
        for (int i = 0; i < num; ++i)
        {
            psTmp.push_back(P1.cast<float>() + (P1.cast<float>() - P0.cast<float>()) * i);
            psTmp.push_back(P2.cast<float>() + (P2.cast<float>() - P0.cast<float>()) * i);
            psTmp.push_back(P3.cast<float>() + (P3.cast<float>() - P0.cast<float>()) * i);
            clrsTmp.push_back(Eigen::Vector3f(1, 0, 0));
            clrsTmp.push_back(Eigen::Vector3f(0, 1, 0));
            clrsTmp.push_back(Eigen::Vector3f(0, 0, 1));
        }
        btmTmp.setVertexs(psTmp);
        btmTmp.enableVColors();
        btmTmp.setVColors(clrsTmp);
         writePLYMesh(_file, btmTmp);
        return true;
    }
    SLAM_LYJ_API bool drawCube(const std::string& _file, float _l, float _w, float _h)
    {
        float L = _l / 2;
        float W = _w / 2;
        float H = _h / 2;
        std::vector<Eigen::Vector3f> vertices;
        vertices.emplace_back(-L, -W, -H);
        vertices.emplace_back(L, -W, -H);
        vertices.emplace_back(L, W, -H);
        vertices.emplace_back(-L, W, -H);
        vertices.emplace_back(-L, -W, H);
        vertices.emplace_back(L, -W, H);
        vertices.emplace_back(L, W, H);
        vertices.emplace_back(-L, W, H);
        std::vector< BaseTriFace> faces;
        faces.emplace_back(0, 1, 2);
        faces.emplace_back(0, 2, 3);
        faces.emplace_back(4, 5, 6);
        faces.emplace_back(4, 6, 7);
        faces.emplace_back(2, 3, 7);
        faces.emplace_back(2, 7, 6);
        faces.emplace_back(0, 1, 5);
        faces.emplace_back(0, 5, 4);
        faces.emplace_back(0, 3, 7);
        faces.emplace_back(0, 7, 4);
        faces.emplace_back(1, 5, 6);
        faces.emplace_back(1, 6, 2);
         BaseTriMesh btm;
        btm.setVertexs(vertices);
        btm.setFaces(faces);
         writePLYMesh(_file, btm);
        return true;
    }
} // namespace COMMON_LYJ