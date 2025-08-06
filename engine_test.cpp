#include "api.h"
#include "core.h"
// #include "yaml-cpp/yaml.h"
// #include <nlohmann/json.hpp>

// #define Debug3D

// using json = nlohmann::json;

// YAML::Node config;
void *enginePointer = nullptr;

#ifdef Debug3D
void CoPickToOpen3D(std::vector<copick3d::PointNormal> *copickPointCloud, open3d::geometry::PointCloud &open3dPointCloud, Eigen::Vector3d color);
void VisualizePointCloud(const std::string windowName, std::shared_ptr<const open3d::geometry::PointCloud> cloud, bool watchOpposite);
#endif

void FakeLogCallback(const char *log, int type, int severity, const char *caller)
{
    // std::cout << log << std::endl;;
}

std::vector<std::string> splitString(const std::string &str, char delimiter)
{
    std::vector<std::string> tokens;
    size_t start = 0, end = 0;

    while ((end = str.find(delimiter, start)) != std::string::npos)
    {
        tokens.push_back(str.substr(start, end - start));
        start = end + 1; // Move past the delimiter
    }
    // Add the last token
    tokens.push_back(str.substr(start));
    return tokens;
}

int main()
{
    std::cout << "\n====================" << std::endl; // for log view
    enginePointer = GetEnginePointer();
    // Engine *engine = static_cast<Engine *>(enginePointer);
    
    TransformMatrix MatA;
    TransformMatrix MatB;
    TransformMatrix MatAB;

    MatA.SetValue(0,0, 1);
    MatA.SetValue(1,1, 1);
    MatA.SetValue(2,2, 1);
    MatA.SetValue(3,3, 1);

    MatB.SetValue(0,0, 1);
    MatB.SetValue(1,1, 1);
    MatB.SetValue(2,2, 1);
    MatB.SetValue(3,3, 1);


    //Multiplication(MatA, MatB, MatAB);
    // ConnectCamAll(enginePointer);

    std::cout << " test succeeded" << std::endl;
}

#ifdef Debug3D
void CoPickToOpen3D(std::vector<copick3d::PointNormal> *copickPointCloud, open3d::geometry::PointCloud &open3dPointCloud, Eigen::Vector3d color)
{
    if (!copickPointCloud)
    {
        return;
    }

    for (int i = 0; i < copickPointCloud->size(); i++)
    {
        Eigen::Vector3d point;
        point(0) = copickPointCloud->at(i).x;
        point(1) = copickPointCloud->at(i).y;
        point(2) = copickPointCloud->at(i).z;

        Eigen::Vector3d normal;
        normal(0) = copickPointCloud->at(i).nx;
        normal(1) = copickPointCloud->at(i).ny;
        normal(2) = copickPointCloud->at(i).nz;

        open3dPointCloud.points_.push_back(point);
        open3dPointCloud.normals_.push_back(normal);
        open3dPointCloud.colors_.push_back(color);
    }
}

void VisualizePointCloud(const std::string windowName, std::shared_ptr<const open3d::geometry::PointCloud> cloud, bool watchOpposite)
{
    // declare visualizer and create window
    open3d::visualization::Visualizer visualizer;
    if (!visualizer.CreateVisualizerWindow(windowName, 1024, 768))
    {
        std::cout << "window does not exist" << std::endl;
        return;
    }

    // add object
    visualizer.AddGeometry(cloud);

    // load visualization & cam option pointer
    open3d::visualization::RenderOption &renderOption = visualizer.GetRenderOption();
    open3d::visualization::ViewControl &viewControl = visualizer.GetViewControl();
    open3d::visualization::gl_util::GLVector3f lookatVector = viewControl.GetLookat();
    open3d::camera::PinholeCameraParameters &camParams = open3d::camera::PinholeCameraParameters();
    viewControl.ConvertToPinholeCameraParameters(camParams);

    // render option modify
    renderOption.point_size_ = 2;
    renderOption.background_color_ = Eigen::Vector3d(0, 0, 0);
    // move camera pose to see object in the opposite side
    if (watchOpposite)
    {
        // transform cam to see object in the opposite side
        Eigen::Vector3d look_at_vec(lookatVector[0], lookatVector[1], lookatVector[2]);
        Eigen::Vector3d translation = camParams.extrinsic_.block<3, 1>(0, 3);
        camParams.extrinsic_.block<3, 1>(0, 3) = 2.0 * look_at_vec - translation;

        // rotate cam(mirror rotation)
        Eigen::Matrix4d camRotationMatrix = Eigen::Matrix4d::Zero();
        camRotationMatrix.diagonal() << -1, -1, -1, 1;
        camParams.extrinsic_ = camRotationMatrix * camParams.extrinsic_;
    }

    // apply
    if (!viewControl.ConvertFromPinholeCameraParameters(camParams))
    {
        std::cout << " Camera parameter update failed " << std::endl;
    }

    visualizer.UpdateRender();
    visualizer.Run();
    visualizer.DestroyVisualizerWindow();
}
#endif