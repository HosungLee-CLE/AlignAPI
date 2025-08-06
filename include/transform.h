#ifndef TRANSFORM_H
#define TRANSFORM_H

#include <common_lib.h>
#include "settings.h"

class Transform
{
public:
    Transform(std::string name);
    ~Transform();

    void AddCamSettings(std::string camName, const CamSettings settings);
    void AddRobotSettings(std::string robotName, const RobotSettings settings);
    void ResetSettings();

    void ResetPoseData();
    void ResetAllData();

    bool SetCamPose(std::string camName, const std::string caliFilePath, const Pose7D &pose);
    bool SetBaseTransform(std::string toRobotName, std::string fromRobotName, const std::string caliFilePath);
    bool GetBaseTransform(std::string toRobotName, std::string fromRobotName, Eigen::Matrix4d &Tbb);
    
    bool SetAlignPose(std::string robotName, const Pose7D &pose); // This function is called once per alignment

    bool GetCaliFilePath(std::string camName, std::string &caliFilePath);
    bool GetCamPose(std::string camName, Pose7D &pose);

    bool GetTAlignCam(std::string alignRobotName, std::string camName, Eigen::Matrix4d &Tic);
    Eigen::Matrix4d PoseToMatrix(std::string robotName, const Pose7D &pose);
    void ShowTransform(); // for debugging

    bool GetTtc(std::string camName, Eigen::Matrix4d& Ttc);
    bool GetTbt(std::string camName, Eigen::Matrix4d& Tbt);
    bool GetTbc(std::string camName, Eigen::Matrix4d& Tbc);
    bool GetTbi(std::string robotName, Eigen::Matrix4d& Tbi);

private:
    std::string _name;
    std::map<std::string, RobotSettings> _robotSettingsBuffer;
    std::map<std::string, CamSettings> _camSettingsBuffer;

    std::map<std::string, Eigen::Matrix4d> _Ttc; // cam to tcp
    std::map<std::string, Eigen::Matrix4d> _Tbt; // tcp to base
    std::map<std::string, Eigen::Matrix4d> _Tbc; // cam to base
    std::map<std::string, Eigen::Matrix4d> _Tbi; // install to base

    std::map<std::string, std::map<std::string, Eigen::Matrix4d>> _TBaseBaseMat;
    std::map<std::string, std::map<std::string, Eigen::Matrix4d>> _Tic;

    // for check
    std::map<std::string, std::string> _caliFilePath; 
    std::map<std::string, Pose7D> _camPose; 

    const char *alignBaseRobot;
    bool CalAlignCam(std::string alignRobotName, std::string camName);
};

#endif