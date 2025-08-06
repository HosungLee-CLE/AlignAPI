#pragma once

#ifndef ENGINE_H
#define ENGINE_H

#include "settings.h"

#include "transform.h"
#include "estimator.h"

#include "gui_utils.hpp"

class Engine
{
public:
    Engine();
    ~Engine();

    // void SetEngineSettings(const EngineSettings settings);

    // Aling
    bool CheckPointCloudParameter(copick3d::PointNormalColor *inputPointCloud, int inputLength, copick3d::PointNormalColor *&outputPointCloud, int &outputLength);
    bool TransformPointCloud(copick3d::PointNormalColor *inputPointCloud, int inputLength, copick3d::PointNormalColor *&outputPointCloud, int &outputLength, TransformMatrix transformMatrix);
    bool MergePointCloud(copick3d::PointNormalColor **dataPtrList, int *dataLengthList, int listLength, copick3d::PointNormalColor *&outputPointCloud, int &outputLength);

    bool FilterPointCloud(copick3d::PointNormalColor *input, int inputLength, copick3d::PointNormalColor *&output, int &outputLength,
                          unsigned char *validMaskBuffer, int validMaskWidth, int validMaskHeight,
                          unsigned char *fillterMaskBuffer, int fillterMaskWidth, int fillterMaskHeight, int minDepth, int maxDepth, int samplingStep);

    bool EstimatePointCloudShift(copick3d::PointNormalColor *source, int sourceLength, copick3d::PointNormalColor *refer, int referLength,
                                 TransformMatrix initialTransform, TransformMatrix &Matrix4X4, double &score,
                                 std::string reducedOptPolicy, std::string finerOptPolicy, std::string finalOptPolicy,
                                 int reducedMaxNumIterations, int finerMaxNumIterations, int finalMaxNumIterations);

    bool FreeArray(copick3d::PointNormal *arr);

private:
    Aligner _copick3DAligner;
    Estimator *_estimator;
    Transform *_transformRef;
    Transform *_transformSource;

    EngineSettings _engineSettings;
    std::map<std::string, RobotSettings> _robotSettingsBuffer;
    std::map<int, std::map<int, AlignerSettings>> _alignerSettingsBuffer; // CarType, ScanIdx
    std::map<int, std::map<int, CountSettings>> _countSettingsBuffer;     // CarType, ScanIdx

    std::map<int, std::map<int, TwoScanGapCheckSettings>> _twoScanGapCheckSettingsBuffer; // CarType, ScanIdx
    std::map<int, std::map<int, OneScanGapCheckSettings>> _oneScanGapCheckSettingsBuffer; // CarType, ScanIdx
    std::map<std::string, std::map<std::string, std::string>> _robotBaseCaliFilePath;     // RobotNameTo, RobotNameFrom, Cali

    // std::map<int, std::atomic<bool>> _sensor3dAccessFlag;

    std::string _ScanDataFolder;
    static constexpr double MaxFitnessScore = 1000; // 1,000mm

    std::map<int, std::map<std::string, std::string>> _caliFileRefBuffer; // ScanIdx, CamName
    std::map<int, std::map<std::string, Pose7D>> _scanPoseRefBuffer;      // ScanIdx, CamName
    std::map<int, std::map<std::string, Pose7D>> _scanPoseSourceBuffer;   // ScanIdx, CamName

    std::map<int, std::string> _AlinerBaseRobot;                  // ScanIdx
    std::map<int, std::map<std::string, Pose7D>> _AlinerBasePose; // ScanIdx, RobotName

    std::map<int, std::map<std::string, std::map<int, std::shared_ptr<cv::Mat>>>> _partRefMask; // ScanIdx, CamName, PartIdx
    std::map<int, std::map<std::string, Scan3DMapBundle>> _image3DRefBuffer;                    // ScanIdx, CamName
    std::map<int, std::map<std::string, Scan3DMapBundle>> _image3DSourceBuffer;                 // ScanIdx, CamName
    std::map<int, std::map<std::string, PointCloudBundle>> _point3DRefBuffer;                   // ScanIdx, CamName
    std::map<int, std::map<std::string, PointCloudBundle>> _point3DSourceBuffer;                // ScanIdx, CamName

    std::vector<copick3d::PointNormal> *_sourceAlignedAll;
    std::map<int, std::map<std::string, std::vector<copick3d::PointNormal>>> _point3DSourceBufferMasterView; // ScanIdx, CamName
    std::map<int, std::map<std::string, std::vector<copick3d::PointNormal>>> _point3DSourceAlignedBuffer;    // ScanIdx, CamName
    std::map<int, Eigen::Matrix4d> _estimationTransformation;
    std::map<int, Eigen::Matrix4d> _initialTransformation;
    std::map<int, std::map<std::string, Eigen::Matrix4d>> _individualEstimationTransformation; // ScanIdx, CamName
    std::map<int, std::map<int, Eigen::Matrix4d>> _partEstimationTransformation;               // for onescan gapcheck
};

#endif