#pragma once

#ifndef ENGINE_H
#define ENGINE_H

#include "settings.h"

#include "sensor3d.h"
#include "sensor3d_copick.h"
#include "sensor3d_offline.h"

#include "transform.h"
#include "estimator.h"

#include "open3d/Open3D.h"
#include "gui_utils.hpp"


enum class PointNormalType
{
    TARGET = 0,
    SOURCE = 1,
    SOURCE_ALIGNED = 2,
    SOURCE_ORIGIN = 3
};
class Engine
{
public:
    Engine(const char *sensor3dType);
    ~Engine();

    void SetCarType(const int carType);
    void SetScanIndex(const int scanIdx);
    void SetCarName(const int carType, std::string carName);
    void SetCountIndex(const int countIdx);

    void SetEngineSettings(const EngineSettings settings);
    void AddRobotSettings(std::string robotName, const RobotSettings settings);
    void AddCamSettings(std::string camName, const CamSettings settings);
    bool AddScanSettings(const int carType, const int scanIdx, std::string camName, const ScanSettings settings);
    bool AddAlignerSettings(const int carType, const int scanIdx, const AlignerSettings settings);
    bool AddCountSettings(const int carType, const int scanIdx, const CountSettings settings);
    bool AddTwoScanGapCheckSettings(const int carType, const int scanIdx, const TwoScanGapCheckSettings settings);
    bool AddOneScanGapCheckSettings(const int carType, const int scanIdx, const OneScanGapCheckSettings settings);
    bool SetRobotBaseCali(std::string robotNameTo, std::string robotNameFrom, std::string caliFilePath);
    bool SetBaseFolder(const char *folderPath);

    bool ResetSettings();

    // camera
    bool SetCamSettings();

    bool ConnectCamAll();
    bool DisconnectCamAll();
    bool CheckCamConnectionAll();

    bool ConnectCam(std::string camName);
    bool DisconnectCam(std::string camName);
    bool CheckCamConnection(std::string camName);
    bool ValidateCamStatus(std::string camName);
    std::vector<std::string> GetValidatedCamList();
    const char *GetBrokenCamNames();

    bool ApplyScanSettingsAll();
    bool ApplyScanSettings(std::string camName); // All Cam, Current CarType, ScanIdx

    bool Scan3D(std::string camName, Pose7D pose, const bool isRef, const bool save);
    bool GetScanData(int scanIdx, std::string camName, std::vector<copick3d::PointNormal> *&scanData);

    bool ResetScanDataAll();
    bool ResetScanData(std::string camName);

    bool SetScanDataPath(const char *path);
    bool SetOfflineSensorPath(const char *path);

    // Aling
    bool LoadRefData(std::string camName); // current carType, scanIdx
    bool InfoAlinerBasePose(int scanIdx, std::string robotName, Pose7D pose);
    bool EstimateShift(Pose7D *updatingPoses);
    bool PrepareRenderData(int scanIdx, std::string camName);

    bool GetAlignData(std::string camName, int scanIdx, PointNormalType pointNormalType,
                      std::vector<copick3d::PointNormal> *&pointTarget);
    bool GetIndividualAlignResult(int alignIdx, std::string fromRobotName, std::string toRobotName, Eigen::Matrix4d &alignTransform);

    // bool GetShiftValue(int scanIdx, Pose7D &shift);
    bool GetAlignScore(double &score, bool &isOk);
    bool GetShiftValue(int scanIdx, std::string robotName, bool returnInstallBasePose, Pose7D &shift);
    bool GetMultiplicationShiftValue(int scanIdx, std::string robotName, bool returnInstallBasePose, int bodyAlignIndex, int partAlignIndex, Pose7D &shift);

    int CheckDistanceToObject(std::string camName);
    double CalDistance(std::string camName);
    bool TwoScanGapCheck();
    bool OneScanGapCheck();
    bool GapCheck(Pose7D baseShift, Pose7D compareShift, float maxTranslationX, float maxTranslationY, float maxTranslationZ, float maxRotationX, float maxRotationY, float maxRotationZ);
    bool LoadKungfuData(std::string camName, int partAlignIdx);

    bool ValidateAlignResult();
    bool ValidateShiftInRange(int alignIdx, AlignerSettings &alignerSettings, const Pose7D &pose);
    bool validateTShift(const std::string poseString, float distance, float threshold);
    bool validateRShift(const std::string poseString, float angle, float threshold);
    bool validateAlignScore(float threshold);

#ifdef BUILD_OMM_VALID
    bool Fill2DImageBuffer(cv::Mat mat, int channel, unsigned char* buffer, int width, int height);
    bool LoadScanViewData(std::string scanDataPath, std::string scanIdx);
    bool Render2DData(bool isKungfuData, bool isApplyMask, bool isDepthMap,  int channel, unsigned char* buffer, int width, int height);
    bool Render2DTexture(bool isApplyMask, int channel, unsigned char* buffer, int width, int height);
    bool Render2DDepthMap(bool isApplyMask, int channel, unsigned char* buffer, int width, int height);
    bool RenderKungfu(int channel, unsigned char* buffer, int width, int height);
    bool RenderPointCloud(bool isApplyMask, float* outPositions, float* outColors, int width, int height);
    bool ValidateMaskStatus();
    bool UpdateKungfuData(std::string scanDataPath, std::string dataIdx);
    bool SaveKungfu(std::string scanDataPath, std::string scanIdx, unsigned char* buffer, int width, int height);
#endif

#ifdef Debug3D
    void CoPickToOpen3D(std::shared_ptr<std::vector<copick3d::PointNormal>> copickPointCloud, open3d::geometry::PointCloud &open3dPointCloud, Eigen::Vector3d color);
    void VisualizePointCloud(const std::string windowName, std::shared_ptr<const open3d::geometry::PointCloud> cloud, bool watchOpposite);
#endif

private:
    // bool GetSensor3dAccess(const int camIdx);
    // void SetSensor3dAccess(const int camIdx, const bool flag);
    //
    // bool GetReadyEstimateShift();
    // void SetReadyEstimateShift(const bool flag);
    //
    // bool ResetSourceData();
    // bool ResetRefData();

    std::string _sensorType;
    std::map<std::string, Sensor3d *> _sensor;
    std::vector<std::string> _brokenCams;
    std::string *_brokenCamNames;
    Estimator *_estimator;
    Transform *_transformRef;
    Transform *_transformSource;
    std::unique_ptr<OmmMaskData> _maskData;

    int _carType;
    int _scanIdx;
    int _countIdx;
    std::map<int, std::string> _carNames;

    EngineSettings _engineSettings;
    std::map<std::string, RobotSettings> _robotSettingsBuffer;
    std::map<std::string, CamSettings> _camSettingsBuffer;
    std::map<int, std::map<int, std::map<std::string, ScanSettings>>> _scanSettingsBuffer; // CarType, ScanIdx, CamName
    std::map<int, std::map<int, AlignerSettings>> _alignerSettingsBuffer;                  // CarType, ScanIdx
    std::map<int, std::map<int, CountSettings>> _countSettingsBuffer;                      // CarType, ScanIdx

    std::map<int, std::map<int, TwoScanGapCheckSettings>> _twoScanGapCheckSettingsBuffer; // CarType, ScanIdx
    std::map<int, std::map<int, OneScanGapCheckSettings>> _oneScanGapCheckSettingsBuffer; // CarType, ScanIdx
    std::map<std::string, std::map<std::string, std::string>> _robotBaseCaliFilePath;     // RobotNameTo, RobotNameFrom, Cali

    // std::map<int, std::atomic<bool>> _sensor3dAccessFlag;
    // std::atomic<bool> _isReadyEstimateShift;
    std::string _ScanDataFolder;
    double _fitnessScore;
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

    bool ReadyTransform(int scanIdx, int alignIdx, std::string camName, bool isIndividualAlign);
    // bool ReadyEstimator();
    //
    bool CalPointCloudBundle(const Scan3DMapBundle &image3D, PointCloudBundle &point3D, bool isRef);
    bool CalPointCloudBundlePartMask(const Scan3DMapBundle &image3D, const cv::Mat &refMap, PointCloudBundle &point3D, bool isRef);

    void SamplingPointCloud(const Scan3DMapBundle &map3D, const cv::Mat &refMap, const float minDepth, const float maxDepth,
                            int samplingRate, int samplingRateFiner, int samplingRateReduced,
                            std::vector<copick3d::PointNormal> &pointCloud,
                            std::vector<copick3d::PointNormal> &pointCloudFiner,
                            std::vector<copick3d::PointNormal> &pointCloudReduced);

    void TransformPointCloud(const PointCloudBundle &pointCloudBundleOrigin, PointCloudBundle &pointCloudBundleTrans, const Eigen::Matrix4d &transformMatrix);

    void MergePointCloud(PointCloudBundle &pointCloudBundleBase, const PointCloudBundle &pointCloudBundleToAdd);
    bool CompareRefAndSourceTransform(std::string camName, Eigen::Matrix4d TacRef, Eigen::Matrix4d TacSource);
    bool ComparePose(Pose7D pose1, Pose7D pose2, bool isRadian);
    bool CompareTransformMatrix(Eigen::Matrix4d T1, Eigen::Matrix4d T2, double diffThreshold = 0.1);

    bool CalScanShift(int scanIdx, std::string camName, int &scanCount, Eigen::Vector3f &scanShiftSum);
    Eigen::Matrix4d GetShiftTransform(int scanCount, Eigen::Vector3f scanShiftSum);

    std::vector<int> StringToIntVector(const std::string &scanPoint);
    std::vector<float> StringToFloatVector(const std::string &scanPoint);
    bool CheckSplitSize(int minSize, const std::string &strSettingValue, std::string base, std::string compare);
    AlignerSettings OneScanGapCheckToAlign(OneScanGapCheckSettings settings);
    bool ValidateOneScanGapCheckSettings(OneScanGapCheckSettings settings);

    Eigen::Matrix4d CalcInitialTransformationByScanShift(std::vector<int> useScanIdx, std::vector<std::string> validatedCamList);
    Pose7D CalcValidationPoseByScanShift(std::vector<int> useScanIdx, std::vector<std::string> validatedCamList, Eigen::Matrix4d initialTransformation);
    bool SelectScanIdxAndCam(std::vector<int> useScanIdx, std::vector<std::string> validatedCamList, int &selectedScanIdx, std::string &selectedCamName);

    // map getter
    bool GetCarName(int carIdx, std::string &carName);
    bool GetRobotSettings(std::string robotName, RobotSettings &robotSettings);
    bool GetCamSettings(std::string camName, CamSettings &camSettings);

    bool GetAlinerBaseRobot(int scanIdx, std::string &robotName);
    bool GetAlinerBasePose(int scanIdx, std::string robotName, Pose7D &pose);

    bool GetScanSettings(int carType, int scanIdx, std::string camName, ScanSettings &scanSettings);
    bool GetAlignerSettings(int carType, int scanIdx, AlignerSettings &alignerSettings);
    bool GetTwoScanGapCheckSettings(int carType, int scanIdx, TwoScanGapCheckSettings &twoScanGapCheckSettings);
    bool GetOneScanGapCheckSettings(int carType, int scanIdx, OneScanGapCheckSettings &oneScanGapCheckSettings);

    bool GetRobotBaseCaliFilePath(std::string robotNameTo, std::string robotNameFrom, std::string &robotBaseCaliFilePath);
    bool GetCountSettings(int carType, int scanIdx, CountSettings &countSettings);

    bool GetCaliFileRef(int scanIdx, std::string camName, std::string &caliFileRef);

    bool GetScanPoseRef(int scanIdx, std::string camName, Pose7D &scanPoseRef);
    bool GetScanPoseSource(int scanIdx, std::string camName, Pose7D &scanPoseSource);

    bool GetPartRefMask(int scanIdx, std::string camName, int partIdx, std::shared_ptr<cv::Mat> &refMask);
    bool GetImage3DRef(int scanIdx, std::string camName, Scan3DMapBundle &image3DRef);
    bool GetImage3DSource(int scanIdx, std::string camName, Scan3DMapBundle &image3DSource);
    bool GetPoint3DRef(int scanIdx, std::string camName, PointCloudBundle &point3DRef);
    bool GetPoint3DSource(int scanIdx, std::string camName, PointCloudBundle &point3DSource);

    bool GetPoint3DSourceMasterView(int scanIdx, std::string camName, std::vector<copick3d::PointNormal> *&point3DSourceMasterView);
    bool GetPoint3DSourceAligned(int scanIdx, std::string camName, std::vector<copick3d::PointNormal> *&point3DSourceAligned);
    bool GetPoint3DSourceOriginView(int scanIdx, std::string camName, std::vector<copick3d::PointNormal> *&point3DSourceOrigin);

    Eigen::Matrix4d GetAlignResult(int fromAlignIdx, int toAlignIdx, std::string toRobotName = "");
    Eigen::Matrix4d TransformAlignResult(const Eigen::Matrix4d &alignResult, const Eigen::Matrix4d &Tb1b2, const Eigen::Matrix4d &Tba1, const Eigen::Matrix4d &Tba2);

};

static struct PoseValidationItem
{
    std::string name;
    double value;
    float maxLimit;
    bool isTranslation;
};

static struct OneScanGapCheckValidationItem
{
    std::string name;
    std::string value;
};

#endif