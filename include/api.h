#pragma once

#ifndef API_H_
#define API_H_

#ifdef _WINDLL
#define DLLAPI extern "C" __declspec(dllexport)
#else
#define DLLAPI
#endif

#include "version.h"
#include "engine.h"

DLLAPI void SetFakeMode(bool bFake);

DLLAPI bool SetEngineType(const char *sensor3dType);
DLLAPI void *GetEnginePointer();
DLLAPI bool DeleteEnginePointer(void *enginePointer);
DLLAPI char *GetEngineAPIVersion();
DLLAPI const char *GetBrokenCamNames(void *enginePointer);

DLLAPI bool SetLogCallback(WriteLogCallback callback);
DLLAPI bool SetSendCameraStateCallback(SendCameraStateCallback callback);

DLLAPI bool SetCarType(void *enginePointer, int carType);
DLLAPI bool SetScanIndex(void *enginePointer, int scanIdx);
DLLAPI bool SetCarName(void *enginePointer, int carType, const char *carName);
DLLAPI bool SetCountIndex(void *enginePointer, int countIdx);

DLLAPI bool SetEngineSettings(void *enginePointer, const EngineSettings settings);
DLLAPI bool AddRobotSettings(void *enginePointer, const char *robotName, const RobotSettings settings);
DLLAPI bool AddCamSettings(void *enginePointer, const char *camName, const CamSettings settings);
DLLAPI bool AddScanSettings(void *enginePointer, int carType, int scanIdx, const char *camName, const ScanSettings settings);
DLLAPI bool AddAlignerSettings(void *enginePointer, int carType, int scanIdx, const AlignerSettings settings);
DLLAPI bool AddCountSettings(void *enginePointer, int carType, int scanIdx, const CountSettings settings);
DLLAPI bool AddTwoScanGapCheckSettings(void *enginePointer, int carType, int scanIdx, const TwoScanGapCheckSettings settings);
DLLAPI bool AddOneScanGapCheckSettings(void *enginePointer, int carType, int scanIdx, const OneScanGapCheckSettings settings);
DLLAPI bool SetRobotBaseCali(void *enginePointer, const char *robotNameTo, const char *robotNameFrom, const char *caliFilePath);
DLLAPI bool SetBaseFolder(void *enginePointer, const char *folderPath);

//
DLLAPI bool ConnectCamAll(void *enginePointer);
DLLAPI bool DisconnectCamAll(void *enginePointer);
DLLAPI bool CheckCamConnectionAll(void *enginePointer);

DLLAPI bool ConnectCam(void *enginePointer, const char *camName);
DLLAPI bool DisconnectCam(void *enginePointer, const char *camName);
DLLAPI bool CheckCamConnection(void *enginePointer, const char *camName);

DLLAPI bool ApplyScanSettingsAll(void *enginePointer);                   // All Cam, Current CarType, ScanIdx
DLLAPI bool ApplyScanSettings(void *enginePointer, const char *camName); // Current CarType, ScanIdx

DLLAPI bool Scan3D(void *enginePointer, const char *camName, Pose7D pose, const bool isRef, const bool save);
DLLAPI bool GetScanData(void *enginePointer, int scanIdx, const char *camName, std::vector<copick3d::PointNormal> *&scanData);

DLLAPI bool ResetScanDataAll(void *enginePointer);
DLLAPI bool ResetScanData(void *enginePointer, const char *camName);

// Estimate, Estimate 를 하지 않는 ScanIdx라면 warring messga
DLLAPI bool LoadRefData(void *enginePointer, const char *camName);                                    // current carType, scanIdx
DLLAPI bool InfoAlinerBasePose(void *enginePointer, int scanIdx, const char *robotName, Pose7D pose); // scanIdx 관련 미리 줄수도 있음

// InfoInstallPose, InfoPartPlacePose
DLLAPI bool PrepareRenderData(void *enginePointer, int scanIdx, const char *camName);
DLLAPI bool EstimateShift(void *enginePointer, Pose7D *updatingPoses); // current scanIdx
DLLAPI bool ValidateAlignResult(void *enginePointer);

DLLAPI bool GetAlignData(void *enginePointer, const char *camName, int scanIdx, int pointTargetType,
                         std::vector<copick3d::PointNormal> *&pointTarget);

DLLAPI bool GetAlignScore(void *enginePointer, double &score, bool &isOk);
DLLAPI bool GetShiftValue(void *enginePointer, int scanIdx, const char *robotName, bool returnInstallBasePose, Pose7D &shift);
DLLAPI bool GetMultiplicationShiftValue(void *enginePointer, int scanIdx, const char *robotName, bool returnInstallBasePose, int bodyAlignIndex, int partAlignIndex, Pose7D &shift);

//
DLLAPI int CheckDistanceToObject(void *enginePointer, const char *camName);
DLLAPI bool TwoScanGapCheck(void *enginePointer);
DLLAPI bool OneScanGapCheck(void *enginePointer);


// Set FolderPath
DLLAPI bool SetScanDataPath(void *enginePointer, const char *path);
DLLAPI bool SetOfflineSensorPath(void *enginePointer, const char *path);

DLLAPI PointNormal GetPointNormalVectorValue(void *hVec, const int idx);
DLLAPI int GetPointNormalVectorLength(void *hVec);

void FakeWriteLogCallback(const char *log, int type, int severity, const char *caller);
void GetFakePoses(Pose7D *updatingPoses);
void MakePointCloud(std::vector<copick3d::PointNormal> &pointCloud, int minX, int maxX, int minY, int maxY, int z);
void GetFakePointCloudTarget(std::vector<copick3d::PointNormal> *&pointCloud);
void GetFakePointCloudSource(std::vector<copick3d::PointNormal> *&pointCloud);
void GetFakePointCloudSourceAligned(std::vector<copick3d::PointNormal> *&pointCloud);

// OMM
#ifdef BUILD_OMM_VALID
DLLAPI bool LoadScanViewData(void *enginePointer, const char *scanDataPath, const char *dataIdx);
DLLAPI bool UpdateKungfuData(void *enginePointer, const char *scanDataPath, const char *dataIdx);
DLLAPI bool Render2DData(void *enginePointer, bool isKungfuData, bool isApplyMask, bool isDepthMap, int channel, unsigned char* buffer, int width, int height);
DLLAPI bool RenderPointCloud(void *enginePointer, bool isApplyMask, float* outPositions, float* outColors, int width, int height);
DLLAPI bool SaveKungfu(void *enginePointer, const char *scanDataPath, const char *dataIdx, unsigned char* buffer, int width, int height);
#endif


#endif