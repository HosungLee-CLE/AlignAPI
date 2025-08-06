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

// DLLAPI void *MakeEnginePointer();
DLLAPI void *GetEnginePointer();
// DLLAPI bool DeleteEnginePointer(void *enginePointer);
DLLAPI char *GetEngineAPIVersion();

DLLAPI bool SetLogCallback(WriteLogCallback callback);

// InputOut Test
DLLAPI bool CheckPoseParameter(void *enginePointer, Pose7D inputPose, Pose7D &outputPose);
DLLAPI bool CheckMatrixParameter(void *enginePointer, TransformMatrix inputMatrix, TransformMatrix &outputMatrix);
DLLAPI bool CheckPointCloudParameter(void *enginePointer, copick3d::PointNormalColor *inputPointCloud, int inputLength, copick3d::PointNormalColor *&outputPointCloud, int &outputLength);

// Transform
DLLAPI bool PoseToMatrix(void *enginePointer, Pose7D pose, TransformMatrix &matrix, RotationRepresentation rotationMode, AngleUnit unit);
DLLAPI bool MatrixToPose(void *enginePointer, TransformMatrix matrix, Pose7D &pose, RotationRepresentation robotMaker, AngleUnit unit);
DLLAPI bool Multiplication(void *enginePointer, TransformMatrix matrixA, TransformMatrix matrixB, TransformMatrix &matrixAB);

DLLAPI bool TransformPointCloud(void *enginePointer, copick3d::PointNormalColor *inputPointCloud, int inputLength, copick3d::PointNormalColor *&outputPointCloud, int &outputLength, TransformMatrix transformMatrix);

// Align
DLLAPI bool MergePointCloud(void *enginePointer, copick3d::PointNormalColor **dataPtrList, int *dataLengthList, int listLength, copick3d::PointNormalColor *&outputPointCloud, int &outputLength);

DLLAPI bool FilterPointCloud(void *enginePointer, copick3d::PointNormalColor *input, int inputLength, copick3d::PointNormalColor *&output, int &outputLength,
                             unsigned char *validMaskBuffer, int validMaskWidth, int validMaskHeight,
                             unsigned char *fillterMaskBuffer, int fillterMaskWidth, int fillterMaskHeight, int minDepth, int maxDepth, int samplingStep);

DLLAPI bool EstimatePointCloudShift(void *enginePointer, copick3d::PointNormalColor *source, int sourceLength, copick3d::PointNormalColor *refer, int referLength,
                                    TransformMatrix initialTransform, TransformMatrix &Matrix4X4, double &score,
                                    const char *reducedOptPolicy, const char *finerOptPolicy, const char *finalOptPolicy,
                                    int reducedMaxNumIterations, int finerMaxNumIterations, int finalMaxNumIterations);

void FakeWriteLogCallback(const char *log, int type, int severity, const char *caller);
void GetFakePoses(Pose7D *updatingPoses);
void MakePointCloud(std::vector<copick3d::PointNormal> &pointCloud, int minX, int maxX, int minY, int maxY, int z);
void GetFakePointCloudTarget(std::vector<copick3d::PointNormal> *&pointCloud);
void GetFakePointCloudSource(std::vector<copick3d::PointNormal> *&pointCloud);
void GetFakePointCloudSourceAligned(std::vector<copick3d::PointNormal> *&pointCloud);

#endif