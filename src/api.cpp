#include "api.h"

WriteLogCallback s_writeLog = (WriteLogCallback)FakeWriteLogCallback;
SendCameraStateCallback s_sendCameraState = NULL; // (SendCameraStateCallback)FakeSendCameraStateCallback;
bool isFake = false;
Engine *engine = new Engine();

std::vector<copick3d::PointNormal> fakePointCloudTarget;
std::vector<copick3d::PointNormal> fakePointCloudSource;
std::vector<copick3d::PointNormal> fakePointCloudSourceAligned;

DLLAPI void SetFakeMode(bool bFake)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::API, __func__);
    isFake = bFake;

    if (isFake)
    {
        msg << "isFake: " << bFake;
        WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
    }
    else
    {
        msg << "isFake: " << bFake;
        WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
    }
}

DLLAPI void *GetEnginePointer()
{
    std::stringstream msg;

    engine = new Engine();

    std::stringstream versionStream;
    int major = (int)MYPROJECT_VERSION_MAJOR;
    int minor = (int)MYPROJECT_VERSION_MINOR;
    int patch = (int)MYPROJECT_VERSION_PATCH;
    versionStream << major << "." << minor << "." << patch;

    msg << "API Version [" << versionStream.str() << "] ";
    WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
    return (void *)engine;
}

// DLLAPI void *GetEnginePointer()
//{
//     WriteFunctionStartLog(LogType::API, __func__);
//
//     if (engine == nullptr)
//     {
//         std::stringstream msg;
//         msg << "Engine Not Initialized GetEnginePointer Failed";
//         WriteLog(msg, LogType::API, SeverityLevel::ERR, __func__);
//
//         msg << "Requesting bug fix for 'GetEnginePointer Failed' to SW Part.";
//         WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
//     }
//
//     return (void *)engine;
// }

// DLLAPI bool DeleteEnginePointer(void *enginePointer)
//{
//     WriteFunctionStartLog(LogType::API, __func__);
//
//     if (enginePointer == nullptr)
//     {
//         WriteEnginePointerNullLog(__func__);
//         return false;
//     }
//     else
//     {
//         Engine *engine = static_cast<Engine *>(enginePointer);
//         delete engine;
//         WriteFunctionEndLog(LogType::API, __func__);
//         return true;
//     }
// }

DLLAPI char *GetEngineAPIVersion()
{
    WriteFunctionStartLog(LogType::API, __func__);

    std::stringstream versionStream;
    int major = (int)MYPROJECT_VERSION_MAJOR;
    int minor = (int)MYPROJECT_VERSION_MINOR;
    int patch = (int)MYPROJECT_VERSION_PATCH;
    versionStream << major << "." << minor << "." << patch;

    std::cout << versionStream.str() << std::endl;

    return const_cast<char *>(versionStream.str().c_str());
}

DLLAPI bool SetLogCallback(WriteLogCallback callback)
{
    std::stringstream msg;

    if (callback == nullptr)
    {
        msg << "callback is nullptr. SET CALLBACK FAILED";
        WriteLog(msg, LogType::API, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'SetLogCallback Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);

        return false;
    }
    else
    {
        s_writeLog = callback;
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool CheckPoseParameter(void *enginePointer, Pose7D inputPose, Pose7D &outputPose)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::API, __func__);

    // Check input Pose
    {
        msg << "input Pose";
        msg << " tx: " << inputPose.tx;
        msg << " ty: " << inputPose.ty;
        msg << " tz: " << inputPose.tz;
        msg << " rx: " << inputPose.rx;
        msg << " ry: " << inputPose.ry;
        msg << " rz: " << inputPose.rz;
        msg << " r7: " << inputPose.r7;
        WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
    }

    // Set output Pose value
    outputPose.tx = 1.1;
    outputPose.ty = 2.2;
    outputPose.tz = 3.3;
    outputPose.rx = 4.4;
    outputPose.ry = 5.5;
    outputPose.rz = 6.6;
    outputPose.r7 = 7.7;

    msg << "output Pose";
    msg << " tx: " << outputPose.tx;
    msg << " ty: " << outputPose.ty;
    msg << " tz: " << outputPose.tz;
    msg << " rx: " << outputPose.rx;
    msg << " ry: " << outputPose.ry;
    msg << " rz: " << outputPose.rz;
    msg << " r7: " << outputPose.r7;
    WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);

    WriteFunctionEndLog(LogType::API, __func__);
    return true;
}

DLLAPI bool CheckMatrixParameter(void *enginePointer, TransformMatrix inputMatrix, TransformMatrix &outputMatrix)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::API, __func__);

    // Check input Matrix
    {
        msg << "input Matrix";
        msg << inputMatrix.GetValue(0, 0) << " " << inputMatrix.GetValue(0, 1) << " " << inputMatrix.GetValue(0, 2) << " " << inputMatrix.GetValue(0, 3) << " " << std::endl;
        msg << inputMatrix.GetValue(1, 0) << " " << inputMatrix.GetValue(1, 1) << " " << inputMatrix.GetValue(1, 2) << " " << inputMatrix.GetValue(1, 3) << " " << std::endl;
        msg << inputMatrix.GetValue(2, 0) << " " << inputMatrix.GetValue(2, 1) << " " << inputMatrix.GetValue(2, 2) << " " << inputMatrix.GetValue(2, 3) << " " << std::endl;
        msg << inputMatrix.GetValue(3, 0) << " " << inputMatrix.GetValue(3, 1) << " " << inputMatrix.GetValue(3, 2) << " " << inputMatrix.GetValue(3, 3) << " " << std::endl;
        WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
    }

    // Set output Matrix value
    outputMatrix.SetValue(0, 0, 1.1);
    outputMatrix.SetValue(0, 1, 1.2);
    outputMatrix.SetValue(0, 2, 1.3);
    outputMatrix.SetValue(0, 3, 1.4);

    outputMatrix.SetValue(1, 0, 2.1);
    outputMatrix.SetValue(1, 1, 2.2);
    outputMatrix.SetValue(1, 2, 2.3);
    outputMatrix.SetValue(1, 3, 2.4);

    outputMatrix.SetValue(2, 0, 3.1);
    outputMatrix.SetValue(2, 1, 3.2);
    outputMatrix.SetValue(2, 2, 3.3);
    outputMatrix.SetValue(2, 3, 3.4);

    outputMatrix.SetValue(3, 0, 4.1);
    outputMatrix.SetValue(3, 1, 4.2);
    outputMatrix.SetValue(3, 2, 4.3);
    outputMatrix.SetValue(3, 3, 4.4);

    msg << "output Matrix";
    msg << outputMatrix.GetValue(0, 0) << " " << outputMatrix.GetValue(0, 1) << " " << outputMatrix.GetValue(0, 2) << " " << outputMatrix.GetValue(0, 3) << " " << std::endl;
    msg << outputMatrix.GetValue(1, 0) << " " << outputMatrix.GetValue(1, 1) << " " << outputMatrix.GetValue(1, 2) << " " << outputMatrix.GetValue(1, 3) << " " << std::endl;
    msg << outputMatrix.GetValue(2, 0) << " " << outputMatrix.GetValue(2, 1) << " " << outputMatrix.GetValue(2, 2) << " " << outputMatrix.GetValue(2, 3) << " " << std::endl;
    msg << outputMatrix.GetValue(3, 0) << " " << outputMatrix.GetValue(3, 1) << " " << outputMatrix.GetValue(3, 2) << " " << outputMatrix.GetValue(3, 3) << " " << std::endl;
    WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);

    WriteFunctionEndLog(LogType::API, __func__);
    return true;
}

DLLAPI bool CheckPointCloudParameter(void *enginePointer, copick3d::PointNormalColor *inputPointCloud, int inputLength, copick3d::PointNormalColor *&outputPointCloud, int &outputLength)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::API, __func__);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        static_cast<Engine *>(enginePointer)->CheckPointCloudParameter(inputPointCloud, inputLength, outputPointCloud, outputLength);
        return true;
    }
}

DLLAPI bool PoseToMatrix(void *enginePointer, Pose7D pose, TransformMatrix &matrix, RotationRepresentation rep, AngleUnit unit)
{
    Eigen::Matrix<double, 7, 1> poseMatrix;
    poseMatrix << pose.tx, pose.ty, pose.tz, pose.rx, pose.ry, pose.rz, pose.r7;

    if (unit == AngleUnit::Degree)
    {
        poseMatrix(3) = pose.rx * static_cast<double>(EIGEN_PI / 180.0);
        poseMatrix(4) = pose.ry * static_cast<double>(EIGEN_PI / 180.0);
        poseMatrix(5) = pose.rz * static_cast<double>(EIGEN_PI / 180.0);
    }

    Eigen::Matrix<double, 4, 4> transformation = Eigen::Matrix<double, 4, 4>::Identity();
    Eigen::Matrix<double, 3, 1> rotationVector = poseMatrix.block(3, 0, 3, 1) * 1.0;
    Eigen::Matrix<double, 3, 3> rotationMatrix = RotationVectorToRotationMatrix(rotationVector, rep);

    transformation.block(0, 0, 3, 3) = rotationMatrix * static_cast<double>(1.0);
    transformation(0, 3) = poseMatrix(0);
    transformation(1, 3) = poseMatrix(1);
    transformation(2, 3) = poseMatrix(2);

    matrix = EigenToTransformMatrix(transformation);

    return true;
}

DLLAPI bool MatrixToPose(void *enginePointer, TransformMatrix matrix, Pose7D &pose, RotationRepresentation rep, AngleUnit unit)
{
    Eigen::Matrix4d transformation = TransformMatrixToEigen(matrix);
    Eigen::Matrix3d rotationMatrix = transformation.block(0, 0, 3, 3) * 1.0;
    Eigen::Vector3d rotationVector;
    if (unit == AngleUnit::Degree)
    {
        rotationVector = RotationMatrixToRotationVector<double, false, false, false>(rotationMatrix, rep) * 180.0 / EIGEN_PI;
    }
    else if (unit == AngleUnit::Radian)
    {
        rotationVector = RotationMatrixToRotationVector<double, false, false, false>(rotationMatrix, rep);
    }
    else
    {
        return false;
    }

    pose.tx = transformation(0, 3);
    pose.ty = transformation(1, 3);
    pose.tz = transformation(2, 3);
    pose.rx = rotationVector(0);
    pose.ry = rotationVector(1);
    pose.rz = rotationVector(2);

    return true;
}

DLLAPI bool Multiplication(void *enginePointer, TransformMatrix matrixA, TransformMatrix matrixB, TransformMatrix &matrixAB)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::API, __func__);

    Eigen::Matrix4d EigenMatA = TransformMatrixToEigen(matrixA);
    Eigen::Matrix4d EigenMatB = TransformMatrixToEigen(matrixB);
    Eigen::Matrix4d EigenMatAB = EigenMatA * EigenMatB;
    matrixAB = EigenToTransformMatrix(EigenMatAB);

    return true;
}

DLLAPI bool TransformPointCloud(void *enginePointer, copick3d::PointNormalColor *inputPointCloud, int inputLength, copick3d::PointNormalColor *&outputPointCloud, int &outputLength, TransformMatrix transformMatrix)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::API, __func__);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        static_cast<Engine *>(enginePointer)->TransformPointCloud(inputPointCloud, inputLength, outputPointCloud, outputLength, transformMatrix);
    }

    return false;
}

DLLAPI bool MergePointCloud(void *enginePointer, copick3d::PointNormalColor **dataPtrList, int *dataLengthList, int listLength, copick3d::PointNormalColor *&outputPointCloud, int &outputLength)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::API, __func__);

        if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        static_cast<Engine *>(enginePointer)->MergePointCloud(dataPtrList, dataLengthList, listLength, outputPointCloud, outputLength);
    }

    return false;
}

DLLAPI bool FilterPointCloud(void *enginePointer, copick3d::PointNormalColor *input, int inputLength, copick3d::PointNormalColor *&output, int &outputLength,
                             unsigned char *validMaskBuffer, int validMaskWidth, int validMaskHeight,
                             unsigned char *fillterMaskBuffer, int fillterMaskWidth, int fillterMaskHeight, int minDepth, int maxDepth, int samplingStep)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::API, __func__);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        static_cast<Engine *>(enginePointer)->FilterPointCloud(input, inputLength, output, outputLength, validMaskBuffer, validMaskWidth, validMaskHeight, fillterMaskBuffer, fillterMaskWidth, fillterMaskHeight, minDepth, maxDepth, samplingStep);
    }

    return true;
}

DLLAPI bool EstimatePointCloudShift(void *enginePointer, copick3d::PointNormalColor *source, int sourceLength, copick3d::PointNormalColor *refer, int referLength,
                                    TransformMatrix initialTransform, TransformMatrix &Matrix4X4, double &score,
                                    const char *reducedOptPolicy, const char *finerOptPolicy, const char *finalOptPolicy,
                                    int reducedMaxNumIterations, int finerMaxNumIterations, int finalMaxNumIterations)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::API, __func__);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        static_cast<Engine *>(enginePointer)->EstimatePointCloudShift(source, sourceLength, refer, referLength, initialTransform, Matrix4X4, score, reducedOptPolicy, finerOptPolicy, finalOptPolicy, reducedMaxNumIterations, finerMaxNumIterations, finalMaxNumIterations);
    }

    return true;
}


void FakeWriteLogCallback(const char *log, int type, int severity, const char *caller)
{
    // wchar_t* to char* conversion
    // int size = WideCharToMultiByte(CP_ACP, 0, log, -1, NULL, 0, NULL, NULL);
    // char *cLog = new char[size];
    // WideCharToMultiByte(CP_ACP, 0, log, -1, cLog, size, NULL, NULL);
    // file open

    std::cout << log << std::endl;

    // delete[] cLog;
}

void GetFakePoses(Pose7D *updatingPoses)
{
    updatingPoses->tx = 1.1;
    updatingPoses->ty = -2.2;
    updatingPoses->tz = 3.3;
    updatingPoses->rx = -0.1;
    updatingPoses->ry = 0.2;
    updatingPoses->rz = -0.3;
    updatingPoses->r7 = -7.7;
}

void MakePointCloud(std::vector<copick3d::PointNormal> &pointCloud, int minX, int maxX, int minY, int maxY, int z)
{
    if (z <= 0)
    {
        // warning;
    }

    pointCloud.clear();
    for (int x = minX; x < maxX; x++)
    {
        for (int y = minY; y < maxY; y++)
        {
            copick3d::PointNormal point;
            point.x = x;
            point.y = y;
            point.z = z;
            point.nx = 0.0;
            point.ny = 0.0;
            point.nz = -1.0;
            pointCloud.push_back(point);
        }
    }
}

void GetFakePointCloudTarget(std::vector<copick3d::PointNormal> *&pointCloud)
{
    MakePointCloud(fakePointCloudTarget, -10, 10, -10, 10, 400);
    pointCloud = &fakePointCloudTarget;
}

void GetFakePointCloudSource(std::vector<copick3d::PointNormal> *&pointCloud)
{
    MakePointCloud(fakePointCloudSource, -5, 15, -10, 10, 400);
    pointCloud = &fakePointCloudSource;
}

void GetFakePointCloudSourceAligned(std::vector<copick3d::PointNormal> *&pointCloud)
{
    MakePointCloud(fakePointCloudSourceAligned, -10, 10, -5, 15, 400);
    pointCloud = &fakePointCloudSourceAligned;
}
