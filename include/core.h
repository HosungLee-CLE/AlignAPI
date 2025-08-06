#ifndef CORE_H_
#define CORE_H_

#ifdef _WINDLL
#define DLLAPI extern "C" __declspec(dllexport)
#else
#define DLLAPI
#endif

#include <common_lib.h>
#include <point_types.h>

#include <windows.h>
#include <string>
#include <sstream>
#include <iostream>
#include <fstream>
#include <filesystem>
#include <chrono>
#include <vector>
#include <thread>

using namespace copick3d;

// enum

enum class LogType
{
    ALL = 0,
    CAM = 1,
    RBT = 2,
    PLC = 3,
    CFG = 4,
    REC = 5,
    SET = 6,
    CAL = 7,
    CNT = 8,
    GAP = 9,
    GUI = 10,
    API = 11,
    ENG = 12,
    EST = 13,
    TRS = 14,
    S3D = 15,
    CP3 = 16,
    OF3 = 17,
    SOL = 18,
    MSK = 19
};

enum class SeverityLevel
{
    DEBUG = 0,
    INFO = 1,
    WARNING = 2,
    ERR = 3,
    FATAL = 4
};

enum class InstallMode
{
    SAME_SCAN_INSTALL = 0,
    DIFF_SCAN_INSTALL = 1,
    INVALID = -1
};

enum class AngleUnit
{
    Degree = 0,
    Radian = 1
};

//AngleUnit

// struct
struct Pose7D
{
    Pose7D();
    ~Pose7D();
    Pose7D(double tx_, double ty_, double tz_, double rx_, double ry_, double rz_, double r7_);
    Pose7D(const Pose7D &pose);

    double tx, ty, tz;
    double rx, ry, rz, r7;
};

struct TransformMatrix
{
    // Matrix4d();
    //~Matrix4d();
    //  Pose7D(double tx_, double ty_, double tz_, double rx_, double ry_, double rz_, double r7_);
    //  Pose7D(const Pose7D &pose);
    double GetValue(int row, int col);
    bool SetValue(int row, int col, double Value);

    // double value11, value12, value13, value14;
    // double value21, value22, value23, value24;
    // double value31, value32, value33, value34;
    // double value41, value42, value43, value44;

    double data[4][4] = {0};
};

std::ostream &operator<<(std::ostream &os, const Pose7D &pose);

// callback
static std::atomic_flag lock_callback_access = ATOMIC_FLAG_INIT;

typedef void (*WriteLogCallback)(const char *log, int type, int severity, const char *caller);
extern WriteLogCallback s_writeLog;

std::string GetCurrentMillTime();

void WriteLog(const char *msg, LogType type, SeverityLevel severity, const char *caller);
void WriteLog(const std::string &msg, LogType type, SeverityLevel severity, const char *caller);
void WriteLog(std::stringstream &msg, LogType type, SeverityLevel severity, const char *caller);

void WriteLog(std::stringstream &msg, LogType type, SeverityLevel severity, const char *caller, std::ofstream &logFile);

void WriteFunctionStartLog(LogType logType, const char *caller);
void WriteFunctionStartLog(LogType logType, const char *caller, int carType, int scanIdx);
void WriteFunctionEndLog(LogType logType, const char *caller);
void WriteFunctionSuccesLog(LogType logType, const char *caller);
void WriteFunctionFailedLog(LogType logType, const char *caller, const char *reason);
void WriteEnginePointerNullLog(const char *caller);
void WriteFakeFunctionLog(const char *caller);

bool ReadPose(const std::string &filePath, Pose7D &pose);
bool WritePose(const std::string &filePath, const Pose7D &pose);

bool CheckFolderExists(const char *folderPath);
bool CheckFileExists(const char *filePath);
bool CheckScanFilesExists(const std::string &scanTextureFilePath);
bool ValidatePathPrintable(const std::string &path);

Eigen::Matrix4d TransformMatrixToEigen(TransformMatrix matrix);
TransformMatrix EigenToTransformMatrix(Eigen::Matrix4d matrix);

bool SplitOptPolicy(std::string optPolicyChar, std::vector<double> &optPolicyVector);

typedef void (*SendCameraStateCallback)(const char *state_yaml);
extern SendCameraStateCallback s_sendCameraState;

template <typename Scalar = double>
Eigen::Matrix<Scalar, 4, 4> loadTransform(const std::string transform_filepath, const std::string name = "ArmTipToMarkerTagTransform")
{
    cv::FileStorage fs(transform_filepath, cv::FileStorage::READ);
    std::stringstream message;
    if (!fs.isOpened())
    {
        message << "Loading Extrinsic Calibration File Failed From: " << transform_filepath;
        WriteLog(message, LogType::ENG, SeverityLevel::ERR, __func__);

        message << "Checking and resetting file path: " << transform_filepath;
        WriteLog(message, LogType::SOL, SeverityLevel::INFO, __func__);
        return Eigen::Matrix<Scalar, 4, 4>::Identity();
    }

    cv::Mat T_cv;
    fs[name] >> T_cv;

    Eigen::Matrix4d T_eigen;
    cv::cv2eigen(T_cv, T_eigen);

    Eigen::Matrix<Scalar, 4, 4> T_eigen_scalar = T_eigen.cast<Scalar>();

    fs.release();

    return T_eigen_scalar;
}

template <typename Scalar = double>
void writeTransform(const Eigen::Matrix<Scalar, 4, 4> &transform, const std::string &filename)
{
    cv::FileStorage fs(filename, cv::FileStorage::WRITE);

    std::cerr << "FULL CONVERGENCE REPORT \"" << "\"...\n";
    std::cerr << "Writing calibration to \"" << filename << "\"...\n";

    if (fs.isOpened())
    {
        cv::Mat_<double> t1cv = cv::Mat_<double>::ones(4, 4);
        // cv::eigen2cv(transform.matrix(), t1cv);
        cv::eigen2cv(transform, t1cv);
        // t1cv.rowRange(0, 3).colRange(3, 4) *= 1e3;

        fs << "ArmTipToMarkerTagTransform" << t1cv;

        fs.release();
    }
}

#endif
