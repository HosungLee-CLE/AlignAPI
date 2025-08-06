#include "core.h"

// Pose7D
Pose7D::Pose7D()
{
    tx = 0;
    ty = 0;
    tz = 0;
    rx = 0;
    ry = 0;
    rz = 0;
    r7 = 0;
}

Pose7D::~Pose7D()
{
}

Pose7D::Pose7D(double tx_, double ty_, double tz_, double rx_, double ry_, double rz_, double r7_)
{
    tx = tx_;
    ty = ty_;
    tz = tz_;
    rx = rx_;
    ry = ry_;
    rz = rz_;
    r7 = r7_;
}
Pose7D::Pose7D(const Pose7D &pose)
{
    tx = pose.tx;
    ty = pose.ty;
    tz = pose.tz;
    rx = pose.rx;
    ry = pose.ry;
    rz = pose.rz;
    r7 = pose.r7;
}

std::ostream &operator<<(std::ostream &os, const Pose7D &pose)
{
    os << pose.tx << " " << pose.ty << " " << pose.tz << " " << pose.rx << " " << pose.ry << " " << pose.rz << " " << pose.r7;
    return os;
}

double TransformMatrix::GetValue(int row, int col)
{
    if (row < 0 || row >= 4 || col < 0 || col >= 4)
    {
        throw std::out_of_range("Index out of range (0~3 allowed).");
    }

    return data[row][col];
}

bool TransformMatrix::SetValue(int row, int col, double Value)
{
    if (row < 0 || row >= 4 || col < 0 || col >= 4)
    {
        throw std::out_of_range("Index out of range (0~3 allowed).");
        return false;
    }

    data[row][col] = Value;
    return true;
}

std::string GetCurrentMillTime()
{
    const auto now = std::chrono::system_clock::now();
    time_t tm_now = std::chrono::system_clock::to_time_t(now);
    struct tm tstruct = *localtime(&tm_now);

    auto duration = now.time_since_epoch();
    auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(duration) % 1000;

    char temp[128];
    snprintf(temp, sizeof(temp), "%04d%02d%02d%02d%02d%02d%03ld",
             tstruct.tm_year + 1900, tstruct.tm_mon + 1, tstruct.tm_mday,
             tstruct.tm_hour, tstruct.tm_min, tstruct.tm_sec, millis.count());

    return std::string(temp);
}

void WriteLog(const char *msg, LogType type, SeverityLevel severity, const char *caller)
{
    while (lock_callback_access.test_and_set())
    {
    }
    if (s_writeLog != nullptr)
    {
        s_writeLog(msg, static_cast<int>(type), static_cast<int>(severity), caller);
    }
    std::cout << msg << std::endl;
    lock_callback_access.clear();
}

void WriteLog(const std::string &msg, LogType type, SeverityLevel severity, const char *caller)
{
    while (lock_callback_access.test_and_set())
    {
    }
    if (s_writeLog != nullptr)
    {
        s_writeLog(msg.c_str(), static_cast<int>(type), static_cast<int>(severity), caller);
    }
    std::cout << msg.c_str() << std::endl;
    lock_callback_access.clear();
}

void WriteLog(std::stringstream &msg, LogType type, SeverityLevel severity, const char *caller)
{
    while (lock_callback_access.test_and_set())
    {
    }
    if (s_writeLog != nullptr)
    {
        s_writeLog(msg.str().c_str(), static_cast<int>(type), static_cast<int>(severity), caller);
    }
    std::cout << msg.str() << std::endl;
    msg.str("");
    lock_callback_access.clear();
}

void WriteLog(std::stringstream &msg, LogType type, SeverityLevel severity, const char *caller, std::ofstream &logFile)
{
    while (lock_callback_access.test_and_set())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (logFile.is_open())
    {
        // get time
        std::string time = GetCurrentMillTime();
        // %04d%02d%02d%02d%02d%02d%03ld
        logFile << msg.str() << " (" << caller << ")" << " [" << time.substr(0, 4) << ":" << time.substr(4, 2) << ":" << time.substr(6, 2) << " " << time.substr(8, 2) << ":" << time.substr(10, 2) << ":" << time.substr(12, 2) << ":" << time.substr(14, 3) << "]" << std::endl;
    }
    msg.str("");
    lock_callback_access.clear();
}

void WriteFunctionStartLog(LogType logType, const char *caller)
{
    std::stringstream msg;
    msg << caller << " Called";
    WriteLog(msg, logType, SeverityLevel::DEBUG, caller);
}

void WriteFunctionStartLog(LogType logType, const char *caller, const int carType, const int scanIdx)
{
    std::stringstream msg;
    msg << "carType: " << carType << ", scanIdx: " << scanIdx << " " << caller << " Called";
    WriteLog(msg, logType, SeverityLevel::DEBUG, caller);
}

void WriteFunctionEndLog(LogType logType, const char *caller)
{
    std::stringstream msg;
    msg << caller << " Done";
    WriteLog(msg, logType, SeverityLevel::DEBUG, caller);
}

void WriteFunctionSuccesLog(LogType logType, const char *caller)
{
    std::stringstream msg;
    msg << caller << " SUCCEED";
    WriteLog(msg, logType, SeverityLevel::DEBUG, caller);
}

void WriteFunctionFailedLog(LogType logType, const char *caller, const char *reason)
{
    std::stringstream msg;
    msg << reason << " FAILED";
    WriteLog(msg, logType, SeverityLevel::WARNING, caller);
}

void WriteEnginePointerNullLog(const char *caller)
{
    std::stringstream msg;
    msg << "Engine Not Initialized";
    WriteLog(msg, LogType::API, SeverityLevel::ERR, caller);

    msg << "Requesting bug fix for 'WriteEnginePointerNullLog Failed' to SW Part.";
    WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
}

void WriteFakeFunctionLog(const char *caller)
{
    std::stringstream msg;
    msg << "Fake Function Call";
    WriteLog(msg, LogType::API, SeverityLevel::ERR, caller);

    msg << "Requesting bug fix for 'WriteFakeFunctionLog Failed' to SW Part.";
    WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
}

bool ReadPose(const std::string &filePath, Pose7D &pose)
{
    std::stringstream msg;

    std::ifstream inFile(filePath);
    if (!inFile)
    {
        msg << "FILE READ ERROR: " << filePath << std::endl;
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    Vector7d pose7d;
    inFile >> pose7d(0) >> pose7d(1) >> pose7d(2) >> pose7d(3) >> pose7d(4) >> pose7d(5) >> pose7d(6);

    pose.tx = pose7d(0);
    pose.ty = pose7d(1);
    pose.tz = pose7d(2);
    pose.rx = pose7d(3);
    pose.ry = pose7d(4);
    pose.rz = pose7d(5);
    pose.r7 = pose7d(6);
    inFile.close();
}

bool WritePose(const std::string &filePath, const Pose7D &pose)
{
    std::stringstream msg;

    std::ofstream outFile(filePath);
    if (!outFile)
    {
        msg << "Failed to open file: " << filePath << std::endl;
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    Vector7d pose7d;
    pose7d[0] = pose.tx;
    pose7d[1] = pose.ty;
    pose7d[2] = pose.tz;
    pose7d[3] = pose.rx;
    pose7d[4] = pose.ry;
    pose7d[5] = pose.rz;
    pose7d[6] = pose.r7;

    for (int i = 0; i < pose7d.size(); ++i)
    {
        outFile << pose7d[i];
        if (i < pose7d.size() - 1)
        {
            outFile << " ";
        }
    }
    outFile << std::endl;
    outFile.close();

    return false;
}

bool CheckFolderExists(const char *folderPath)
{
    DWORD attrib = GetFileAttributesA(folderPath);

    return (attrib != INVALID_FILE_ATTRIBUTES &&
            (attrib & FILE_ATTRIBUTE_DIRECTORY));
}

bool CheckFileExists(const char *filePath)
{
    DWORD attrib = GetFileAttributesA(filePath);

    return (attrib != INVALID_FILE_ATTRIBUTES &&
            !(attrib & FILE_ATTRIBUTE_DIRECTORY));
}

bool CheckScanFilesExists(const std::string &scanTextureFilePath)
{
    std::stringstream msg;

    // file path parsing
    const std::filesystem::path filePath(scanTextureFilePath);
    const std::string fileDirPath = filePath.parent_path().string();
    std::string scanIdName = filePath.stem().string();

    // remove target string
    constexpr std::string_view target = "_IMG_Texture_8Bit";
    auto pos = scanIdName.find(target);
    if (pos != std::string::npos)
    {
        scanIdName.erase(pos, target.size());
    }

    // generate file path
    const std::vector<std::string> filePaths =
        {
            cv::format("%s/%s_IMG_Texture_8Bit.png", fileDirPath.c_str(), scanIdName.c_str()),
            cv::format("%s/%s_IMG_PointCloud_X.tif", fileDirPath.c_str(), scanIdName.c_str()),
            cv::format("%s/%s_IMG_PointCloud_Y.tif", fileDirPath.c_str(), scanIdName.c_str()),
            cv::format("%s/%s_IMG_PointCloud_Z.tif", fileDirPath.c_str(), scanIdName.c_str()),
            cv::format("%s/%s_IMG_NormalMap_X.tif", fileDirPath.c_str(), scanIdName.c_str()),
            cv::format("%s/%s_IMG_NormalMap_Y.tif", fileDirPath.c_str(), scanIdName.c_str()),
            cv::format("%s/%s_IMG_NormalMap_Z.tif", fileDirPath.c_str(), scanIdName.c_str())};

    bool isExistsAll = true;

    for (const auto &path : filePaths)
    {
        if (!ValidatePathPrintable(path))
        {
            msg << "Scan file path is not printable" << std::endl;
            msg << "Invalid path : " << path << std::endl;
            WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
            isExistsAll = false;
            continue;
        }

        if (!CheckFileExists(path.c_str()))
        {
            msg << "Cannot find this file : " << path << std::endl;
            WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
            isExistsAll = false;
        }
    }

    return isExistsAll;
}
bool ValidatePathPrintable(const std::string &path)
{
    for (char ch : path)
    {
        if (!isprint(static_cast<unsigned char>(ch)) && ch != '\0')
        {
            return false; // Found non-printable character
        }
    }
    return true;
}

Eigen::Matrix4d TransformMatrixToEigen(TransformMatrix matrix)
{
    Eigen::Matrix4d outMatrix;
    for (int row = 0; row < 4; row++)
    {
        for (int col = 0; col < 4; col++)
        {
            outMatrix(row, col) = matrix.GetValue(row, col);
        }
    }

    return outMatrix;
}

TransformMatrix EigenToTransformMatrix(Eigen::Matrix4d matrix)
{
    TransformMatrix outMatrix;

    for (int row = 0; row < 4; row++)
    {
        for (int col = 0; col < 4; col++)
        {
            outMatrix.SetValue(row, col, matrix(row, col));
        }
    }

    return outMatrix;
}

bool SplitOptPolicy(std::string optPolicyChar, std::vector<double> &optPolicyVector)
{
    std::vector<std::string> optPolicyString = copick3d::split(optPolicyChar, ' ');

    for (size_t i = 0; i < optPolicyString.size(); i++)
    {
        optPolicyVector.push_back(std::stod(optPolicyString[i]));
    }

    if (optPolicyVector.empty())
    {
        return false;
    }

    return true;
}
