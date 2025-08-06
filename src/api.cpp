#include "api.h"

WriteLogCallback s_writeLog = (WriteLogCallback)FakeWriteLogCallback;
SendCameraStateCallback s_sendCameraState = NULL; // (SendCameraStateCallback)FakeSendCameraStateCallback;
bool isFake = false;
Engine *engine = nullptr;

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

DLLAPI bool SetEngineType(const char *sensor3dType)
{
    std::stringstream msg;

    if (strcmp(sensor3dType, "CoPick3D") != 0 && strcmp(sensor3dType, "Offline") != 0)
    {
        msg << "Specified Sensor Type Invalid [" << sensor3dType << "] ";
        WriteLog(msg, LogType::API, SeverityLevel::ERR, __func__);

        msg << "Change SensorType in config file to 'CoPick3D' or 'Offline'.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);

        return false;
    }
    else
    {
        msg << "Sensor 3D Type  [" << sensor3dType << "] ";
        WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
    }

    engine = new Engine(sensor3dType);

    std::stringstream versionStream;
    int major = (int)MYPROJECT_VERSION_MAJOR;
    int minor = (int)MYPROJECT_VERSION_MINOR;
    int patch = (int)MYPROJECT_VERSION_PATCH;
    versionStream << major << "." << minor << "." << patch;

    msg << "API Version [" << versionStream.str() << "] ";
    WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
    return true;
}

DLLAPI void *GetEnginePointer()
{
    WriteFunctionStartLog(LogType::API, __func__);

    if (engine == nullptr)
    {
        std::stringstream msg;
        msg << "Engine Not Initialized GetEnginePointer Failed";
        WriteLog(msg, LogType::API, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'GetEnginePointer Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
    }

    return (void *)engine;
}

DLLAPI bool DeleteEnginePointer(void *enginePointer)
{
    WriteFunctionStartLog(LogType::API, __func__);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        Engine *engine = static_cast<Engine *>(enginePointer);
        delete engine;
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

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

DLLAPI bool SetSendCameraStateCallback(SendCameraStateCallback callback)
{
    std::stringstream msg;

    if (callback == nullptr)
    {
        msg << "callback is nullptr. SET CALLBACK FAILED";
        WriteLog(msg, LogType::API, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'SetSendCameraStateCallback Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);

        return false;
    }
    else
    {
        s_sendCameraState = callback;
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI const char *GetBrokenCamNames(void *enginePointer)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::API, __func__);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return nullptr;
    }
    else
    {
        WriteFunctionEndLog(LogType::API, __func__);
        return static_cast<Engine *>(enginePointer)->GetBrokenCamNames();
    }
}

DLLAPI bool SetCarType(void *enginePointer, int carType)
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
        if (isFake)
        {
            msg << "carType: " << carType;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "carType: " << carType;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->SetCarType(carType);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool SetScanIndex(void *enginePointer, int scanIdx)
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
        if (isFake)
        {
            msg << "scanIdx: " << scanIdx;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "scanIdx: " << scanIdx;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->SetScanIndex(scanIdx);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool SetCarName(void *enginePointer, int carType, const char *carName)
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
        if (isFake)
        {
            msg << "carType: " << carType << ", carName: " << carName;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "carType: " << carType << ", carName: " << carName;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->SetCarName(carType, carName);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool SetCountIndex(void *enginePointer, int countIdx)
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
        if (isFake)
        {
            msg << "countIdx: " << countIdx;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "countIdx: " << countIdx;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->SetCountIndex(countIdx);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool SetEngineSettings(void *enginePointer, const EngineSettings settings)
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
        if (isFake)
        {
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);

            return true;
        }
        else
        {
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->SetEngineSettings(settings);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool AddRobotSettings(void *enginePointer, const char *robotName, const RobotSettings settings)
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
        if (isFake)
        {
            msg << "robotName: " << robotName << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);

            // check sum

            return true;
        }
        else
        {
            msg << "robotName: " << robotName << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->AddRobotSettings(robotName, settings);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool AddCamSettings(void *enginePointer, const char *camName, const CamSettings settings)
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
        if (isFake)
        {
            msg << "camName: " << camName << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);

            // check sum

            return true;
        }
        else
        {
            msg << "camName: " << camName << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->AddCamSettings(camName, settings);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool AddScanSettings(void *enginePointer, int carType, int scanIdx, const char *camName, const ScanSettings settings)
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
        if (isFake)
        {
            msg << "carType: " << carType << ", scanIdx: " << scanIdx << ", camName: " << camName << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);

            // check sum

            return true;
        }
        else
        {
            msg << "carType: " << carType << ", scanIdx: " << scanIdx << ", camName: " << camName << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->AddScanSettings(carType, scanIdx, camName, settings);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool AddAlignerSettings(void *enginePointer, int carType, int scanIdx, const AlignerSettings settings)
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
        if (isFake)
        {
            msg << "carType: " << carType << " scanIdx: " << scanIdx << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);

            // check sum

            return true;
        }
        else
        {
            msg << "carType: " << carType << " scanIdx: " << scanIdx << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->AddAlignerSettings(carType, scanIdx, settings);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool AddCountSettings(void *enginePointer, int carType, int scanIdx, const CountSettings settings)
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
        if (isFake)
        {
            msg << "carType: " << carType << " scanIdx: " << scanIdx << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);

            // check sum

            return true;
        }
        else
        {
            msg << "carType: " << carType << " scanIdx: " << scanIdx << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->AddCountSettings(carType, scanIdx, settings);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool AddTwoScanGapCheckSettings(void *enginePointer, int carType, int scanIdx, const TwoScanGapCheckSettings settings)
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
        if (isFake)
        {
            msg << "carType: " << carType << " scanIdx: " << scanIdx << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);

            // check sum

            return true;
        }
        else
        {
            msg << "carType: " << carType << " scanIdx: " << scanIdx << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->AddTwoScanGapCheckSettings(carType, scanIdx, settings);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool AddOneScanGapCheckSettings(void *enginePointer, int carType, int scanIdx, const OneScanGapCheckSettings settings)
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
        if (isFake)
        {
            msg << "carType: " << carType << " scanIdx: " << scanIdx << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);

            return true;
        }
        else
        {
            msg << "carType: " << carType << " scanIdx: " << scanIdx << std::endl;
            msg << "settings: " << settings;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->AddOneScanGapCheckSettings(carType, scanIdx, settings);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool SetRobotBaseCali(void *enginePointer, const char *robotNameTo, const char *robotNameFrom, const char *caliFilePath)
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
        if (isFake)
        {
            msg << "robotNameTo: " << robotNameTo << " robotNameFrom: " << robotNameFrom << " caliFilePath: " << caliFilePath;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "robotNameTo: " << robotNameTo << " robotNameFrom: " << robotNameFrom << " caliFilePath: " << caliFilePath;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        static_cast<Engine *>(enginePointer)->SetRobotBaseCali(robotNameTo, robotNameFrom, caliFilePath);
        WriteFunctionEndLog(LogType::API, __func__);
        return true;
    }
}

DLLAPI bool SetBaseFolder(void *enginePointer, const char *folderPath)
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
        if (isFake)
        {
            msg << "folderPath: " << folderPath;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "folderPath: " << folderPath;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->SetBaseFolder(folderPath);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool ConnectCamAll(void *enginePointer)
{
    WriteFunctionStartLog(LogType::API, __func__);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        if (isFake)
        {
            WriteFakeFunctionLog(__func__);
            return true;
        }

        bool result = static_cast<Engine *>(enginePointer)->ConnectCamAll();
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool DisconnectCamAll(void *enginePointer)
{
    WriteFunctionStartLog(LogType::API, __func__);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        if (isFake)
        {
            WriteFakeFunctionLog(__func__);
            return true;
        }

        bool result = static_cast<Engine *>(enginePointer)->DisconnectCamAll();
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool CheckCamConnectionAll(void *enginePointer)
{
    WriteFunctionStartLog(LogType::API, __func__);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        if (isFake)
        {
            WriteFakeFunctionLog(__func__);
            return true;
        }

        bool result = static_cast<Engine *>(enginePointer)->CheckCamConnectionAll();
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool ConnectCam(void *enginePointer, const char *camName)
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
        if (isFake)
        {
            msg << "camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->ConnectCam(camName);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool DisconnectCam(void *enginePointer, const char *camName)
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
        if (isFake)
        {
            msg << "camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->DisconnectCam(camName);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool CheckCamConnection(void *enginePointer, const char *camName)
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
        if (isFake)
        {
            msg << "camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->CheckCamConnection(camName);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool ApplyScanSettingsAll(void *enginePointer) // All Cam, Current CarType, ScanIdx
{

    WriteFunctionStartLog(LogType::API, __func__);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        if (isFake)
        {
            WriteFakeFunctionLog(__func__);
            return true;
        }

        bool result = static_cast<Engine *>(enginePointer)->ApplyScanSettingsAll();
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool ApplyScanSettings(void *enginePointer, const char *camName)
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
        if (isFake)
        {
            msg << "camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->ApplyScanSettings(camName);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool Scan3D(void *enginePointer, const char *camName, Pose7D pose, const bool isRef, const bool save)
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
        if (isFake)
        {
            msg << "camName: " << camName << " pose: " << pose << ", isRef: " << isRef << ", save: " << save;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "camName: " << camName << " pose: " << pose << ", isRef: " << isRef << ", save: " << save;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->Scan3D(camName, pose, isRef, save);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool GetScanData(void *enginePointer, int scanIdx, const char *camName, std::vector<copick3d::PointNormal> *&scanData)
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
        if (isFake)
        {
            msg << "scanIdx: " << scanIdx << ", camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            GetFakePointCloudSource(scanData);
            return true;
        }
        else
        {
            msg << "scanIdx: " << scanIdx << ", camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->GetScanData(scanIdx, camName, scanData);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool ResetScanDataAll(void *enginePointer)
{
    WriteFunctionStartLog(LogType::API, __func__);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        if (isFake)
        {
            return true;
        }

        bool result = static_cast<Engine *>(enginePointer)->ResetScanDataAll();
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool ResetScanData(void *enginePointer, const char *camName)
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
        if (isFake)
        {
            msg << "camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->ResetScanData(camName);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool LoadRefData(void *enginePointer, const char *camName) // current carType, scanIdx
{
    WriteFunctionStartLog(LogType::API, __func__);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        if (isFake)
        {
            return true;
        }

        bool result = static_cast<Engine *>(enginePointer)->LoadRefData(camName);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool InfoAlinerBasePose(void *enginePointer, int scanIdx, const char *robotName, Pose7D pose)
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
        if (isFake)
        {
            msg << "scanIdx: " << scanIdx << ", robotName: " << robotName << ", pose: " << pose;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "scanIdx: " << scanIdx << ", robotName: " << robotName << ", pose: " << pose;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        // Temp for estimate test
        // It must delete when OLT or line test

        // if (scanIdx == 1)
        //{
        //    pose = Pose7D(2565.1, -17.1809, 1026.9, -0.003922, 0.002729, -0.002014, 0);
        //    // pose = Pose7D(0, 0, 0, 0, 0, 0, 0);
        //}
        // else if (scanIdx == 3)
        //{
        //    //
        //    pose = Pose7D(2565.1, -17.1809, 1026.9, -0.003922, 0.002729, -0.002014, 0);
        //    static_cast<Engine *>(enginePointer)->InfoAlinerBasePose(scanIdx, "hyundai", pose);
        //    //
        //
        //    pose = Pose7D(3084.24, 3184.21, -308.482, 0.84417, -0.0332816, 90.0154, 0);
        //}
        // else if (scanIdx == 5)
        //{
        //    pose = Pose7D(3068.28, 730.046, 83.3804, 33.0382, 0.162205, 90.623, 0);
        //}
        ///////////////////////////////////////////////////////

        bool result = static_cast<Engine *>(enginePointer)->InfoAlinerBasePose(scanIdx, robotName, pose);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool PrepareRenderData(void *enginePointer, int scanIdx, const char *camName)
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
        if (isFake)
        {
            msg << "PrepareRenderDatascanIdx: " << scanIdx << " camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "PrepareRenderDatascanIdx: " << scanIdx << " camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->PrepareRenderData(scanIdx, camName);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool EstimateShift(void *enginePointer, Pose7D *updatingPoses)
{
    WriteFunctionStartLog(LogType::API, __func__);
    std::stringstream msg;
    Time::Chronograph alignerTimer(true);

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        if (isFake)
        {
            GetFakePoses(updatingPoses);
            return true;
        }

        bool result = static_cast<Engine *>(enginePointer)->EstimateShift(updatingPoses);
        WriteFunctionEndLog(LogType::API, __func__);

        msg << "EstimateShift Time [ms]: " << alignerTimer.Lap();
        WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);

        if (result)
        {
            msg << "3D Alignment Succeed";
            WriteLog(msg, LogType::API, SeverityLevel::INFO, __func__);
        }
        else
        {
            msg << "3D Alignment Failed";
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
        }
        return result;
    }
}

DLLAPI bool ValidateAlignResult(void *enginePointer)
{
    WriteFunctionStartLog(LogType::API, __func__);
    std::stringstream msg;

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        if (isFake)
        {
            return true;
        }

        bool result = static_cast<Engine *>(enginePointer)->ValidateAlignResult();
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool GetAlignData(void *enginePointer, const char *camName, int scanIdx, int pointTargetType,
                         std::vector<copick3d::PointNormal> *&pointTarget)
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
        if (isFake)
        {
            msg << "camName: " << camName << ", scanIdx: " << scanIdx;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            GetFakePointCloudTarget(pointTarget);
            return true;
        }
        else
        {
            msg << "camName: " << camName << ", scanIdx: " << scanIdx;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }
        PointNormalType pointNormalType;
        switch (pointTargetType)
        {
        case 0:
            pointNormalType = PointNormalType::TARGET;
            break;
        case 1:
            pointNormalType = PointNormalType::SOURCE;
            break;
        case 2:
            pointNormalType = PointNormalType::SOURCE_ALIGNED;
            break;
        case 3:
            pointNormalType = PointNormalType::SOURCE_ORIGIN;
            break;
        default:
            msg << "Invalid pointTargetType: " << pointTargetType;
            WriteLog(msg, LogType::API, SeverityLevel::ERR, __func__);

            msg << "Requesting bug fix for 'GetAlignData Failed' to SW Part.";
            WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);

            return false;
        }

        bool result = static_cast<Engine *>(enginePointer)->GetAlignData(camName, scanIdx, pointNormalType, pointTarget);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool GetAlignScore(void *enginePointer, double &score, bool &isOk)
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
        if (isFake)
        {
            return true;
        }

        bool result = static_cast<Engine *>(enginePointer)->GetAlignScore(score, isOk);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool GetShiftValue(void *enginePointer, int scanIdx, const char *robotName, bool returnInstallBasePose, Pose7D &shift)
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
        if (isFake)
        {
            msg << "scanIdx: " << scanIdx << " robotName: " << robotName << " returnInstallBasePose: " << returnInstallBasePose;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            GetFakePoses(&shift);
            return true;
        }
        else
        {
            msg << "scanIdx: " << scanIdx << " robotName: " << robotName << " returnInstallBasePose: " << returnInstallBasePose;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->GetShiftValue(scanIdx, robotName, returnInstallBasePose, shift);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool GetMultiplicationShiftValue(void *enginePointer, int scanIdx, const char *robotName, bool returnInstallBasePose, int bodyAlignIndex, int partAlignIndex, Pose7D &shift)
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
        if (isFake)
        {
            msg << "scanIdx: " << scanIdx << " robotName: ";
            msg << robotName << " returnInstallBasePose: " << returnInstallBasePose;
            msg << " bodyAlignIndex: " << bodyAlignIndex << " partAlignIndex: " << partAlignIndex;

            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            GetFakePoses(&shift);
            return true;
        }
        else
        {
            msg << "scanIdx: " << scanIdx << " robotName: ";
            msg << robotName << " returnInstallBasePose: " << returnInstallBasePose;
            msg << " bodyAlignIndex: " << bodyAlignIndex << " partAlignIndex: " << partAlignIndex;

            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->GetMultiplicationShiftValue(scanIdx, robotName, returnInstallBasePose, bodyAlignIndex, partAlignIndex, shift);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool SetScanDataPath(void *enginePointer, const char *path)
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
        if (isFake)
        {
            msg << "path: " << path;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "path: " << path;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->SetScanDataPath(path);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool SetOfflineSensorPath(void *enginePointer, const char *path)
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
        if (isFake)
        {
            msg << "path: " << path;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "path: " << path;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        bool result = static_cast<Engine *>(enginePointer)->SetOfflineSensorPath(path);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI PointNormal GetPointNormalVectorValue(void *hVec, const int idx)
{
    auto vec = reinterpret_cast<std::vector<PointNormal> *>(hVec);
    return (*vec)[idx];
}

DLLAPI int GetPointNormalVectorLength(void *hVec)
{
    auto vec = reinterpret_cast<std::vector<PointNormal> *>(hVec);
    return vec->size();
}

DLLAPI int CheckDistanceToObject(void *enginePointer, const char *camName)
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
        if (isFake)
        {
            msg << "camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
            return true;
        }
        else
        {
            msg << "camName: " << camName;
            WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);
        }

        int result = static_cast<Engine *>(enginePointer)->CheckDistanceToObject(camName);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool TwoScanGapCheck(void *enginePointer)
{
    WriteFunctionStartLog(LogType::API, __func__);
    std::stringstream msg;

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        if (isFake)
        {
            return true;
        }

        bool result = static_cast<Engine *>(enginePointer)->TwoScanGapCheck();
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool OneScanGapCheck(void *enginePointer)
{
    WriteFunctionStartLog(LogType::API, __func__);
    std::stringstream msg;

    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        if (isFake)
        {
            return true;
        }

        bool result = static_cast<Engine *>(enginePointer)->OneScanGapCheck();
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

void FakeWriteLogCallback(const char *log, int type, int severity, const char *caller)
{
    // wchar_t* to char* conversion
    // int size = WideCharToMultiByte(CP_ACP, 0, log, -1, NULL, 0, NULL, NULL);
    // char *cLog = new char[size];
    // WideCharToMultiByte(CP_ACP, 0, log, -1, cLog, size, NULL, NULL);
    // file open
    std::ofstream logFile("google_test_log.txt", std::ios::app);

    if (logFile.is_open())
    {
        std::string time = GetCurrentMillTime();
        // logFile << cLog << " (" << caller << ")" << " [ " << time.substr(0, 4) << ":" << time.substr(4, 2) << ":" << time.substr(6, 2) << " " << time.substr(8, 2) << ":" << time.substr(10, 2) << ":" << time.substr(12, 2) << ":" << time.substr(14, 3) << " ]" << std::endl;
        logFile << log << " (" << caller << ")" << " [ " << time.substr(0, 4) << ":" << time.substr(4, 2) << ":" << time.substr(6, 2) << " " << time.substr(8, 2) << ":" << time.substr(10, 2) << ":" << time.substr(12, 2) << ":" << time.substr(14, 3) << " ]" << std::endl;
        logFile.close();
    }
    else
    {
        std::cout << "FakeWriteLogCallback logFile open" << std::endl;
    }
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

#ifdef BUILD_OMM_VALID

DLLAPI bool LoadScanViewData(void *enginePointer, const char *scanDataPath, const char *dataIdx)
{
    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        bool result = static_cast<Engine *>(enginePointer)->LoadScanViewData(scanDataPath, dataIdx);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool Render2DData(void *enginePointer, bool isKungfuData, bool isApplyMask, bool isDepthMap, int channel, unsigned char *buffer, int width, int height)
{
    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        bool result = static_cast<Engine *>(enginePointer)->Render2DData(isKungfuData, isApplyMask, isDepthMap, channel, buffer, width, height);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool UpdateKungfuData(void *enginePointer, const char *scanDataPath, const char *dataIdx)
{
    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        bool result = static_cast<Engine *>(enginePointer)->UpdateKungfuData(scanDataPath, dataIdx);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool RenderPointCloud(void *enginePointer, bool isApplyMask, float *outPositions, float *outColors, int width, int height)
{
    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        bool result = static_cast<Engine *>(enginePointer)->RenderPointCloud(isApplyMask, outPositions, outColors, width, height);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

DLLAPI bool SaveKungfu(void *enginePointer, const char *scanDataPath, const char *dataIdx, unsigned char *buffer, int width, int height)
{
    if (enginePointer == nullptr)
    {
        WriteEnginePointerNullLog(__func__);
        return false;
    }
    else
    {
        bool result = static_cast<Engine *>(enginePointer)->SaveKungfu(scanDataPath, dataIdx, buffer, width, height);
        WriteFunctionEndLog(LogType::API, __func__);
        return result;
    }
}

#endif
