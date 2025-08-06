#include "engine.h"

Engine::Engine(const char *sensor3dType)
{
    std::stringstream msg;

    _carType = 0;
    _scanIdx = 0;
    _countIdx = 0;
    _sensorType = sensor3dType;
    _fitnessScore = MaxFitnessScore; //

    msg << "_sensorType: " << _sensorType;
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    _estimator = new Estimator;
    _transformRef = new Transform("Ref");
    _transformSource = new Transform("Source");
    _brokenCamNames = new std::string("");
}

Engine::~Engine()
{
}

void Engine::SetCarType(const int carType)
{
    WriteFunctionStartLog(LogType::ENG, __func__, carType, _scanIdx);
    _carType = carType;
}

void Engine::SetScanIndex(const int scanIdx)
{
    WriteFunctionStartLog(LogType::ENG, __func__, _carType, scanIdx);
    std::stringstream msg;

    if (_engineSettings.TotalScanCount < scanIdx)
    {
        msg << "scanIdx(" << scanIdx << ") must less then totalScanCount(" << _engineSettings.TotalScanCount << ")";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Check TotalScanCount in Config.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return;
    }

    _scanIdx = scanIdx;

    for (auto settings : _camSettingsBuffer)
    {
        std::string camName = settings.first;
        _sensor[camName]->SetScanIndex(scanIdx);
    }
}

void Engine::SetCarName(const int carType, std::string carName)
{
    _carNames[carType] = carName;
}

void Engine::SetCountIndex(const int countIdx)
{
    WriteFunctionStartLog(LogType::ENG, __func__, countIdx, _countIdx);
    _countIdx = countIdx;
}

void Engine::SetEngineSettings(const EngineSettings settings)
{
    WriteFunctionStartLog(LogType::ENG, __func__);

    if (settings.CheckEndValue != 1234567890)
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "checkEndValue");
        return;
    }

    _engineSettings = settings;
}

void Engine::AddRobotSettings(std::string robotName, const RobotSettings settings)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    if (settings.CheckEndValue != 1234567890)
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "checkEndValue");
        return;
    }

    if (_robotSettingsBuffer.size() > _engineSettings.TotalRobotCount)
    {
        msg << "_robotSettingsBuffer size(" << _robotSettingsBuffer.size() << ") bigger then totalRobotCount(" << _engineSettings.TotalRobotCount << ")";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "Check TotalRobotCount: " << _engineSettings.TotalRobotCount;
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
    }

    _robotSettingsBuffer[robotName] = settings;
    _transformRef->AddRobotSettings(robotName, settings);
    _transformSource->AddRobotSettings(robotName, settings);
}

void Engine::AddCamSettings(std::string camName, const CamSettings settings)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    if (settings.CheckEndValue != 1234567890)
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "checkEndValue");
        return;
    }

    if (_sensorType == "CoPick3D")
    {
        _sensor[camName] = new Copick3dSensor();
    }
    else if (_sensorType == "Offline")
    {
        _sensor[camName] = new Offline3dSensor();
    }
    else
    {
        msg << "_sensorType: " << _sensorType << "is not supported.";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Set SensorType in config to CoPick3D or Offline.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return;
    }

    if (_camSettingsBuffer.size() > _engineSettings.TotalCamCount)
    {
        msg << "_camSettingsBuffer size(" << _camSettingsBuffer.size() << ") bigger then totalCamCount(" << _engineSettings.TotalCamCount << ")";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "Check TotalCamCount: " << _engineSettings.TotalCamCount;
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
    }

    _sensor[camName]->SetCamName(camName);
    _camSettingsBuffer[camName] = settings;
    _transformRef->AddCamSettings(camName, settings);
    _transformSource->AddCamSettings(camName, settings);
}

bool Engine::AddScanSettings(const int carType, const int scanIdx, std::string camName, const ScanSettings settings)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    if (settings.CheckEndValue != 1234567890)
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "checkEndValue");
        return false;
    }

    if (scanIdx > _engineSettings.TotalScanCount)
    {
        msg << "scanIdx(" << scanIdx << ") must smaller then totalScanCount(" << _engineSettings.TotalScanCount << ")";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Check TotalScanCount in Config.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    if (_camSettingsBuffer.find(camName) == _camSettingsBuffer.end())
    {
        msg << camName << " not found in _camSettingsBuffer ";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for AddScanSettings Failed to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    _scanSettingsBuffer[carType][scanIdx][camName] = settings;
    return true;
}

bool Engine::AddAlignerSettings(const int carType, const int scanIdx, const AlignerSettings settings)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    if (settings.CheckEndValue != 1234567890)
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "checkEndValue");
        return false;
    }

    if (scanIdx > _engineSettings.TotalScanCount)
    {
        msg << "scanIdx(" << scanIdx << ") must smaller then totalScanCount(" << _engineSettings.TotalScanCount << ")";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Check TotalScanCount in Config.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    _alignerSettingsBuffer[carType][scanIdx] = settings;
    return true;
}

bool Engine::AddCountSettings(const int carType, const int scanIdx, const CountSettings settings)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    if (settings.CheckEndValue != 1234567890)
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "checkEndValue");
        return false;
    }

    if (scanIdx > _engineSettings.TotalScanCount)
    {
        msg << "scanIdx(" << scanIdx << ") must smaller then totalScanCount(" << _engineSettings.TotalScanCount << ")";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Check TotalScanCount in Config.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    _countSettingsBuffer[carType][scanIdx] = settings;
    return true;
}

bool Engine::AddTwoScanGapCheckSettings(const int carType, const int scanIdx, const TwoScanGapCheckSettings settings)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    if (settings.CheckEndValue != 1234567890)
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "checkEndValue");
        return false;
    }

    if (scanIdx > _engineSettings.TotalScanCount)
    {
        msg << "scanIdx(" << scanIdx << ") must smaller then totalScanCount(" << _engineSettings.TotalScanCount << ")";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Check TotalScanCount in Config.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    _twoScanGapCheckSettingsBuffer[carType][scanIdx] = settings;
    return true;
}

bool Engine::AddOneScanGapCheckSettings(const int carType, const int scanIdx, const OneScanGapCheckSettings settings)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    if (settings.CheckEndValue != 1234567890)
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "checkEndValue");
        return false;
    }

    if (scanIdx > _engineSettings.TotalScanCount)
    {
        msg << "scanIdx(" << scanIdx << ") must smaller then totalScanCount(" << _engineSettings.TotalScanCount << ")";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Check TotalScanCount in Config.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    if (!ValidateOneScanGapCheckSettings(settings))
    {
        return false;
    }

    _oneScanGapCheckSettingsBuffer[carType][scanIdx] = settings;
    return true;
}

bool Engine::ValidateOneScanGapCheckSettings(OneScanGapCheckSettings settings)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    // Check Setting
    int partAlignCount = settings.PartAlignCount;
    int gapCheckCount = settings.GapCheckCount;

    int numOfCases = partAlignCount * (partAlignCount - 1);
    if (numOfCases < gapCheckCount)
    {
        msg << "numOfCases(" << numOfCases << ") must bigger then gapCheckCount(" << gapCheckCount << ")";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Check gapCheckCount in OneScanGapCheckSettings.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    std::vector<OneScanGapCheckValidationItem> validations =
        {
            {"BasePartAlignIndex", settings.BasePartAlignIndex},
            {"ComparePartAlignIndex", settings.ComparePartAlignIndex},
            {"MaxTranslationX", settings.MaxTranslationX},
            {"MaxTranslationY", settings.MaxTranslationY},
            {"MaxTranslationZ", settings.MaxTranslationZ},
            {"MaxRotationX", settings.MaxRotationX},
            {"MaxRotationY", settings.MaxRotationY},
            {"MaxRotationZ", settings.MaxRotationZ}};

    bool isCheckSplitSize = true;

    for (const auto &[name, value] : validations)
    {
        bool isValid = CheckSplitSize(gapCheckCount, value, "gapCheckCount", name);

        if (!isValid)
        {
            isCheckSplitSize = false;
        }
    }

    if (!isCheckSplitSize)
    {
        msg << "OneScanGapCheckSettings Invalid value.";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
    }

    return isCheckSplitSize;
}

bool Engine::SetRobotBaseCali(std::string robotNameTo, std::string robotNameFrom, std::string caliFilePath)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    if (_robotSettingsBuffer.find(robotNameTo) == _robotSettingsBuffer.end())
    {
        msg << "robotNameTo: " << robotNameTo << " not found in _robotSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'SetRobotBaseCali Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    if (_robotSettingsBuffer.find(robotNameFrom) == _robotSettingsBuffer.end())
    {
        msg << "robotNameFrom: " << robotNameFrom << " not found in _robotSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'SetRobotBaseCali Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    _robotBaseCaliFilePath[robotNameTo][robotNameFrom] = caliFilePath;
    return true;
}

bool Engine::SetBaseFolder(const char *folderPath)
{
    return false;
}

bool Engine::ResetSettings()
{
    _robotSettingsBuffer.clear();
    _transformRef->ResetSettings();
    _transformSource->ResetSettings();

    for (auto sensor : _sensor)
    {
        delete sensor.second;
    }
    _sensor.clear();
    _camSettingsBuffer.clear();

    _scanSettingsBuffer.clear();
    _alignerSettingsBuffer.clear();
    _countSettingsBuffer.clear();
    _twoScanGapCheckSettingsBuffer.clear();
    _oneScanGapCheckSettingsBuffer.clear();

    return false;
}

// camera
bool Engine::SetCamSettings()
{
    WriteFunctionStartLog(LogType::ENG, __func__);

    bool result = true;
    for (auto settings : _camSettingsBuffer)
    {
        std::string camName = settings.first;
        if (_sensor[settings.first]->ApplyCamSettings(_camSettingsBuffer[camName]))
        {
            result = false;
        }
    }

    return result;
}

bool Engine::ConnectCamAll()
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    bool result = false;
    for (auto settings : _camSettingsBuffer)
    {
        std::string camName = settings.first;
        if (ConnectCam(camName))
        {
            result = true;
            // remove cam from the brokenSensor When it exists on the brokenCamList
            if (std::find(_brokenCams.begin(), _brokenCams.end(), camName) != _brokenCams.end())
            {
                _brokenCams.erase(std::remove(
                                      _brokenCams.begin(), _brokenCams.end(), camName),
                                  _brokenCams.end());
                msg << "Remove " << camName << " from the brokenSensor";
                WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);
            }
        }
        else
        {
            // add cam to the brokenSensor When it does not exist on the brokenCamList
            if (std::find(_brokenCams.begin(), _brokenCams.end(), camName) == _brokenCams.end())
            {
                _brokenCams.push_back(settings.first);
                msg << "Add " << camName << " to the brokenSensor";
                WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
            }
        }
    }

    return result;
}
bool Engine::DisconnectCamAll()
{
    WriteFunctionStartLog(LogType::ENG, __func__);

    bool result = true;
    for (auto settings : _camSettingsBuffer)
    {
        if (!DisconnectCam(settings.first))
        {
            result = false;
        }
    }

    return result;
}
bool Engine::CheckCamConnectionAll()
{
    WriteFunctionStartLog(LogType::ENG, __func__);

    bool result = false;
    for (auto settings : _camSettingsBuffer)
    {
        if (CheckCamConnection(settings.first))
        {
            result = true;
        }
    }

    return result;
}

bool Engine::ConnectCam(std::string camName)
{
    std::stringstream msg;
    bool result;

    if (_sensor.find(camName) == _sensor.end())
    {
        msg << camName << " not found in _sensor ";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "Requesting bug fix for 'ConnectCam Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        result = false;
    }
    else
    {
        _sensor[camName]->ApplyCamSettings(_camSettingsBuffer[camName]);
        result = _sensor[camName]->Connect();
    }

    return result;
}

bool Engine::DisconnectCam(std::string camName)
{
    std::stringstream msg;
    bool result;

    if (_sensor.find(camName) == _sensor.end())
    {
        msg << camName << " not found in _sensor ";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "Requesting bug fix for 'DisconnectCam Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        result = false;
    }
    else
    {
        result = _sensor[camName]->Disconnect();
    }

    return result;
}

bool Engine::CheckCamConnection(std::string camName)
{
    std::stringstream msg;
    bool result;

    if (_sensor.find(camName) == _sensor.end())
    {
        msg << camName << " not found in _sensor ";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "Requesting bug fix for 'CheckCamConnection Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        result = false;
    }
    else
    {
        if (!_sensor[camName]->CheckConnection())
        {
            msg << camName << "is not connected";
            WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
            result = false;
        }
        else
        {
            result = true;
        }
    }

    return result;
}

bool Engine::ValidateCamStatus(std::string camName)
{
    std::stringstream msg;
    bool result = true;

    if (std::find(_brokenCams.begin(), _brokenCams.end(), camName) != _brokenCams.end())
    {
        result = false;
        msg << camName << " is found in broken sensor list ";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "Requesting bug fix for 'ValidateCamStatus Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
    }

    return result;
}

std::vector<std::string> Engine::GetValidatedCamList()
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::vector<std::string> validatedCamList;

    std::stringstream msg;
    msg << "validatedCamList:";

    for (const auto &settings : _camSettingsBuffer)
    {
        std::string camName = settings.first;

        if (!ValidateCamStatus(camName))
        {
            continue;
        }

        validatedCamList.push_back(camName);
        msg << "" << camName;
    }
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    if (validatedCamList.size() == 0)
    {
        msg << "No valid camera detected.";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Please check the camera connection.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
    }

    return validatedCamList;
}

bool Engine::ApplyScanSettingsAll()
{
    WriteFunctionStartLog(LogType::ENG, __func__);

    bool result = true;
    for (auto settings : _camSettingsBuffer)
    {
        if (!ApplyScanSettings(settings.first))
        {
            result = false;
        }
    }

    return result;
} // All Cam

bool Engine::ApplyScanSettings(std::string camName)
{
    std::stringstream msg;
    bool result;

    if (_sensor.find(camName) == _sensor.end())
    {
        msg << camName << " not found in _sensor ";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "Requesting bug fix for 'ApplyScanSettings Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        result = false;
    }
    else
    {
        ScanSettings scanSettings;
        if (!GetScanSettings(_carType, _scanIdx, camName, scanSettings))
        {
            WriteFunctionFailedLog(LogType::ENG, __func__, "GetScanSettings Return false");
            return false;
        }

        result = _sensor[camName]->ApplyScanSettings(scanSettings);
    }

    return result;
} // ApplyCamSettings

bool Engine::Scan3D(std::string camName, Pose7D pose, const bool isRef, const bool save)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::ENG, __func__, _carType, _scanIdx);

    if (_sensor.find(camName) == _sensor.end())
    {
        msg << "camName: " << camName << "is not found";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'Scan3D Failed' to SW Part.";
        WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);
        return false;
    }

    if (_sensor[camName]->GetSensorType() == Sensor3dType::OFFLINE) // offline pose read
    {
        std::string scanPosePath = cv::format("%s\\%s_%02d_SCAN_POSE.txt", _sensor[camName]->GetOfflinePath().c_str(), camName.c_str(), _scanIdx);
        ReadPose(scanPosePath, pose);
    }

    // Set SavePath - isRef면 master 경로,
    std::string scanPosePath;
    if (isRef)
    {
        std::string masterParentDir = cv::format("%s\\%s", _engineSettings.MasterDataPath, _carNames[_carType].c_str());
        _sensor[camName]->SetSavePath(masterParentDir);
        scanPosePath = masterParentDir;
    }
    else
    {
        _sensor[camName]->SetSavePath(_ScanDataFolder);
        scanPosePath = _ScanDataFolder;
    }

    int partAlignCount = 0;
    OneScanGapCheckSettings oneScanGapCheckSettings;
    if (GetOneScanGapCheckSettings(_carType, _scanIdx, oneScanGapCheckSettings))
    {
        if (oneScanGapCheckSettings.Use)
        {
            partAlignCount = oneScanGapCheckSettings.PartAlignCount;
        }
    }

    if (!_sensor[camName]->ScanData(_image3DSourceBuffer[_scanIdx][camName], isRef, save, partAlignCount))
    {
        std::string failReason = "ScanData(camName : " + camName + ") ";
        WriteFunctionFailedLog(LogType::ENG, __func__, failReason.c_str());
        return false;
    }

    if (isRef)
    {
        ScanSettings scanSettings;
        GetScanSettings(_carType, _scanIdx, camName, scanSettings);

        scanSettings.CalibFilePath;
        std::string desFilePath;
        desFilePath = cv::format("%s\\%s_%02d_Cali.yml", scanPosePath.c_str(), camName.c_str(), _scanIdx);

        if (!CheckFileExists(scanSettings.CalibFilePath))
        {
            msg << "Scan Settings Calibration file path is invalid \n";
            WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

            msg << "Check CalibFilePath : " << scanSettings.CalibFilePath;
            WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        }
        else if (!CheckFolderExists(scanPosePath.c_str()))
        {
            msg << "Master data folder path is invalid \n";
            msg << "target folder path : " << scanPosePath;
            WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

            msg << "Check Master data path : " << scanPosePath;
            WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        }
        else if (!ValidatePathPrintable(desFilePath))
        {
            msg << "Master copy destined path is not printable \n";
            msg << "desFilePath : " << desFilePath;
            WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        }
        else
        {
            if (std::filesystem::copy_file(scanSettings.CalibFilePath, desFilePath, std::filesystem::copy_options::overwrite_existing))
            {
                msg << "Master calibration file copied succesfully \n";
                msg << "Master calibration file(copy) path : " << desFilePath;
                WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
            };
        }
    }

    _scanPoseSourceBuffer[_scanIdx][camName] = pose;
    if (save)
    {
        scanPosePath = cv::format("%s\\%s_%02d_SCAN_POSE.txt", scanPosePath.c_str(), camName.c_str(), _scanIdx);
        WritePose(scanPosePath, pose);
    }

    WriteFunctionSuccesLog(LogType::ENG, __func__);
    return true;
}

bool Engine::GetScanData(int scanIdx, std::string camName, std::vector<copick3d::PointNormal> *&scanData)
{
    WriteFunctionStartLog(LogType::ENG, __func__, _carType, scanIdx);

    PointCloudBundle point3DSource;
    if (!GetPoint3DSource(scanIdx, camName, point3DSource))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetPoint3DSource Return false");
        return false;
    }

    scanData = point3DSource.PointCloud.get();
    return true;
}

bool Engine::ResetScanDataAll()
{
    WriteFunctionStartLog(LogType::ENG, __func__);

    _image3DSourceBuffer.clear();
    _point3DSourceBuffer.clear();
    _point3DSourceBufferMasterView.clear();
    _point3DSourceAlignedBuffer.clear();

    return true;
}

bool Engine::ResetScanData(std::string camName)
{
    // WriteFunctionStartLog(LogType::ENG, __func__, _carType, _scanIdx);
    //
    //_image3DSourceBuffer[_scanIdx][camName].clear();
    //_point3DSourceBuffer[_scanIdx][camName].clear();

    return false;
}

bool Engine::SetScanDataPath(const char *path)
{
    _ScanDataFolder = std::string(path);
    return true;
}

bool Engine::SetOfflineSensorPath(const char *path)
{
    bool result = true;
    for (auto settings : _camSettingsBuffer)
    {
        _sensor[settings.first]->SetOfflinePath(path);
    }

    return result;
}

const char *Engine::GetBrokenCamNames()
{
    std::stringstream msg;
    std::string brokenCamNamesTmp = "";

    for (size_t i = 0; i < _brokenCams.size(); ++i)
    {
        brokenCamNamesTmp += _brokenCams.at(i);
        if (i != _brokenCams.size() - 1)
        {
            brokenCamNamesTmp += ",";
        }
    }

    *_brokenCamNames = brokenCamNamesTmp;
    return _brokenCamNames->c_str();
}

// Aling
bool Engine::LoadRefData(std::string camName)
{
    WriteFunctionStartLog(LogType::ENG, __func__, _carType, _scanIdx);
    std::stringstream msg;

    msg << "camName: " << camName << " Path: " << _engineSettings.MasterDataPath;
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    try
    {
        std::string refFilePath = cv::format("%s\\%s\\%s_%02d", _engineSettings.MasterDataPath, _carNames[_carType].c_str(), camName.c_str(), _scanIdx);
        WriteLog("refFilePath: " + refFilePath, LogType::ENG, SeverityLevel::DEBUG, __func__);

        std::string scanPosePath = cv::format("%s_SCAN_POSE.txt", refFilePath.c_str());
        if (!ReadPose(scanPosePath, _scanPoseRefBuffer[_scanIdx][camName]))
        {
            msg << "Check the SCAN_POSE.txt file of the master data.";
            WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);

            return false;
        }
        std::string caliFilePath = cv::format("%s_Cali.yml", refFilePath.c_str());
        _caliFileRefBuffer[_scanIdx][camName] = caliFilePath;

        copick3d::Api copick3dApi;
        copick3d::Api::Frame frame;
        std::string textureMapPath = cv::format("%s_IMG_Texture_8Bit.png", refFilePath.c_str());

        if (!CheckScanFilesExists(textureMapPath))
        {
            msg << "Ref data is invalid ";
            WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

            msg << "Please set the master path correctly or scan the master data.";
            WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);

            return false;
        }
        copick3dApi.loadFrameFromPngs(textureMapPath, frame);
        std::string targetMaskPath = cv::format("%s_IMG_Kungfu.png", refFilePath.c_str());

        _image3DRefBuffer[_scanIdx][camName].TextureMap = std::make_shared<cv::Mat>(frame.getTextureMap());
        _image3DRefBuffer[_scanIdx][camName].PointMap = std::make_shared<cv::Mat>(frame.getPointMap());
        _image3DRefBuffer[_scanIdx][camName].NormalMap = std::make_shared<cv::Mat>(frame.getNormalMap());
        _image3DRefBuffer[_scanIdx][camName].DepthMap = std::make_shared<cv::Mat>(frame.getDepthMap());
        _image3DRefBuffer[_scanIdx][camName].RefMap = std::make_shared<cv::Mat>(cv::imread(targetMaskPath, cv::IMREAD_GRAYSCALE));

        if (_image3DRefBuffer[_scanIdx][camName].RefMap->empty())
        {
            msg << "Can Not Read Image Path: " << targetMaskPath;
            WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
        }
    }
    catch (const std::exception &e)
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, e.what());
        return false;
    }

    msg << "Loading " << camName << " Reference Data Succeed";
    WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);
    return true;
}

bool Engine::InfoAlinerBasePose(int scanIdx, std::string robotName, Pose7D pose)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    // base robot이 일치하는 경우에는 robot에 입렵
    AlignerSettings settings;
    if (!GetAlignerSettings(_carType, scanIdx, settings))
    {
        msg << "cannot found alingersettins in scanIdx: " << scanIdx;
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
    }

    if (settings.BaseRobot == robotName)
    {
        _AlinerBaseRobot[scanIdx] = robotName;
    }

    _AlinerBasePose[scanIdx][robotName] = pose;

    return true;
}

bool Engine::EstimateShift(Pose7D *updatingPoses)
{
    std::stringstream msg;
    msg << "Starting 3D Alignment";
    WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);

    int alignIdx = _scanIdx;
    // _point3DSourceBufferMasterView.clear();
    _point3DSourceAlignedBuffer.clear();
    _individualEstimationTransformation.erase(alignIdx);
    _individualEstimationTransformation[alignIdx].clear();

    // check estimate
    AlignerSettings alignerSettings;
    if (!GetAlignerSettings(_carType, alignIdx, alignerSettings))
    {
        return false;
    }

    if (!alignerSettings.Use)
    {
        msg << "Estimation is not performed under these conditions.";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Check Use In AlignerSettings.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    std::vector<std::string> validatedCamList = GetValidatedCamList();
    std::vector<int> useScanIdx = StringToIntVector(alignerSettings.UseScanPoint);

    PointCloudBundle point3DRefAll;
    PointCloudBundle point3DSourceAll;
    std::map<std::string, PointCloudBundle> point3DRefCam;
    std::map<std::string, PointCloudBundle> point3DSourceCam;

    int scanCount = 0;
    Eigen::Vector3f scanShiftSum = Eigen::Vector3f(0, 0, 0);

#pragma region Transform // 3DMap -> 3DPointCloud, transform + merge
    for (size_t i = 0; i < useScanIdx.size(); i++)
    {
        for (const auto &camName : validatedCamList)
        {
            ScanSettings scanSettings;
            if (!GetScanSettings(_carType, useScanIdx[i], camName, scanSettings))
            {
                return false;
            }

            if (!scanSettings.Use)
            {
                continue;
            }

            msg << "useScan:" << useScanIdx[i] << " camName: " << camName;
            WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

            // transform
            PointCloudBundle point3DRefAlignBase;
            PointCloudBundle point3DSourceAlignBase;
            Eigen::Matrix4d TacRef = Eigen::Matrix4d::Identity();
            Eigen::Matrix4d TacSource = Eigen::Matrix4d::Identity();

            ReadyTransform(useScanIdx[i], alignIdx, camName, alignerSettings.isIndividualAlign);

            if (alignerSettings.isIndividualAlign)
            {
                _transformRef->GetTAlignCam(_camSettingsBuffer[camName].AttachedRobotName, camName, TacRef);
                _transformSource->GetTAlignCam(_camSettingsBuffer[camName].AttachedRobotName, camName, TacSource);
            }
            else
            {
                _transformRef->GetTAlignCam(alignerSettings.BaseRobot, camName, TacRef);
                _transformSource->GetTAlignCam(alignerSettings.BaseRobot, camName, TacSource);
            }
            CompareRefAndSourceTransform(camName, TacRef, TacSource);

            TransformPointCloud(_point3DRefBuffer[useScanIdx[i]][camName], point3DRefAlignBase, TacRef);
            TransformPointCloud(_point3DSourceBuffer[useScanIdx[i]][camName], point3DSourceAlignBase, TacSource);

            // merge
            if (alignerSettings.isIndividualAlign)
            {
                MergePointCloud(point3DRefCam[camName], point3DRefAlignBase);
                MergePointCloud(point3DSourceCam[camName], point3DSourceAlignBase);
            }
            else
            {
                MergePointCloud(point3DRefAll, point3DRefAlignBase);
                MergePointCloud(point3DSourceAll, point3DSourceAlignBase);
            }
        }

        msg << "ShowTransform scanIdx: " << useScanIdx[i];
        WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
        _transformRef->ShowTransform();
        _transformSource->ShowTransform();
    }
#pragma endregion

#pragma region Align  // initial transform + Align
    bool isEstimateSucceed = true;
    _initialTransformation[alignIdx] = Eigen::Matrix4d::Identity();
    if (alignerSettings.UseOtherAlignResult)
    {
        _initialTransformation[alignIdx] = GetAlignResult(alignerSettings.OtherAlignResultIndex, alignIdx);
    }
    else if (alignerSettings.isScanPoseShift)
    {
        _initialTransformation[alignIdx] = CalcInitialTransformationByScanShift(useScanIdx, validatedCamList);
    }

    _estimator->SetSettings(alignerSettings);
    if (alignerSettings.isIndividualAlign)
    {
        for (const auto &camName : validatedCamList)
        {
            _estimator->SetReference(point3DRefCam[camName]);
            _estimator->SetSource(point3DSourceCam[camName]);

            std::string robotName = _camSettingsBuffer[camName].AttachedRobotName;
            _fitnessScore = MaxFitnessScore;
            if (!_estimator->EstimateShiftPose(_initialTransformation[alignIdx], _individualEstimationTransformation[alignIdx][camName], _robotSettingsBuffer[robotName].RobotMaker, *updatingPoses, _fitnessScore))
            {
                continue;
            }
        }

        if (_individualEstimationTransformation[alignIdx].size() == 0)
        {
            return false;
        }
    }
    else
    {
        _estimator->SetReference(point3DRefAll);
        _estimator->SetSource(point3DSourceAll);

        _fitnessScore = MaxFitnessScore;
        if (!_estimator->EstimateShiftPose(_initialTransformation[alignIdx], _estimationTransformation[alignIdx], _robotSettingsBuffer[alignerSettings.BaseRobot].RobotMaker, *updatingPoses, _fitnessScore))
        {
            isEstimateSucceed = false;
        }
    }
#pragma endregion

#pragma region Transform // (install -> ref) for rendering

    for (size_t i = 0; i < useScanIdx.size(); i++)
    {
        for (const auto &camName : validatedCamList)
        {
            ScanSettings scanSettings;
            if (!GetScanSettings(_carType, useScanIdx[i], camName, scanSettings))
            {
                WriteFunctionFailedLog(LogType::ENG, __func__, "GetScanSettings Return false");
                return false;
            }

            if (!scanSettings.Use)
            {
                continue;
            }

            Eigen::Matrix4d estimationTransformation;
            if (alignerSettings.isIndividualAlign)
            {
                if (_individualEstimationTransformation[alignIdx].find(camName) == _individualEstimationTransformation[alignIdx].end())
                {
                    continue;
                }
                estimationTransformation = _individualEstimationTransformation[alignIdx][camName];
            }
            else
            {
                estimationTransformation = _estimationTransformation[alignIdx];
            }

            ReadyTransform(useScanIdx[i], alignIdx, camName, alignerSettings.isIndividualAlign);

            // Transform to Cam Coordinate System
            Eigen::Matrix4d TacRef = Eigen::Matrix4d::Identity();
            Eigen::Matrix4d TacSource = Eigen::Matrix4d::Identity();
            if (alignerSettings.isIndividualAlign)
            {
                _transformRef->GetTAlignCam(_camSettingsBuffer[camName].AttachedRobotName, camName, TacRef);
                _transformSource->GetTAlignCam(_camSettingsBuffer[camName].AttachedRobotName, camName, TacSource);
            }
            else
            {
                _transformRef->GetTAlignCam(alignerSettings.BaseRobot, camName, TacRef);
                _transformSource->GetTAlignCam(alignerSettings.BaseRobot, camName, TacSource);
            }

            // Transform src -> srcAligned -> ref for rendering
            Eigen::Matrix4d TcaRef = InverseTransform(TacRef);
            Eigen::Matrix4d TcAln_cSrc = TcaRef * estimationTransformation * TacSource;
            _estimator->TransformPointCloud(*_point3DSourceBuffer[useScanIdx[i]][camName].PointCloud, _point3DSourceAlignedBuffer[useScanIdx[i]][camName], TcAln_cSrc);
        }
    }
#pragma endregion

    return isEstimateSucceed;
}

bool Engine::PrepareRenderData(int scanIdx, std::string camName)
{
    _point3DSourceBufferMasterView[scanIdx][camName].clear();

    ScanSettings scanSettings;
    if (!GetScanSettings(_carType, scanIdx, camName, scanSettings))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetScanSettings Return false");
        return false;
    }

    if (!scanSettings.Use)
    {
        return false;
    }

    std::string caliFileRef;
    if (!GetCaliFileRef(scanIdx, camName, caliFileRef))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetCaliFileRef Return false");
        return false;
    }

    Pose7D scanPoseRef;
    if (!GetScanPoseRef(scanIdx, camName, scanPoseRef))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetScanPoseRef Return false");
        return false;
    }

    Pose7D scanPoseSource;
    if (!GetScanPoseSource(scanIdx, camName, scanPoseSource))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetScanPoseSource Return false");
        return false;
    }

    _transformRef->SetCamPose(camName, caliFileRef.c_str(), scanPoseRef);
    _transformSource->SetCamPose(camName, scanSettings.CalibFilePath, scanPoseSource);

    Scan3DMapBundle image3DRef;
    if (!GetImage3DRef(scanIdx, camName, image3DRef))
    {
        return false;
    }

    Scan3DMapBundle image3DSource;
    if (!GetImage3DSource(scanIdx, camName, image3DSource))
    {
        return false;
    }

    CalPointCloudBundle(image3DRef, _point3DRefBuffer[scanIdx][camName], true);
    CalPointCloudBundle(image3DSource, _point3DSourceBuffer[scanIdx][camName], false);

    Eigen::Matrix4d TbcRef;
    Eigen::Matrix4d TbcSrc;

    if (!_transformRef->GetTbc(camName, TbcRef) || !_transformSource->GetTbc(camName, TbcSrc))
    {
        return false;
    }

    Eigen::Matrix4d TcRef_cSrc = InverseTransform(TbcRef) * TbcSrc;
    _estimator->TransformPointCloud(*_point3DSourceBuffer[scanIdx][camName].PointCloud, _point3DSourceBufferMasterView[scanIdx][camName], TcRef_cSrc);
    return true;
}

bool Engine::ValidateAlignResult()
{
    // PointCloud-masterview + Tshift Adjusted + validation
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;
    int alignIdx = _scanIdx;

    // check estimate
    AlignerSettings alignerSettings;
    if (!GetAlignerSettings(_carType, alignIdx, alignerSettings))
    {
        return false;
    }

    if (!alignerSettings.Use)
    {
        msg << "Validation target alignIdx is not used.";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'ValidateAlignResult Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    std::vector<std::string> validatedCamList = GetValidatedCamList();
    std::vector<int> useScanIdx = StringToIntVector(alignerSettings.UseScanPoint);

    PointCloudBundle point3DRefAll;
    PointCloudBundle point3DSourceAll;
    std::map<std::string, PointCloudBundle> point3DRefCam;
    std::map<std::string, PointCloudBundle> point3DSourceCam;

    Pose7D validationPose;
    if (alignerSettings.isScanPoseShift)
    {
        validationPose = CalcValidationPoseByScanShift(useScanIdx, validatedCamList, _initialTransformation[alignIdx]);
    }
    else
    {
        Eigen::Matrix4d Tshift = InverseTransform(_estimationTransformation[alignIdx]);
        Eigen::Matrix3d rotationMatrix = Tshift.block(0, 0, 3, 3) * 1.0;
        RobotMaker robotMaker = getRobotMakerFromString(alignerSettings.BaseRobot);
        RotationRepresentation representation = MakerToRotationRepresentation(robotMaker);
        Eigen::Vector3d rotationVector = RotationMatrixToRotationVector<double, false, false, false>(rotationMatrix, representation) * 180.0 / EIGEN_PI;

        validationPose.tx = Tshift(0, 3);
        validationPose.ty = Tshift(1, 3);
        validationPose.tz = Tshift(2, 3);
        validationPose.rx = rotationVector(0);
        validationPose.ry = rotationVector(1);
        validationPose.rz = rotationVector(2);
    }

    if (!ValidateShiftInRange(alignIdx, alignerSettings, validationPose))
    {
        return false;
    }

    if (!validateAlignScore(alignerSettings.MaxScoreThreshold))
    {
        return false;
    }
    return true;
}

bool Engine::GetAlignData(std::string camName, int scanIdx, PointNormalType pointNormalType, std::vector<copick3d::PointNormal> *&pointTarget)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    switch (pointNormalType)
    {
    case PointNormalType::TARGET:
    {
        PointCloudBundle point3DRef;
        if (!GetPoint3DRef(scanIdx, camName, point3DRef))
        {
            WriteFunctionFailedLog(LogType::ENG, __func__, "GetPoint3DRef Return false");
            return false;
        }
        pointTarget = point3DRef.PointCloud.get();
        break;
    }
    case PointNormalType::SOURCE:
    {
        if (!GetPoint3DSourceMasterView(scanIdx, camName, pointTarget))
        {
            WriteFunctionFailedLog(LogType::ENG, __func__, "GetPoint3DSourceMasterView Return false");
            return false;
        }
        break;
    }
    case PointNormalType::SOURCE_ALIGNED:
    {
        if (!GetPoint3DSourceAligned(scanIdx, camName, pointTarget))
        {
            WriteFunctionFailedLog(LogType::ENG, __func__, "GetPoint3DSourceAligned Return false");
            return false;
        }
        break;
    }
    case PointNormalType::SOURCE_ORIGIN:
    {
        if (!GetPoint3DSourceOriginView(scanIdx, camName, pointTarget))
        {
            WriteFunctionFailedLog(LogType::ENG, __func__, "GetPoint3DSourceOriginView Return false");
            return false;
        }
        break;
    }
    default:
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "Invalid PointNormalType");
        return false;
    }
    }
    return true;
}

bool Engine::GetIndividualAlignResult(int alignIdx, std::string fromRobotName, std::string toRobotName, Eigen::Matrix4d &alignTransform)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    std::vector<std::string> validatedCamList = GetValidatedCamList();

    bool isFoundValidatedCam = false;
    std::string validatedCamName;
    for (const auto &camName : validatedCamList)
    {
        if (_camSettingsBuffer[camName].AttachedRobotName == fromRobotName)
        {
            isFoundValidatedCam = true;
            validatedCamName = camName;
            break;
        }
    }

    if (!isFoundValidatedCam)
    {
        msg << "Can not match validated cam with robot : " << fromRobotName;
        WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
        return false;
    }

    Eigen::Matrix4d fromAlignResult = _individualEstimationTransformation[alignIdx][validatedCamName];

    if (fromRobotName == toRobotName)
    {
        alignTransform = fromAlignResult;
    }
    else
    {
        Eigen::Matrix4d Tb1b2; // to b1, from b2
        if (!_transformRef->GetBaseTransform(toRobotName, fromRobotName, Tb1b2))
        {
            return false;
        }

        Pose7D toRobotAlignPose; // To Robot Install Pose
        if (!GetAlinerBasePose(alignIdx, toRobotName, toRobotAlignPose))
        {
            return false;
        }
        Eigen::Matrix4d Tba1;
        Tba1 = _transformRef->PoseToMatrix(toRobotName, toRobotAlignPose);

        Pose7D fromRobotAlignPose; // From Robot Install Pose
        if (!GetAlinerBasePose(alignIdx, fromRobotName, fromRobotAlignPose))
        {
            return false;
        }
        Eigen::Matrix4d Tba2;
        Tba2 = _transformRef->PoseToMatrix(fromRobotName, fromRobotAlignPose);

        // Trans toAlignResult
        alignTransform = TransformAlignResult(fromAlignResult, Tb1b2, Tba1, Tba2);
    }

    return true;
}

bool Engine::GetAlignScore(double &score, bool &isOk)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    score = _fitnessScore;

    isOk = false;
    AlignerSettings alignerSettings;
    if (!GetAlignerSettings(_carType, _scanIdx, alignerSettings))
    {
        return false;
    }

    alignerSettings.MaxScoreThreshold;
    isOk = score < alignerSettings.MaxScoreThreshold;

    return true;
}

bool Engine::GetShiftValue(int scanIdx, std::string robotName, bool returnInstallBasePose, Pose7D &shift)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    int alignIdx = scanIdx;
    AlignerSettings alignerSettings;
    if (!GetAlignerSettings(_carType, alignIdx, alignerSettings))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetAlignerSettings Return false");
        return false;
    }

    if (!alignerSettings.Use)
    {
        return false;
    }

    Eigen::Matrix4d totalShift = Eigen::Matrix4d::Identity();
    if (alignerSettings.isIndividualAlign)
    {
        Eigen::Matrix4d estimationTransfrom;
        if (GetIndividualAlignResult(alignIdx, robotName, robotName, estimationTransfrom))
        {
            totalShift = InverseTransform(estimationTransfrom);
        }
        else
        {
            // use another cam align result
            bool isFoundAnotherRobotResult = false;
            for (const auto &robotSettings : _robotSettingsBuffer)
            {
                std::string anotherRobotName = robotSettings.first;
                if (anotherRobotName == robotName)
                {
                    continue;
                }

                if (GetIndividualAlignResult(alignIdx, anotherRobotName, robotName, estimationTransfrom))
                {
                    isFoundAnotherRobotResult = true;
                    totalShift = InverseTransform(estimationTransfrom);
                    break;
                }
            }

            if (!isFoundAnotherRobotResult)
            {
                return false;
            }
        }
    }
    else
    {
        if (alignerSettings.BaseRobot != robotName)
        {
            Eigen::Matrix4d estimationTransformation = GetAlignResult(alignIdx, alignIdx, robotName);
            totalShift = InverseTransform(estimationTransformation);
        }
        else
        {
            totalShift = InverseTransform(_estimationTransformation[alignIdx]);
        }
    }

    msg << "totalShift" << std::endl;
    msg << totalShift;
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    //
    if (!returnInstallBasePose)
    {
        Eigen::Matrix4d Tis = totalShift;

        Pose7D BasePose;
        if (!GetAlinerBasePose(alignIdx, robotName, BasePose))
        {
            return false;
        }

        RobotSettings robotSettings;
        std::cout << "robotName: " << robotName << std::endl;
        if (!GetRobotSettings(robotName, robotSettings))
        {
            return false;
        }

        Eigen::Matrix4d Tbi = _transformRef->PoseToMatrix(robotName, BasePose);
        Eigen::Matrix4d Tbs = Tbi * Tis;
        Eigen::Matrix3d rotationMatrix = Tbs.block(0, 0, 3, 3) * 1.0;

        RotationRepresentation representation = MakerToRotationRepresentation(robotSettings.RobotMaker);
        // Eigen::Vector3d rotationVector = RotationMatrixToEulerAngles(rotationMatrix) * 180.0 / EIGEN_PI;
        Eigen::Vector3d rotationVector = RotationMatrixToRotationVector<double, false, false, false>(rotationMatrix, representation) * 180.0 / EIGEN_PI;

        // msg << "Tis: " << std::endl
        //     << Tis;
        // WriteLog(msg, SeverityLevel::DEBUG, __func__);
        // msg << "Tbi: " << std::endl
        //     << Tbi;
        // WriteLog(msg, SeverityLevel::DEBUG, __func__);
        // msg << "Tbs: " << std::endl
        //     << Tbs;
        // WriteLog(msg, SeverityLevel::DEBUG, __func__);
        // msg << "Tx: " << Tbs(0, 3) << ", Ty: " << Tbs(1, 3) << ", Tz: " << Tbs(2, 3);
        // WriteLog(msg, SeverityLevel::DEBUG, __func__);
        // msg << "Rx: " << rotationVector(0) << ", Ry: " << rotationVector(1) << ", Rz: " << rotationVector(2);
        // WriteLog(msg, SeverityLevel::DEBUG, __func__);
        Pose7D new_pose;
        shift.tx = Tbs(0, 3);
        shift.ty = Tbs(1, 3);
        shift.tz = Tbs(2, 3);
        shift.rx = rotationVector(0);
        shift.ry = rotationVector(1);
        shift.rz = rotationVector(2);

        msg << "Pose calulcated from " << robotName << " base " << std::endl;
        msg << "Tx: " << Tbs(0, 3) << ", Ty: " << Tbs(1, 3) << ", Tz: " << Tbs(2, 3) << std::endl;
        msg << "Rx: " << rotationVector(0) << ", Ry: " << rotationVector(1) << ", Rz: " << rotationVector(2);
        WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);

        return true;
    }
    else
    {
        RobotSettings robotSettings;
        std::cout << "robotName: " << robotName << std::endl;
        if (!GetRobotSettings(robotName, robotSettings))
        {
            return false;
        }

        Eigen::Matrix3d rotationMatrix = totalShift.block(0, 0, 3, 3) * 1.0;
        RotationRepresentation representation = MakerToRotationRepresentation(robotSettings.RobotMaker);
        // Eigen::Vector3d rotationVector = RotationMatrixToEulerAngles(rotationMatrix) * 180.0 / EIGEN_PI;
        Eigen::Vector3d rotationVector = RotationMatrixToRotationVector<double, false, false, false>(rotationMatrix, representation) * 180.0 / EIGEN_PI;

        shift.tx = totalShift(0, 3);
        shift.ty = totalShift(1, 3);
        shift.tz = totalShift(2, 3);
        shift.rx = rotationVector(0);
        shift.ry = rotationVector(1);
        shift.rz = rotationVector(2);

        msg << "Shift calculated from " << robotName << " install pose " << std::endl;
        msg << "Tx: " << totalShift(0, 3) << ", Ty: " << totalShift(1, 3) << ", Tz: " << totalShift(2, 3) << std::endl;
        msg << "Rx: " << rotationVector(0) << ", Ry: " << rotationVector(1) << ", Rz: " << rotationVector(2);
        WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);

        return true;
    }
}

bool Engine::GetMultiplicationShiftValue(int scanIdx, std::string robotName, bool returnInstallBasePose, int bodyAlignIndex, int partAlignIndex, Pose7D &shift)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    int alignIdx = scanIdx;
    AlignerSettings alignerSettings;
    if (!GetAlignerSettings(_carType, alignIdx, alignerSettings))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetAlignerSettings Return false");
        return false;
    }

    Eigen::Matrix4d totalShift = Eigen::Matrix4d::Identity();

    // bodyShift
    Eigen::Matrix4d bodyShift = InverseTransform(GetAlignResult(bodyAlignIndex, bodyAlignIndex, robotName)); // 파낙기준...

    // partShift
    Eigen::Matrix4d partShift = GetAlignResult(partAlignIndex, partAlignIndex, robotName);
    totalShift = partShift * bodyShift;

    msg << "bodyShift" << std::endl;
    msg << bodyShift;
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    msg << "partShift" << std::endl;
    msg << partShift;
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    msg << "totalShift" << std::endl;
    msg << totalShift;
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    //
    if (!returnInstallBasePose)
    {
        Eigen::Matrix4d Tis = totalShift;

        Pose7D BasePose;
        if (!GetAlinerBasePose(alignIdx, robotName, BasePose))
        {
            return false;
        }

        RobotSettings robotSettings;
        std::cout << "robotName: " << robotName << std::endl;
        if (!GetRobotSettings(robotName, robotSettings))
        {
            return false;
        }

        Eigen::Matrix4d Tbi = _transformRef->PoseToMatrix(robotName, BasePose);
        Eigen::Matrix4d Tbs = Tbi * Tis;
        Eigen::Matrix3d rotationMatrix = Tbs.block(0, 0, 3, 3) * 1.0;

        RotationRepresentation representation = MakerToRotationRepresentation(robotSettings.RobotMaker);
        // Eigen::Vector3d rotationVector = RotationMatrixToEulerAngles(rotationMatrix) * 180.0 / EIGEN_PI;
        Eigen::Vector3d rotationVector = RotationMatrixToRotationVector<double, false, false, false>(rotationMatrix, representation) * 180.0 / EIGEN_PI;

        // msg << "Tis: " << std::endl
        //     << Tis;
        // WriteLog(msg, SeverityLevel::DEBUG, __func__);
        // msg << "Tbi: " << std::endl
        //     << Tbi;
        // WriteLog(msg, SeverityLevel::DEBUG, __func__);
        // msg << "Tbs: " << std::endl
        //     << Tbs;
        // WriteLog(msg, SeverityLevel::DEBUG, __func__);
        // msg << "Tx: " << Tbs(0, 3) << ", Ty: " << Tbs(1, 3) << ", Tz: " << Tbs(2, 3);
        // WriteLog(msg, SeverityLevel::DEBUG, __func__);
        // msg << "Rx: " << rotationVector(0) << ", Ry: " << rotationVector(1) << ", Rz: " << rotationVector(2);
        // WriteLog(msg, SeverityLevel::DEBUG, __func__);
        Pose7D new_pose;
        shift.tx = Tbs(0, 3);
        shift.ty = Tbs(1, 3);
        shift.tz = Tbs(2, 3);
        shift.rx = rotationVector(0);
        shift.ry = rotationVector(1);
        shift.rz = rotationVector(2);

        msg << "Pose calulcated from " << robotName << " base " << std::endl;
        msg << "Tx: " << Tbs(0, 3) << ", Ty: " << Tbs(1, 3) << ", Tz: " << Tbs(2, 3) << std::endl;
        msg << "Rx: " << rotationVector(0) << ", Ry: " << rotationVector(1) << ", Rz: " << rotationVector(2);
        WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);

        return true;
    }
    else
    {
        RobotSettings robotSettings;
        std::cout << "robotName: " << robotName << std::endl;
        if (!GetRobotSettings(robotName, robotSettings))
        {
            return false;
        }

        Eigen::Matrix3d rotationMatrix = totalShift.block(0, 0, 3, 3) * 1.0;
        RotationRepresentation representation = MakerToRotationRepresentation(robotSettings.RobotMaker);
        // Eigen::Vector3d rotationVector = RotationMatrixToEulerAngles(rotationMatrix) * 180.0 / EIGEN_PI;
        Eigen::Vector3d rotationVector = RotationMatrixToRotationVector<double, false, false, false>(rotationMatrix, representation) * 180.0 / EIGEN_PI;

        shift.tx = totalShift(0, 3);
        shift.ty = totalShift(1, 3);
        shift.tz = totalShift(2, 3);
        shift.rx = rotationVector(0);
        shift.ry = rotationVector(1);
        shift.rz = rotationVector(2);

        msg << "Shift calculated from " << robotName << " install pose " << std::endl;
        msg << "Tx: " << totalShift(0, 3) << ", Ty: " << totalShift(1, 3) << ", Tz: " << totalShift(2, 3) << std::endl;
        msg << "Rx: " << rotationVector(0) << ", Ry: " << rotationVector(1) << ", Rz: " << rotationVector(2);
        WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);

        return true;
    }
}

bool Engine::ReadyTransform(int scanIdx, int AlignIdx, std::string camName, bool isIndividualAlign)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    std::string caliFileRef;
    if (!GetCaliFileRef(scanIdx, camName, caliFileRef))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetCaliFileRef Return false");
        return false;
    }

    Pose7D scanPoseRef;
    if (!GetScanPoseRef(scanIdx, camName, scanPoseRef))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetScanPoseRef Return false");
        return false;
    }

    Pose7D scanPoseSource;
    if (!GetScanPoseSource(scanIdx, camName, scanPoseSource))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetScanPoseSource Return false");
        return false;
    }

    ScanSettings scanSettings;
    if (!GetScanSettings(_carType, scanIdx, camName, scanSettings))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetScanSettings Return false");
        return false;
    }

    _transformRef->SetCamPose(camName, caliFileRef.c_str(), scanPoseRef);
    _transformSource->SetCamPose(camName, scanSettings.CalibFilePath, scanPoseSource);

    for (const auto &settingsFrom : _robotBaseCaliFilePath)
    {
        for (const auto &settingsTo : _robotBaseCaliFilePath[settingsFrom.first])
        {
            _transformRef->SetBaseTransform(settingsFrom.first, settingsTo.first, _robotBaseCaliFilePath[settingsFrom.first][settingsTo.first]);
            _transformSource->SetBaseTransform(settingsFrom.first, settingsTo.first, _robotBaseCaliFilePath[settingsFrom.first][settingsTo.first]);
        }
    }

    std::string AlinerBaseRobot;
    Pose7D AlinerBasePose;
    if (isIndividualAlign)
    {
        CamSettings camSettings;
        if (!GetCamSettings(camName, camSettings))
        {
            WriteFunctionFailedLog(LogType::ENG, __func__, "GetCamSettings Return false");
            return false;
        }
        AlinerBaseRobot = camSettings.AttachedRobotName;

        if (!GetAlinerBasePose(AlignIdx, AlinerBaseRobot, AlinerBasePose))
        {
            WriteFunctionFailedLog(LogType::ENG, __func__, "GetAlinerBasePose Return false");
            return false;
        }
    }
    else
    {
        if (!GetAlinerBaseRobot(AlignIdx, AlinerBaseRobot))
        {
            WriteFunctionFailedLog(LogType::ENG, __func__, "GetAlinerBaseRobot Return false");
            return false;
        }

        if (!GetAlinerBasePose(AlignIdx, AlinerBaseRobot, AlinerBasePose))
        {
            WriteFunctionFailedLog(LogType::ENG, __func__, "GetAlinerBasePose Return false");
            return false;
        }
    }

    msg << "AlinerBaseRobot : " + AlinerBaseRobot;
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
    _transformRef->SetAlignPose(AlinerBaseRobot, AlinerBasePose);
    _transformSource->SetAlignPose(AlinerBaseRobot, AlinerBasePose);

    return true;
}

bool Engine::CalPointCloudBundle(const Scan3DMapBundle &image3D, PointCloudBundle &point3D, bool isRef)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    AlignerSettings alignerSettings;
    if (!GetAlignerSettings(_carType, _scanIdx, alignerSettings))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetAlignerSettings Return false");
        return false;
    }

    int maxDepth = alignerSettings.MaxDepth;
    int minDepth = alignerSettings.MinDepth;

    int samplingRate;
    if (isRef)
    {
        samplingRate = alignerSettings.SamplingRateRef;
    }
    else
    {
        samplingRate = alignerSettings.SamplingRateSource;
    }

    if (samplingRate <= 0)
    {
        msg << "samplingRate: " << samplingRate << " is must be greater than 0";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "Set samplingRate to a value greater than 0.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        samplingRate = 1;
    }

    int samplingRateFiner = samplingRate * 2;
    int samplingRateReduced = samplingRate * 3;

    if (image3D.PointMap->cols > 2000)
    {
        samplingRateFiner *= 2;
        samplingRateReduced *= 2;
    }

    std::vector<copick3d::PointNormal> pointCloud, pointCloudFiner, pointCloudReduced;

    SamplingPointCloud(image3D, *image3D.RefMap, minDepth, maxDepth, samplingRate, samplingRateFiner, samplingRateReduced,
                       pointCloud, pointCloudFiner, pointCloudReduced);

    point3D.PointCloud = std::make_shared<std::vector<copick3d::PointNormal>>(pointCloud);
    point3D.PointCloudFiner = std::make_shared<std::vector<PointNormal>>(pointCloudFiner);
    point3D.PointCloudReduced = std::make_shared<std::vector<PointNormal>>(pointCloudReduced);

    return true;
}

bool Engine::CalPointCloudBundlePartMask(const Scan3DMapBundle &image3D, const cv::Mat &refMap, PointCloudBundle &point3D, bool isRef)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    OneScanGapCheckSettings settings;
    if (!GetOneScanGapCheckSettings(_carType, _scanIdx, settings))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetOneScanGapCheckSettings Return false");
        return false;
    }

    int maxDepth = settings.MaxDepth;
    int minDepth = settings.MinDepth;

    int samplingRate;
    if (isRef)
    {
        samplingRate = settings.SamplingRateRef;
    }
    else
    {
        samplingRate = settings.SamplingRateSource;
    }

    if (samplingRate <= 0)
    {
        msg << "samplingRate: " << samplingRate << " is must be greater than 0";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "Set samplingRate to a value greater than 0.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);

        samplingRate = 1;
    }

    int samplingRateFiner = samplingRate * 2;
    int samplingRateReduced = samplingRate * 3;

    if (image3D.PointMap->cols > 2000)
    {
        samplingRateFiner *= 2;
        samplingRateReduced *= 2;
    }

    std::vector<copick3d::PointNormal> pointCloud, pointCloudFiner, pointCloudReduced;

    SamplingPointCloud(image3D, refMap, minDepth, maxDepth, samplingRate, samplingRateFiner, samplingRateReduced,
                       pointCloud, pointCloudFiner, pointCloudReduced);

    point3D.PointCloud = std::make_shared<std::vector<copick3d::PointNormal>>(pointCloud);
    point3D.PointCloudFiner = std::make_shared<std::vector<PointNormal>>(pointCloudFiner);
    point3D.PointCloudReduced = std::make_shared<std::vector<PointNormal>>(pointCloudReduced);

    return true;
}

void Engine::SamplingPointCloud(const Scan3DMapBundle &map3D, const cv::Mat &refMap, const float minDepth, const float maxDepth,
                                int samplingRate, int samplingRateFiner, int samplingRateReduced,
                                std::vector<copick3d::PointNormal> &pointCloud,
                                std::vector<copick3d::PointNormal> &pointCloudFiner,
                                std::vector<copick3d::PointNormal> &pointCloudReduced)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    cv::Mat *pointMap = map3D.PointMap.get();
    cv::Mat *normalMap = map3D.NormalMap.get();
    cv::Mat *depthMap = map3D.DepthMap.get();

    for (size_t r = 0; r < pointMap->rows; ++r)
    {
        for (size_t c = 0; c < pointMap->cols; ++c)
        {
            float x = pointMap->at<cv::Vec3f>(r, c)[0];
            float y = pointMap->at<cv::Vec3f>(r, c)[1];
            float z = pointMap->at<cv::Vec3f>(r, c)[2];
            float depth = depthMap->at<float>(r, c);
            // float depth = sqrtf(x * x + y * y + z * z);

            if (depth < minDepth || depth > maxDepth)
            {
                pointMap->at<cv::Point3f>(r, c) = cv::Point3f(0, 0, 0);
                continue;
            }

            if (!refMap.empty())
            {
                float ref = refMap.at<u_char>(r, c);
                if (ref == 0.0)
                {
                    continue;
                }
            }

            float nx = normalMap->at<cv::Vec3f>(r, c)[0];
            float ny = normalMap->at<cv::Vec3f>(r, c)[1];
            float nz = normalMap->at<cv::Vec3f>(r, c)[2];

            PointNormal pt;
            pt.x = x;
            pt.y = y;
            pt.z = z;
            pt.nx = nx;
            pt.ny = ny;
            pt.nz = nz;

            if (r % samplingRateReduced == 0 && c % samplingRateReduced == 0)
            {
                pointCloudReduced.push_back(pt);
            }

            if (r % samplingRateFiner == 0 && c % samplingRateFiner == 0)
            {
                pointCloudFiner.push_back(pt);
            }

            if (r % samplingRate == 0 && c % samplingRate == 0)
            {
                pointCloud.push_back(pt);
            }
        }
    }

    msg << "pointCloudReduced size: " << pointCloudReduced.size() << std::endl;
    msg << "pointCloudFiner size: " << pointCloudFiner.size() << std::endl;
    msg << "pointCloud size: " << pointCloud.size();
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
}

void Engine::TransformPointCloud(const PointCloudBundle &pointCloud3DBundleOrigin, PointCloudBundle &pointCloud3DBundleTrans, const Eigen::Matrix4d &transformMatrix)
{
    std::vector<PointNormal> pointCloud, finerPointCloud, reducedPointCloud;
    // std::vector<PointNormal> feature3D;

    _estimator->TransformPointCloud(*pointCloud3DBundleOrigin.PointCloud, pointCloud, transformMatrix);
    _estimator->TransformPointCloud(*pointCloud3DBundleOrigin.PointCloudFiner, finerPointCloud, transformMatrix);
    _estimator->TransformPointCloud(*pointCloud3DBundleOrigin.PointCloudReduced, reducedPointCloud, transformMatrix);
    // _estimator->TransformPointCloud(pointCloud3DBundleOrigin.Feature3D.Point3D, feature3D, transformMatrix);

    pointCloud3DBundleTrans.PointCloud = std::make_shared<std::vector<PointNormal>>(pointCloud);
    pointCloud3DBundleTrans.PointCloudFiner = std::make_shared<std::vector<PointNormal>>(finerPointCloud);
    pointCloud3DBundleTrans.PointCloudReduced = std::make_shared<std::vector<PointNormal>>(reducedPointCloud);
    // pointCloud3DBundleTrans.Feature3D.Point3D = feature3D;
}

void Engine::MergePointCloud(PointCloudBundle &pointCloudBundleBase, const PointCloudBundle &pointCloudBundleToAdd)
{
    pointCloudBundleBase.PointCloud->insert(pointCloudBundleBase.PointCloud->end(), pointCloudBundleToAdd.PointCloud->begin(), pointCloudBundleToAdd.PointCloud->end());
    pointCloudBundleBase.PointCloudFiner->insert(pointCloudBundleBase.PointCloudFiner->end(), pointCloudBundleToAdd.PointCloudFiner->begin(), pointCloudBundleToAdd.PointCloudFiner->end());
    pointCloudBundleBase.PointCloudReduced->insert(pointCloudBundleBase.PointCloudReduced->end(), pointCloudBundleToAdd.PointCloudReduced->begin(), pointCloudBundleToAdd.PointCloudReduced->end());
}

bool Engine::CompareRefAndSourceTransform(std::string camName, Eigen::Matrix4d TacRef, Eigen::Matrix4d TacSource)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    std::string caliFileRef, caliFileSource;
    Pose7D scanPoseRef, scanPoseSource;
    bool result = true;

    if (!_transformRef->GetCaliFilePath(camName, caliFileRef))
    {
        return false;
    }

    if (!_transformSource->GetCaliFilePath(camName, caliFileSource))
    {
        return false;
    }

    Eigen::Matrix4d calRef = loadTransform<double>(caliFileRef);
    Eigen::Matrix4d calSource = loadTransform<double>(caliFileSource);
    if (!CompareTransformMatrix(calRef, calSource, 0.0))
    {
        msg << "There is a difference between the caliFileRef and caliFileSource";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "Ref caliFile path: " << caliFileRef;
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "Source caliFile path: " << caliFileSource;
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        result = false;
    }

    if (_camSettingsBuffer[camName].Handeye)
    {
        if (!_transformRef->GetCamPose(camName, scanPoseRef))
        {
            return false;
        }

        if (!_transformSource->GetCamPose(camName, scanPoseSource))
        {
            return false;
        }

        bool isRadian = _robotSettingsBuffer[_camSettingsBuffer[camName].AttachedRobotName].IsRadian;
        if (!ComparePose(scanPoseRef, scanPoseSource, isRadian))
        {
            msg << "There is a difference between the Ref and Source poses";
            WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

            msg << "Ref Pose: " << scanPoseRef;
            WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

            msg << "Source Pose: " << scanPoseSource;
            WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

            result = false;
        }
    }

    if (!CompareTransformMatrix(TacRef, TacSource, 0.1))
    {
        msg << "There is a difference between the TacRef and TacSource";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "TacRef: " << TacRef;
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "TacSource: " << TacSource;
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        result = false;
    }

    return result;
}

bool Engine::ComparePose(Pose7D pose1, Pose7D pose2, bool isRadian)
{
    double diffThresholdT, diffThresholdR;
    diffThresholdT = 1; // mm

    if (isRadian)
    {
        diffThresholdR = 0.002;
    }
    else
    {
        diffThresholdR = 0.05;
    }

    if (abs(pose1.tx - pose2.tx) > diffThresholdT)
        return false;
    if (abs(pose1.ty - pose2.ty) > diffThresholdT)
        return false;
    if (abs(pose1.tz - pose2.tz) > diffThresholdT)
        return false;

    if (abs(pose1.rx - pose2.rx) > diffThresholdR)
        return false;
    if (abs(pose1.ry - pose2.ry) > diffThresholdR)
        return false;
    if (abs(pose1.rz - pose2.rz) > diffThresholdR)
        return false;

    return true;
}

bool Engine::CompareTransformMatrix(Eigen::Matrix4d T1, Eigen::Matrix4d T2, double diffThreshold)
{
    std::stringstream msg;

    if (abs(T1(0, 0) - T2(0, 0)) > diffThreshold)
        return false;
    if (abs(T1(0, 1) - T2(0, 1)) > diffThreshold)
        return false;
    if (abs(T1(0, 2) - T2(0, 2)) > diffThreshold)
        return false;
    if (abs(T1(0, 3) - T2(0, 3)) > diffThreshold)
        return false;

    if (abs(T1(1, 0) - T2(1, 0)) > diffThreshold)
        return false;
    if (abs(T1(1, 1) - T2(1, 1)) > diffThreshold)
        return false;
    if (abs(T1(1, 2) - T2(1, 2)) > diffThreshold)
        return false;
    if (abs(T1(1, 3) - T2(1, 3)) > diffThreshold)
        return false;

    if (abs(T1(2, 0) - T2(2, 0)) > diffThreshold)
        return false;
    if (abs(T1(2, 1) - T2(2, 1)) > diffThreshold)
        return false;
    if (abs(T1(2, 2) - T2(2, 2)) > diffThreshold)
        return false;
    if (abs(T1(2, 3) - T2(2, 3)) > diffThreshold)
        return false;

    if (T1(3, 0) != 0 || T2(3, 0) != 0 || T1(3, 1) != 0 || T2(3, 1) != 0 || T1(3, 2) != 0 || T2(3, 2) != 0 || T1(3, 3) != 1 || T2(3, 3) != 1)
    {
        msg << "TransformMatrix format is wrong";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    return true;
}

bool Engine::CalScanShift(int scanIdx, std::string camName, int &scanCount, Eigen::Vector3f &scanShiftSum)
{
    Pose7D scanPoseRef;
    if (!GetScanPoseRef(scanIdx, camName, scanPoseRef))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetScanPoseRef Return false");
        return false;
    }

    Pose7D scanPoseSource;
    if (!GetScanPoseSource(scanIdx, camName, scanPoseSource))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetScanPoseSource Return false");
        return false;
    }

    scanCount++;
    scanShiftSum(0) += (scanPoseRef.tx - scanPoseSource.tx);
    scanShiftSum(1) += (scanPoseRef.ty - scanPoseSource.ty);
    scanShiftSum(2) += (scanPoseRef.tz - scanPoseSource.tz);

    return true;
}

Eigen::Matrix4d Engine::GetShiftTransform(int scanCount, Eigen::Vector3f scanShiftSum)
{
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();

    if (scanCount != 0)
    {
        transform(0, 3) = (double)scanShiftSum(0) / scanCount;
        transform(1, 3) = (double)scanShiftSum(1) / scanCount;
        transform(2, 3) = (double)scanShiftSum(2) / scanCount;
    }

    return transform;
}

std::vector<int> Engine::StringToIntVector(const std::string &scanPoint)
{
    std::vector<int> scanIdx;
    std::vector<std::string> scanString = copick3d::split(scanPoint, ' ');
    for (size_t i = 0; i < scanString.size(); i++)
    {
        scanIdx.push_back(std::stoi(scanString[i]));
    }

    return scanIdx;
}

std::vector<float> Engine::StringToFloatVector(const std::string &settingValue)
{
    std::vector<float> floatValues;
    std::vector<std::string> stringValues = copick3d::split(settingValue, ' ');
    for (size_t i = 0; i < stringValues.size(); i++)
    {
        floatValues.push_back(std::stod(stringValues[i]));
    }

    return floatValues;
}

bool Engine::CheckSplitSize(int minSize, const std::string &strSettingValue, std::string base, std::string compare)
{
    std::stringstream msg;
    std::vector<std::string> valueVector = copick3d::split(strSettingValue, ' ');
    int valueCount = valueVector.size();

    if (minSize > valueCount)
    {
        msg << compare << "(" << valueCount << ")must bigger then " << base << "(" << minSize << ") ";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Check " << compare << "in " << base;
        WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);
        return false;
    }

    return true;
}

AlignerSettings Engine::OneScanGapCheckToAlign(OneScanGapCheckSettings settings)
{
    AlignerSettings alignSettings;

    alignSettings.Use = settings.Use;
    alignSettings.MinDepth = settings.MinDepth;
    alignSettings.MaxDepth = settings.MaxDepth;
    strcpy_s(alignSettings.BaseRobot, settings.BaseRobot);
    strcpy_s(alignSettings.OptPolicy, settings.OptPolicy);
    alignSettings.ReducedStageThreshold = settings.ReducedStageThreshold;
    alignSettings.FinerStageThreshold = settings.FinerStageThreshold;
    alignSettings.FinalStageThreshold = settings.FinalStageThreshold;
    alignSettings.ReducedMaxNumIterations = settings.ReducedMaxNumIterations;
    alignSettings.FinerMaxNumIterations = settings.FinerMaxNumIterations;
    alignSettings.FinalMaxNumIterations = settings.FinalMaxNumIterations;
    alignSettings.SamplingRateRef = settings.SamplingRateRef;
    alignSettings.SamplingRateSource = settings.SamplingRateSource;

    alignSettings.UseOtherAlignResult = false;

    return alignSettings;
}

Eigen::Matrix4d Engine::CalcInitialTransformationByScanShift(std::vector<int> useScanIdx, std::vector<std::string> validatedCamList)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::ENG, __func__);

    Eigen::Matrix4d initialTransformation = Eigen::Matrix4d::Identity();

    // select scan idx and cam
    int selectedScanIdx;
    std::string selectedCamName;
    if (!SelectScanIdxAndCam(useScanIdx, validatedCamList, selectedScanIdx, selectedCamName))
    {
        return initialTransformation;
    }
    std::string selectedRobotName = _camSettingsBuffer[selectedCamName].AttachedRobotName;

    // get parts
    ReadyTransform(selectedScanIdx, selectedScanIdx, selectedCamName, false);

    Eigen::Matrix4d T_b_iRef = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d T_iRef_b = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d T_b_sRef = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d T_b_sSrc = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d T_sSrc_b = Eigen::Matrix4d::Identity();

    if (!_transformRef->GetTbi(selectedRobotName, T_b_iRef))
    {
        return initialTransformation;
    }

    if (!_transformRef->GetTbt(selectedCamName, T_b_sRef))
    {
        return initialTransformation;
    }

    if (!_transformSource->GetTbt(selectedCamName, T_b_sSrc))
    {
        return initialTransformation;
    }

    T_iRef_b = InverseTransform(T_b_iRef);
    T_sSrc_b = InverseTransform(T_b_sSrc);
    // calculate
    // initialTransformation = T_iSrc_iRef = T_iSrc_sSrc * T_sSrc_sRef * T_sRef_iRef;
    // initialTransformation = T_iSrc_sSrc * (T_sSrc_b * T_b_sRef) * T_sRef_iRef;
    // initialTransformation = T_iRef_sRef * (T_sSrc_b * T_b_sRef) * T_sRef_iRef; // T_iSrc_sSrc = T_iRef_sRef 가정정
    // initialTransformation = (T_iRef_b * T_b_sRef) * (T_sSrc_b * T_b_sRef) * (T_sRef_b * T_b_iRef);
    initialTransformation = T_iRef_b * T_b_sRef * T_sSrc_b * T_b_iRef;

    return initialTransformation;
}

Pose7D Engine::CalcValidationPoseByScanShift(std::vector<int> useScanIdx, std::vector<std::string> validatedCamList, Eigen::Matrix4d initialTransformation)
{
    std::stringstream msg;
    WriteFunctionStartLog(LogType::ENG, __func__);
    Pose7D validationPose;

    // select scan idx and cam
    int selectedScanIdx;
    std::string selectedCamName;
    if (!SelectScanIdxAndCam(useScanIdx, validatedCamList, selectedScanIdx, selectedCamName))
    {
        return validationPose;
    }

    // adjust shift base (ref scan pose => src scan pose)
    Eigen::Matrix4d shiftOrigin = InverseTransform(_estimationTransformation[selectedScanIdx]);
    Eigen::Matrix4d shiftAdjusted = initialTransformation * shiftOrigin;

    // represent shift matrix into 6D pose
    std::string scanRobot = _camSettingsBuffer[selectedCamName].AttachedRobotName;
    RotationRepresentation representation = MakerToRotationRepresentation(_robotSettingsBuffer[scanRobot].RobotMaker);
    Eigen::Matrix3d rotationMatrix = shiftAdjusted.block(0, 0, 3, 3);
    Eigen::Vector3d rotationVector = RotationMatrixToRotationVector<double, false, false, false>(rotationMatrix, representation) * 180.0 / EIGEN_PI;

    validationPose.tx = shiftAdjusted(0, 3);
    validationPose.ty = shiftAdjusted(1, 3);
    validationPose.tz = shiftAdjusted(2, 3);
    validationPose.rx = rotationVector(0);
    validationPose.ry = rotationVector(1);
    validationPose.rz = rotationVector(2);

    msg << "validationPose : " << validationPose << std::endl;
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    return validationPose;
}

bool Engine::SelectScanIdxAndCam(std::vector<int> useScanIdx, std::vector<std::string> validatedCamList, int &selectedScanIdx, std::string &selectedCamName)
{
    std::stringstream msg;
    selectedScanIdx = useScanIdx[0];
    selectedCamName = validatedCamList[0];

    int totalScanCam = 0;
    for (const auto &camName : validatedCamList)
    {
        ScanSettings scanSettings;
        if (!GetScanSettings(_carType, selectedScanIdx, camName, scanSettings))
        {
            continue;
        }

        if (scanSettings.Use)
        {
            selectedCamName = camName;
        }

        totalScanCam++;
    }

    if (totalScanCam == 0)
    {
        return false;
    }

    if (useScanIdx.size() > 1 || totalScanCam > 1)
    {
        msg << "This calculation does not account for cases involving multiple cameras or multiple captures. Use with caution.";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);

        msg << "useScanIdx.size: " << useScanIdx.size() << " totalScanCam: " << totalScanCam;
        WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
    }

    return true;
}

bool Engine::GetCarName(int carIdx, std::string &carName)
{
    std::stringstream msg;

    if (_carNames.find(carIdx) == _carNames.end())
    {
        msg << carIdx << " not found in _carNames ";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    carName = _carNames[carIdx];
    return true;
}

bool Engine::GetRobotSettings(std::string robotName, RobotSettings &robotSettings)
{
    std::stringstream msg;

    if (_robotSettingsBuffer.find(robotName) == _robotSettingsBuffer.end())
    {
        msg << robotName << " not found in _robotSettingsBuffer ";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    robotSettings = _robotSettingsBuffer[robotName];
    return true;
}

bool Engine::GetCamSettings(std::string camName, CamSettings &camSettings)
{
    std::stringstream msg;

    if (_camSettingsBuffer.find(camName) == _camSettingsBuffer.end())
    {
        msg << camName << " not found in _camSettingsBuffer ";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    camSettings = _camSettingsBuffer[camName];
    return true;
}

bool Engine::GetAlinerBaseRobot(int scanIdx, std::string &robotName)
{
    std::stringstream msg;

    if (_AlinerBaseRobot.find(scanIdx) == _AlinerBaseRobot.end())
    {
        msg << scanIdx << " not found in _AlinerBaseRobot ";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    robotName = _AlinerBaseRobot[scanIdx];
    return true;
}

bool Engine::GetAlinerBasePose(int scanIdx, std::string robotName, Pose7D &pose)
{
    std::stringstream msg;

    if (_AlinerBasePose.find(scanIdx) == _AlinerBasePose.end())
    {
        msg << scanIdx << " not found in _AlinerBaseRobot ";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_AlinerBasePose[scanIdx].find(robotName) == _AlinerBasePose[scanIdx].end())
    {
        msg << "robotName: " << robotName << " not found in _AlinerBasePose";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    pose = _AlinerBasePose[scanIdx][robotName];
    return true;
}

bool Engine::GetScanSettings(int carType, int scanIdx, std::string camName, ScanSettings &scanSettings)
{
    std::stringstream msg;

    if (_scanSettingsBuffer.find(carType) == _scanSettingsBuffer.end())
    {
        msg << "carType: " << carType << " not found in _scanSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_scanSettingsBuffer[carType].find(scanIdx) == _scanSettingsBuffer[carType].end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _scanSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_scanSettingsBuffer[carType][scanIdx].find(camName) == _scanSettingsBuffer[carType][scanIdx].end())
    {
        msg << "camName: " << camName << " not found in _scanSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    scanSettings = _scanSettingsBuffer[carType][scanIdx][camName];
    return true;
}

bool Engine::GetAlignerSettings(int carType, int scanIdx, AlignerSettings &alignerSettings)
{
    std::stringstream msg;

    if (_alignerSettingsBuffer.find(carType) == _alignerSettingsBuffer.end())
    {
        msg << "carType: " << carType << " not found in _alignerSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_alignerSettingsBuffer[carType].find(scanIdx) == _alignerSettingsBuffer[carType].end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _alignerSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    alignerSettings = _alignerSettingsBuffer[carType][scanIdx];
    return true;
}

bool Engine::GetTwoScanGapCheckSettings(int carType, int scanIdx, TwoScanGapCheckSettings &twoScanGapCheckSettings)
{
    std::stringstream msg;

    if (_twoScanGapCheckSettingsBuffer.find(carType) == _twoScanGapCheckSettingsBuffer.end())
    {
        msg << "carType: " << carType << " not found in _twoScanGapCheckSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_twoScanGapCheckSettingsBuffer[carType].find(scanIdx) == _twoScanGapCheckSettingsBuffer[carType].end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _twoScanGapCheckSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    twoScanGapCheckSettings = _twoScanGapCheckSettingsBuffer[carType][scanIdx];
    return true;
}

bool Engine::GetOneScanGapCheckSettings(int carType, int scanIdx, OneScanGapCheckSettings &oneScanGapCheckSettings)
{
    std::stringstream msg;

    if (_oneScanGapCheckSettingsBuffer.find(carType) == _oneScanGapCheckSettingsBuffer.end())
    {
        msg << "carType: " << carType << " not found in _oneScanGapCheckSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_oneScanGapCheckSettingsBuffer[carType].find(scanIdx) == _oneScanGapCheckSettingsBuffer[carType].end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _oneScanGapCheckSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    oneScanGapCheckSettings = _oneScanGapCheckSettingsBuffer[carType][scanIdx];
    return true;
}

bool Engine::GetRobotBaseCaliFilePath(std::string robotNameTo, std::string robotNameFrom, std::string &robotBaseCaliFilePath)
{
    std::stringstream msg;

    if (_robotBaseCaliFilePath.find(robotNameTo) == _robotBaseCaliFilePath.end())
    {
        msg << "robotNameTo: " << robotNameTo << " not found in _robotBaseCaliFilePath";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_robotBaseCaliFilePath[robotNameTo].find(robotNameFrom) == _robotBaseCaliFilePath[robotNameTo].end())
    {
        msg << "robotNameFrom: " << robotNameFrom << " not found in _robotBaseCaliFilePath";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    robotBaseCaliFilePath = _robotBaseCaliFilePath[robotNameTo][robotNameFrom];
    return true;
}

bool Engine::GetCountSettings(int carType, int scanIdx, CountSettings &countSettings)
{
    std::stringstream msg;

    if (_countSettingsBuffer.find(carType) == _countSettingsBuffer.end())
    {
        msg << "carType: " << carType << " not found in _countSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_countSettingsBuffer[carType].find(scanIdx) == _countSettingsBuffer[carType].end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _countSettingsBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    countSettings = _countSettingsBuffer[carType][scanIdx];
    return true;
}

bool Engine::GetCaliFileRef(int scanIdx, std::string camName, std::string &caliFileRef)
{
    std::stringstream msg;

    if (_caliFileRefBuffer.find(scanIdx) == _caliFileRefBuffer.end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _caliFileRefBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_caliFileRefBuffer[scanIdx].find(camName) == _caliFileRefBuffer[scanIdx].end())
    {
        msg << "camName: " << camName << " not found in _caliFileRefBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    caliFileRef = _caliFileRefBuffer[scanIdx][camName];
    return true;
}

bool Engine::GetScanPoseRef(int scanIdx, std::string camName, Pose7D &scanPoseRef)
{
    std::stringstream msg;

    if (_scanPoseRefBuffer.find(scanIdx) == _scanPoseRefBuffer.end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _scanPoseRefBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_scanPoseRefBuffer[scanIdx].find(camName) == _scanPoseRefBuffer[scanIdx].end())
    {
        msg << "camName: " << camName << " not found in _scanPoseRefBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    scanPoseRef = _scanPoseRefBuffer[scanIdx][camName];
    return true;
}

bool Engine::GetScanPoseSource(int scanIdx, std::string camName, Pose7D &scanPoseSource)
{
    std::stringstream msg;

    if (_scanPoseSourceBuffer.find(scanIdx) == _scanPoseSourceBuffer.end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _scanPoseSourceBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_scanPoseSourceBuffer[scanIdx].find(camName) == _scanPoseSourceBuffer[scanIdx].end())
    {
        msg << "camName: " << camName << " not found in _scanPoseSourceBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    scanPoseSource = _scanPoseSourceBuffer[scanIdx][camName];
    return true;
}

bool Engine::GetPartRefMask(int scanIdx, std::string camName, int partIdx, std::shared_ptr<cv::Mat> &refMask)
{
    std::stringstream msg;

    if (_partRefMask.find(scanIdx) == _partRefMask.end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _partRefMask";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_partRefMask[scanIdx].find(camName) == _partRefMask[scanIdx].end())
    {
        msg << "camName: " << camName << " not found in _partRefMask";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_partRefMask[scanIdx][camName].find(partIdx) == _partRefMask[scanIdx][camName].end())
    {
        msg << "partIdx: " << partIdx << " not found in _partRefMask";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    refMask = _partRefMask[scanIdx][camName][partIdx];
    return true;
}

bool Engine::GetImage3DRef(int scanIdx, std::string camName, Scan3DMapBundle &image3DRef)
{
    std::stringstream msg;

    if (_image3DRefBuffer.find(scanIdx) == _image3DRefBuffer.end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _image3DRefBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_image3DRefBuffer[scanIdx].find(camName) == _image3DRefBuffer[scanIdx].end())
    {
        msg << "camName: " << camName << " not found in _image3DRefBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    image3DRef = _image3DRefBuffer[scanIdx][camName];
    return true;
}

bool Engine::GetImage3DSource(int scanIdx, std::string camName, Scan3DMapBundle &image3DSource)
{
    std::stringstream msg;

    if (_image3DSourceBuffer.find(scanIdx) == _image3DSourceBuffer.end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _image3DSourceBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_image3DSourceBuffer[scanIdx].find(camName) == _image3DSourceBuffer[scanIdx].end())
    {
        msg << "camName: " << camName << " not found in _image3DSourceBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    image3DSource = _image3DSourceBuffer[scanIdx][camName];
    return true;
}

bool Engine::GetPoint3DRef(int scanIdx, std::string camName, PointCloudBundle &point3DRef)
{
    std::stringstream msg;

    if (_point3DRefBuffer.find(scanIdx) == _point3DRefBuffer.end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _point3DRefBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_point3DRefBuffer[scanIdx].find(camName) == _point3DRefBuffer[scanIdx].end())
    {
        msg << "camName: " << camName << " not found in _point3DRefBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    point3DRef = _point3DRefBuffer[scanIdx][camName];
    return true;
}

bool Engine::GetPoint3DSource(int scanIdx, std::string camName, PointCloudBundle &point3DSource)
{
    std::stringstream msg;

    if (_point3DSourceBuffer.find(scanIdx) == _point3DSourceBuffer.end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _point3DSourceBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_point3DSourceBuffer[scanIdx].find(camName) == _point3DSourceBuffer[scanIdx].end())
    {
        msg << "camName: " << camName << " not found in _point3DSourceBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    point3DSource = _point3DSourceBuffer[scanIdx][camName];
    return true;
}

bool Engine::GetPoint3DSourceMasterView(int scanIdx, std::string camName, std::vector<copick3d::PointNormal> *&point3DSourceMasterView)
{
    std::stringstream msg;

    if (_point3DSourceBufferMasterView.find(scanIdx) == _point3DSourceBufferMasterView.end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _point3DSourceBufferMasterView";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_point3DSourceBufferMasterView[scanIdx].find(camName) == _point3DSourceBufferMasterView[scanIdx].end())
    {
        msg << "camName: " << camName << " not found in _point3DSourceBufferMasterView";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    point3DSourceMasterView = &_point3DSourceBufferMasterView[scanIdx][camName];
    return true;
}

bool Engine::GetPoint3DSourceAligned(int scanIdx, std::string camName, std::vector<copick3d::PointNormal> *&point3DSourceAligned)
{
    std::stringstream msg;

    if (_point3DSourceAlignedBuffer.find(scanIdx) == _point3DSourceAlignedBuffer.end())
    {
        msg << "scanIdx: " << scanIdx << " not found in _point3DSourceAlignedBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_point3DSourceAlignedBuffer[scanIdx].find(camName) == _point3DSourceAlignedBuffer[scanIdx].end())
    {
        msg << "camName: " << camName << " not found in _point3DSourceAlignedBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    point3DSourceAligned = &_point3DSourceAlignedBuffer[scanIdx][camName];
    return true;
}

bool Engine::GetPoint3DSourceOriginView(int scanIdx, std::string camName, std::vector<copick3d::PointNormal> *&point3DSourceOrigin)
{
    std::stringstream msg;

    Scan3DMapBundle image3DSource;
    if (!GetImage3DSource(scanIdx, camName, image3DSource))
    {
        return false;
    }
    if (!CalPointCloudBundle(image3DSource, _point3DSourceBuffer[scanIdx][camName], false))
    {
        return false;
    };
    point3DSourceOrigin = _point3DSourceBuffer[scanIdx][camName].PointCloud.get();
    return true;
}

Eigen::Matrix4d Engine::GetAlignResult(int fromAlignIdx, int toAlignIdx, std::string toRobotName)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    // to 1, from 2
    std::string fromRobotName;
    Pose7D fromRobotPose, toRobotPose;

    Eigen::Matrix4d shift_i1 = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d shift_i2 = Eigen::Matrix4d::Identity();

    if (!GetAlinerBaseRobot(fromAlignIdx, fromRobotName))
    {
        return Eigen::Matrix4d::Identity();
    }

    if (toRobotName == "")
    {
        if (!GetAlinerBaseRobot(toAlignIdx, toRobotName))
        {
            return Eigen::Matrix4d::Identity();
        }
    }

    if (!GetAlinerBasePose(fromAlignIdx, fromRobotName, fromRobotPose))
    {
        return Eigen::Matrix4d::Identity();
    }

    if (!GetAlinerBasePose(toAlignIdx, toRobotName, toRobotPose))
    {
        return Eigen::Matrix4d::Identity();
    }

    Eigen::Matrix4d Tbi1 = _transformRef->PoseToMatrix(toRobotName, toRobotPose);
    Eigen::Matrix4d Tbi2 = _transformRef->PoseToMatrix(fromRobotName, fromRobotPose);

    Eigen::Matrix4d Tb1b2;
    if (!_transformRef->GetBaseTransform(toRobotName, fromRobotName, Tb1b2))
    {
        return Eigen::Matrix4d::Identity();
    }

    if (_estimationTransformation.find(fromAlignIdx) == _estimationTransformation.end())
    {
        msg << fromAlignIdx << " not found in _estimationTransformation ";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return Eigen::Matrix4d::Identity();
    }

    // msg << LogType::ENG;
    // msg << "fromRobotName: " << fromRobotName << " toRobotName: " << toRobotName;
    // WriteLog(msg, SeverityLevel::DEBUG, __func__);
    //
    // msg << LogType::ENG;
    // msg << "Ts2_i2: " << Ts2_i2;
    // WriteLog(msg, SeverityLevel::DEBUG, __func__);
    //
    // msg << LogType::ENG;
    // msg << "Tbi1: " << Tbi1;
    // WriteLog(msg, SeverityLevel::DEBUG, __func__);
    //
    // msg << LogType::ENG;
    // msg << "toRobotPose: " << toRobotPose;
    // WriteLog(msg, SeverityLevel::DEBUG, __func__);
    //
    // msg << LogType::ENG;
    // msg << "Tbi2: " << Tbi2;
    // WriteLog(msg, SeverityLevel::DEBUG, __func__);
    //
    // msg << LogType::ENG;
    // msg << "fromRobotPose: " << fromRobotPose;
    // WriteLog(msg, SeverityLevel::DEBUG, __func__);
    //
    // msg << LogType::ENG;
    // msg << "Tb1b2: " << Tb1b2;
    // WriteLog(msg, SeverityLevel::DEBUG, __func__);
    ////
    //
    // msg << LogType::ENG;
    // msg << "Ts1_i1: " << Ts1_i1;
    // WriteLog(msg, SeverityLevel::DEBUG, __func__);

    return TransformAlignResult(_estimationTransformation[fromAlignIdx], Tb1b2, Tbi1, Tbi2);
}

Eigen::Matrix4d Engine::TransformAlignResult(const Eigen::Matrix4d &alignResult, const Eigen::Matrix4d &Tb1b2, const Eigen::Matrix4d &Tbi1, const Eigen::Matrix4d &Tbi2)
{
    Eigen::Matrix4d Tib1 = InverseTransform(Tbi1);

    Eigen::Matrix4d Ti1_i2 = Tib1 * Tb1b2 * Tbi2;
    Eigen::Matrix4d Ti2_i1 = InverseTransform(Ti1_i2);
    Eigen::Matrix4d Ts1_s2 = Ti1_i2; // This formula assumes the subject is a rigid body

    Eigen::Matrix4d Ts2_i2 = alignResult;
    Eigen::Matrix4d Ts1_i1 = Ts1_s2 * Ts2_i2 * Ti2_i1;

    return Ts1_i1;
}

int Engine::CheckDistanceToObject(std::string camName)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    CountSettings countSettings;
    if (!GetCountSettings(_carType, _scanIdx, countSettings))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetScanSettings Return false");
        return -1;
    }
    int minDistance = countSettings.MinDistance;
    int maxDistance = countSettings.MaxDistance;

    double distance = CalDistance(camName);
    int count = 0;

    if (distance == -1) // cam buffer is empty
    {
        count = -1;
    }
    else if (distance < minDistance)
    {
        count = 1;
    }
    else if (distance < maxDistance)
    {
        count = 2;
    }
    else
    {
        count = 3;
    }

    msg << "Counting Number " << count << " And Measuring Distance " << distance;
    WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);

    return count;
}

double Engine::CalDistance(std::string camName)
{
    std::stringstream msg;
    double distance = 10000;

    if (_image3DSourceBuffer[_scanIdx].find(camName) == _image3DSourceBuffer[_scanIdx].end())
    {
        msg << "camName: " << camName << " not found in _image3DSourceBuffer";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'CalDistance Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);

        return -1;
    }

    cv::Mat *depthMap = _image3DSourceBuffer[_scanIdx][camName].DepthMap.get();

    float minDepth = 1000;
    float sumDepth = 0;
    int count = 0;

    for (size_t r = 0; r < depthMap->rows; ++r)
    {
        for (size_t c = 0; c < depthMap->cols; ++c)
        {
            float depth = depthMap->at<float>(r, c);

            if (depth < 10 || depth > 1000)
            {
                continue;
            }

            if (minDepth > depth)
            {
                minDepth = depth;
            }

            sumDepth += depth;
            count++;
        }
    }

    float meanDepth = 1000;

    if (count > 500)
    {
        meanDepth = sumDepth / count;
    }

    msg << "count: " << count << " minDepth: " << minDepth << " meanDepth: " << meanDepth;
    if (count < 500)
    {
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
    }
    else
    {
        WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
    }

    distance = meanDepth;
    return distance;
}

bool Engine::TwoScanGapCheck()
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    // find setting
    TwoScanGapCheckSettings gapCheckSettings;
    if (!GetTwoScanGapCheckSettings(_carType, _scanIdx, gapCheckSettings))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetTwoScanGapCheckSettings Return false");
        return false;
    }

    // find shift
    std::string robotName;
    Pose7D baseShift, compareShift;

    if (!GetAlinerBaseRobot(gapCheckSettings.BaseScanIndex, robotName))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetAlinerBaseRobot Return false");
        return false;
    }

    if (!GetShiftValue(gapCheckSettings.BaseScanIndex, robotName, true, baseShift))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetShiftValue Return false");
        return false;
    }

    if (!GetShiftValue(gapCheckSettings.CompareScanIndex, robotName, true, compareShift))
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, "GetShiftValue Return false");
        return false;
    }

    // check gap
    msg << "GapCheck BaseIdx: " << gapCheckSettings.BaseScanIndex << " CompareIdx: " << gapCheckSettings.CompareScanIndex << std::endl;
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    if (!GapCheck(baseShift, compareShift, gapCheckSettings.MaxTranslationX, gapCheckSettings.MaxTranslationY, gapCheckSettings.MaxTranslationZ,
                  gapCheckSettings.MaxRotationX, gapCheckSettings.MaxRotationY, gapCheckSettings.MaxRotationZ))
    {
        msg << "Two Scan Gap Check is NG";
        WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);
        return false;
    }

    msg << "Two Scan Gap Check is OK";
    WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);
    return true;
}

bool Engine::GapCheck(Pose7D baseShift, Pose7D compareShift,
                      float maxTranslationX, float maxTranslationY, float maxTranslationZ, float maxRotationX, float maxRotationY, float maxRotationZ)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    float diffRx = min(abs(baseShift.rx - compareShift.rx), 360 - abs(baseShift.rx - compareShift.rx));
    float diffRy = min(abs(baseShift.ry - compareShift.ry), 360 - abs(baseShift.ry - compareShift.ry));
    float diffRz = min(abs(baseShift.rz - compareShift.rz), 360 - abs(baseShift.rz - compareShift.rz));

    std::vector<PoseValidationItem> validations =
        {
            {"tx", baseShift.tx - compareShift.tx, maxTranslationX, true},
            {"ty", baseShift.ty - compareShift.ty, maxTranslationY, true},
            {"tz", baseShift.tz - compareShift.tz, maxTranslationZ, true},
            {"rx", diffRx, maxRotationX, false},
            {"ry", diffRy, maxRotationY, false},
            {"rz", diffRz, maxRotationZ, false}};

    // Debug Message
    for (const auto &[name, value, maxLimit, isTranslation] : validations)
    {
        msg << name << ": " << value << " ";
    }
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    bool isShiftInRange = true;

    for (const auto &[name, value, maxLimit, isTranslation] : validations)
    {
        bool isValid = isTranslation ? validateTShift(name, value, maxLimit) : validateRShift(name, value, maxLimit);

        if (!isValid)
        {
            isShiftInRange = false;
        }
    }

    return isShiftInRange;
}

bool Engine::OneScanGapCheck()
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;
    int alignIdx = _scanIdx;
    std::map<int, Pose7D> updatingPoses;

    // find setting
    OneScanGapCheckSettings gapCheckSettings;
    if (!GetOneScanGapCheckSettings(_carType, _scanIdx, gapCheckSettings))
    {
        return false;
    }

    if (!gapCheckSettings.Use)
    {
        msg << "OneScanGapCheck is not performed under these conditions.";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'OneScanGapCheck Failed' to SW Part.";
        WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);
        return false;
    }

    // Estimate
    Eigen::Matrix4d initialTransformation;

    if (_estimationTransformation.find(_scanIdx) == _estimationTransformation.end())
    {
        msg << _scanIdx << " not found in _estimationTransformation ";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
        initialTransformation = Eigen::Matrix4d::Identity();
    }
    else
    {
        initialTransformation = _estimationTransformation[_scanIdx];
    }

    std::vector<std::string> validatedCamList = GetValidatedCamList();

    //  Source
    PointCloudBundle point3DSourceAll;
    for (const auto &camName : validatedCamList)
    {
        ScanSettings scanSettings;
        if (!GetScanSettings(_carType, _scanIdx, camName, scanSettings))
        {
            return false;
        }

        if (scanSettings.Use)
        {
            Scan3DMapBundle image3DSource;
            if (!GetImage3DSource(_scanIdx, camName, image3DSource))
            {
                return false;
            }

            ReadyTransform(_scanIdx, alignIdx, camName, false);
            CalPointCloudBundle(image3DSource, _point3DSourceBuffer[_scanIdx][camName], false);

            // transform
            PointCloudBundle point3DSourceAlignBase;
            Eigen::Matrix4d TacSource = Eigen::Matrix4d::Identity();
            _transformSource->GetTAlignCam(gapCheckSettings.BaseRobot, camName, TacSource);

            TransformPointCloud(_point3DSourceBuffer[_scanIdx][camName], point3DSourceAlignBase, TacSource);

            // merge
            MergePointCloud(point3DSourceAll, point3DSourceAlignBase);
        }
    }

    // Align Count 만큼 정합 진행
    for (int partAlignIdx = 1; partAlignIdx <= gapCheckSettings.PartAlignCount; partAlignIdx++)
    {
        PointCloudBundle point3DRefAll;
        for (const auto &camName : validatedCamList)
        {
            ScanSettings scanSettings;
            if (!GetScanSettings(_carType, _scanIdx, camName, scanSettings))
            {
                return false;
            }

            if (scanSettings.Use)
            {
                if (!LoadKungfuData(camName, partAlignIdx))
                {
                    return false;
                }

                Scan3DMapBundle image3DRef;
                if (!GetImage3DRef(_scanIdx, camName, image3DRef))
                {
                    return false;
                }

                std::shared_ptr<cv::Mat> partRefMask;
                if (!GetPartRefMask(_scanIdx, camName, partAlignIdx, partRefMask))
                {
                    return false;
                }

                PointCloudBundle point3DRef;
                CalPointCloudBundlePartMask(image3DRef, *partRefMask, point3DRef, true);

                // transform
                PointCloudBundle point3DRefAlignBase;
                Eigen::Matrix4d TacRef = Eigen::Matrix4d::Identity();
                _transformRef->GetTAlignCam(gapCheckSettings.BaseRobot, camName, TacRef);

                TransformPointCloud(point3DRef, point3DRefAlignBase, TacRef);

                // merge
                MergePointCloud(point3DRefAll, point3DRefAlignBase);
            }
        }

        // Align
        AlignerSettings alignerSettings = OneScanGapCheckToAlign(gapCheckSettings);

        _estimator->SetSettings(alignerSettings);
        _estimator->SetReference(point3DRefAll);
        _estimator->SetSource(point3DSourceAll);

        bool estimateResult = false;
        // _point3DSourceBufferMasterView.clear();
        // _point3DSourceAlignedBuffer.clear();

        double gapCheckScore;
        _estimator->EstimateShiftPose(initialTransformation, _partEstimationTransformation[alignIdx][partAlignIdx], _robotSettingsBuffer[alignerSettings.BaseRobot].RobotMaker, updatingPoses[partAlignIdx], gapCheckScore);
    }

    std::vector<int> basePartAlignIndex = StringToIntVector(gapCheckSettings.BasePartAlignIndex);
    std::vector<int> comparePartAlignIndex = StringToIntVector(gapCheckSettings.ComparePartAlignIndex);
    std::vector<float> maxTranslationX = StringToFloatVector(gapCheckSettings.MaxTranslationX);
    std::vector<float> maxTranslationY = StringToFloatVector(gapCheckSettings.MaxTranslationY);
    std::vector<float> maxTranslationZ = StringToFloatVector(gapCheckSettings.MaxTranslationZ);
    std::vector<float> maxRotationX = StringToFloatVector(gapCheckSettings.MaxRotationX);
    std::vector<float> maxRotationY = StringToFloatVector(gapCheckSettings.MaxRotationY);
    std::vector<float> maxRotationZ = StringToFloatVector(gapCheckSettings.MaxRotationZ);

    for (int gapCheckIdx = 0; gapCheckIdx < gapCheckSettings.GapCheckCount; gapCheckIdx++)
    {
        Pose7D baseShift = updatingPoses[basePartAlignIndex[gapCheckIdx]];
        Pose7D compareShift = updatingPoses[comparePartAlignIndex[gapCheckIdx]];

        //// 각각에 대해서 비교 및 OK/NG 판단
        if (!GapCheck(baseShift, compareShift, maxTranslationX[gapCheckIdx], maxTranslationY[gapCheckIdx], maxTranslationZ[gapCheckIdx],
                      maxRotationX[gapCheckIdx], maxRotationY[gapCheckIdx], maxRotationZ[gapCheckIdx]))
        {
            msg << "One Scan Gap Check [" << gapCheckIdx + 1 << "] is NG";
            WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);
            return false;
        }

        msg << "One Scan Gap Check [" << gapCheckIdx + 1 << "] is OK";
        WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);
    }

    return true;
}

bool Engine::LoadKungfuData(std::string camName, int partAlignIdx)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    msg << "camName: " << camName << " partAlignIdx: " << partAlignIdx;
    msg << " Path: " << _engineSettings.MasterDataPath;
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    try
    {
        std::string refFilePath = cv::format("%s\\%s\\%s_%02d", _engineSettings.MasterDataPath, _carNames[_carType].c_str(), camName.c_str(), _scanIdx);
        std::string targetMaskPath = cv::format("%s_IMG_PartKungfu_%02d.png", refFilePath.c_str(), partAlignIdx);
        _partRefMask[_scanIdx][camName][partAlignIdx] = std::make_shared<cv::Mat>(cv::imread(targetMaskPath, cv::IMREAD_GRAYSCALE));

        if (_partRefMask[_scanIdx][camName][partAlignIdx]->empty())
        {
            msg << "Can Not Read Image Path: " << targetMaskPath;
            WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
        }
    }
    catch (const std::exception &e)
    {
        WriteFunctionFailedLog(LogType::ENG, __func__, e.what());
        return false;
    }

    WriteFunctionEndLog(LogType::ENG, __func__);
    return true;
}

bool Engine::ValidateShiftInRange(int alignIdx, AlignerSettings &alignerSettings, const Pose7D &pose)
{
    std::stringstream msg;

    std::vector<PoseValidationItem> validations =
        {
            {"tx", pose.tx, alignerSettings.MaxTranslationX, true},
            {"ty", pose.ty, alignerSettings.MaxTranslationY, true},
            {"tz", pose.tz, alignerSettings.MaxTranslationZ, true},
            {"rx", pose.rx, alignerSettings.MaxRotationX, false},
            {"ry", pose.ry, alignerSettings.MaxRotationY, false},
            {"rz", pose.rz, alignerSettings.MaxRotationZ, false}};

    bool isShiftInRange = true;

    for (const auto &[name, value, maxLimit, isTranslation] : validations)
    {
        bool isValid = isTranslation ? validateTShift(name, value, maxLimit) : validateRShift(name, value, maxLimit);

        if (!isValid)
        {
            isShiftInRange = false;
        }
    }

    if (!isShiftInRange)
    {
        msg << "alignIdx " << alignIdx << " shift is over limit";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
    }
    return isShiftInRange;
}

bool Engine::validateTShift(const std::string poseString, float distance, float threshold)
{
    std::stringstream msg;

    if (abs(distance) > threshold)
    {
        msg << "Translation shift " << poseString << " value=" << distance << " exceeded threshold " << threshold;
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
        return false;
    }
    return true;
}

bool Engine::validateRShift(const std::string poseString, float angle, float threshold)
{
    std::stringstream msg;

    while (angle > 180.0f)
        angle -= 360.0f;
    while (angle < -180.0f)
        angle += 360.0f;

    if (abs(angle) > threshold)
    {
        msg << "Rotation shift " + poseString + " angle=" << angle << " exceeded threshold " << threshold;
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
        return false;
    }
    return true;
}

bool Engine::validateAlignScore(float threshold)
{
    std::stringstream msg;

    if (_fitnessScore > threshold)
    {
        msg << "Align Score " << _fitnessScore << " exceeded the maxScoreThreshold " << threshold;
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
        return false;
    }
    return true;
}

//

#ifdef Debug3D
void Engine::CoPickToOpen3D(std::shared_ptr<std::vector<copick3d::PointNormal>> copickPointCloud, open3d::geometry::PointCloud &open3dPointCloud, Eigen::Vector3d color)
{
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

void Engine::VisualizePointCloud(const std::string windowName, std::shared_ptr<const open3d::geometry::PointCloud> cloud, bool watchOpposite)
{
    // declare visualier and create window
    open3d::visualization::Visualizer visualizer;
    if (!visualizer.CreateVisualizerWindow(windowName, 1024, 768))
    {
        std::cout << "window does not exist" << std::endl;
    };

    // add object
    visualizer.AddGeometry(cloud);

    // load visualization & cam option pointer
    open3d::visualization::RenderOption &renderOption = visualizer.GetRenderOption();
    open3d::visualization::ViewControl &viewControl = visualizer.GetViewControl();
    open3d::visualization::gl_util::GLVector3f lookatVector = viewControl.GetLookat();
    open3d::camera::PinholeCameraParameters &camParams = open3d::camera::PinholeCameraParameters();
    viewControl.ConvertToPinholeCameraParameters(camParams);

    // render option modify
    renderOption.point_size_ = 3;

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
    };

    visualizer.UpdateRender();
    visualizer.Run();
    visualizer.DestroyVisualizerWindow();
}
#endif
