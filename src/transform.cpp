#include "transform.h"

Transform::Transform(std::string name)
{
    _name = name;
}

Transform::~Transform()
{
}

void Transform::AddCamSettings(std::string camName, const CamSettings settings)
{
    WriteFunctionStartLog(LogType::TRS, __func__);
    _camSettingsBuffer[camName] = settings;
}

void Transform::AddRobotSettings(std::string robotName, const RobotSettings settings)
{
    WriteFunctionStartLog(LogType::TRS, __func__);
    _robotSettingsBuffer[robotName] = settings;
}

void Transform::ResetSettings()
{
    WriteFunctionStartLog(LogType::TRS, __func__);
    _camSettingsBuffer.clear();
    _robotSettingsBuffer.clear();
}

void Transform::ResetPoseData()
{
    _Ttc.clear();
    _Tbt.clear();
    _Tbi.clear();
}

void Transform::ResetAllData()
{
    ResetPoseData();
    _TBaseBaseMat.clear();
}

bool Transform::SetCamPose(std::string camName, const std::string caliFilePath, const Pose7D &pose)
{
    std::stringstream msg;

    WriteFunctionStartLog(LogType::TRS, __func__);

    if (!CheckFileExists(caliFilePath.c_str()))
    {
        msg << "caliFilePath: " << caliFilePath << " Invalid Calibration File Path";
        WriteLog(msg, LogType::TRS, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_camSettingsBuffer[camName].Handeye)
    {
        // HandEye
        std::string baseRobot = _camSettingsBuffer[camName].AttachedRobotName;
        msg << "caliFilePath: " << caliFilePath;
        WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);

        _Ttc[camName] = loadTransform<double>(caliFilePath);
        _Tbt[camName] = PoseToMatrix(baseRobot, pose);
        _Tbc[camName] = _Tbt[camName] * _Ttc[camName];
    }
    else
    {
        // BirdEye
        _Tbc[camName] = loadTransform<double>(caliFilePath);
    }

    _caliFilePath[camName] = caliFilePath;
    _camPose[camName] = pose;

    return true;
}

bool Transform::SetBaseTransform(std::string toRobotName, std::string fromRobotName, const std::string caliFilePath)
{
    std::stringstream msg;

    if (!CheckFileExists(caliFilePath.c_str()))
    {
        msg << "caliFilePath: " << caliFilePath << " Invalid BaseToBase Calibration File Path";
        WriteLog(msg, LogType::TRS, SeverityLevel::ERR, __func__);
        return false;
    }

    _TBaseBaseMat[toRobotName][fromRobotName] = loadTransform<double>(caliFilePath);
    _TBaseBaseMat[fromRobotName][toRobotName] = InverseTransform(_TBaseBaseMat[toRobotName][fromRobotName]);

    return true;
}

bool Transform::GetBaseTransform(std::string toRobotName, std::string fromRobotName, Eigen::Matrix4d &Tbb)
{
    std::stringstream msg;

    if (toRobotName == fromRobotName)
    {
        msg << "toRobotName and fromRobotName is Same : " << toRobotName;
        WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);
        Tbb = Eigen::Matrix4d::Identity();
        return true;
    }

    if (_TBaseBaseMat.find(toRobotName) == _TBaseBaseMat.end())
    {
        msg << "toRobotName: " << toRobotName << " not found in _TBaseBaseMat";
        WriteLog(msg, LogType::TRS, SeverityLevel::WARNING, __func__);
        return false;
    }

    if (_TBaseBaseMat[toRobotName].find(fromRobotName) == _TBaseBaseMat[toRobotName].end())
    {
        msg << "fromRobotName: " << fromRobotName << " not found in _TBaseBaseMat";
        WriteLog(msg, LogType::TRS, SeverityLevel::WARNING, __func__);
        return false;
    }

    Tbb = _TBaseBaseMat[toRobotName][fromRobotName];
    return true;
}

bool Transform::SetAlignPose(std::string robotName, const Pose7D &pose)
{
    _Tbi[robotName] = PoseToMatrix(robotName, pose);
    return true;
}

bool Transform::CalAlignCam(std::string aligneRobotName, std::string camName)
{
    std::stringstream msg;

    WriteFunctionStartLog(LogType::TRS, __func__);
    Eigen::Matrix4d TAlignCam = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d TIBa, TBaBc, TBcC;

    // AligneRobotTCP to AligneRobotBase
    if (_Tbi.find(aligneRobotName) != _Tbi.end())
    {
        Eigen::Matrix4d TBaI = _Tbi[aligneRobotName];
        TIBa = InverseTransform(TBaI);
    }
    else
    {
        msg << "aligneRobotName: " << aligneRobotName << " has not installpose info";
        WriteLog(msg, LogType::TRS, SeverityLevel::ERR, __func__);
        return false;
    }

    // Cam to RobotBase
    if (_Tbc.find(camName) != _Tbc.end())
    {
        std::string scanRobotName = _camSettingsBuffer[camName].AttachedRobotName;
        if (scanRobotName == aligneRobotName)
        {
            msg << camName << " to " << aligneRobotName;
            WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);

            TAlignCam = TIBa * _Tbc[camName];
            _Tic[aligneRobotName][camName] = TAlignCam;
            return true;
        }
        else
        {
            msg << camName << " scanRobotName " << scanRobotName << " aligneRobotName " << aligneRobotName;
            WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);

            for (auto outkey : _TBaseBaseMat)
            {
                for (auto inkey : _TBaseBaseMat[outkey.first])
                {
                    msg << camName << " _TBaseBaseMat outkey " << outkey.first << " inkey " << inkey.first;
                    WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);
                }
            }

            // AligneRobotBase to ScanRobotBase
            if (_TBaseBaseMat.find(scanRobotName) != _TBaseBaseMat.end() &&
                _TBaseBaseMat[scanRobotName].find(aligneRobotName) != _TBaseBaseMat[scanRobotName].end())
            {
                msg << camName << " to " << scanRobotName << " to " << aligneRobotName;
                WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);

                TBaBc = _TBaseBaseMat[aligneRobotName][scanRobotName];
                TBcC = _Tbc[camName];
                TAlignCam = TIBa * TBaBc * TBcC;
                _Tic[aligneRobotName][camName] = TAlignCam;
                return true;
            }

            msg << "scanRobotName: " << scanRobotName << ", aligneRobotName: " << aligneRobotName << " has not base to base cali info";
            WriteLog(msg, LogType::TRS, SeverityLevel::ERR, __func__);
        }
    }
    else
    {
        msg << "camName: " << camName << " has not scanpose info";
        WriteLog(msg, LogType::TRS, SeverityLevel::ERR, __func__);
        return false;
    }

    return false;
}

bool Transform::GetTAlignCam(std::string aligneRobotName, std::string camName, Eigen::Matrix4d &Tic)
{
    std::stringstream msg;

    if (!CalAlignCam(aligneRobotName, camName))
    {
        return false;
    }

    if (_Tic.find(aligneRobotName) != _Tic.end())
    {
        if (_Tic[aligneRobotName].find(camName) != _Tic[aligneRobotName].end())
        {
            Tic = _Tic[aligneRobotName][camName];
            return true;
        }
        else
        {
            msg << "camName: " << camName << "is not found";
            WriteLog(msg, LogType::TRS, SeverityLevel::ERR, __func__);
        }
    }
    else
    {
        msg << "aligneRobotName: " << aligneRobotName << "is not found";
        WriteLog(msg, LogType::TRS, SeverityLevel::ERR, __func__);
    }

    return false;
}

Eigen::Matrix4d Transform::PoseToMatrix(std::string robotName, const Pose7D &pose)
{
    Eigen::Matrix<double, 7, 1> pose_matrix;
    pose_matrix << pose.tx, pose.ty, pose.tz, pose.rx, pose.ry, pose.rz, pose.r7;
    return MakerSpecificNDPoseTo4x4Transform<double, 7>(pose_matrix, _robotSettingsBuffer[robotName].RobotMaker, _robotSettingsBuffer[robotName].IsRadian);
}

void Transform::ShowTransform()
{
    std::stringstream msg;

    for (auto keyCam : _camSettingsBuffer)
    {
        std::string camName = keyCam.first;
        if (_Tbc.find(camName) == _Tbc.end())
        {
            msg << _name << " camName: " << camName << " None Tbc";
            WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);
            continue;
        }

        if (keyCam.second.Handeye)
        {
            msg << _name << " camName: " << camName << " Ttc" << std::endl;
            msg << _Ttc[camName];
            WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);

            msg << _name << " camName: " << camName << " Tbt" << std::endl;
            msg << _Tbt[camName];
            WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);
        }

        msg << _name << " camName: " << camName << " Tbc" << std::endl;
        msg << _Tbc[camName];
        WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);
    }

    for (auto keyRobot : _robotSettingsBuffer)
    {
        std::string robotName = keyRobot.first;

        if (_Tbi.find(robotName) == _Tbi.end())
        {
            msg << _name << " robotName: " << robotName << " None Tbi";
            WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);
            continue;
        }

        msg << _name << " robotName: " << robotName << " Tbi" << std::endl;
        msg << _Tbi[robotName];
        WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);
    }

    // base to base; _TBaseBaseMat;
    for (auto keyToRobot : _TBaseBaseMat)
    {
        std::string toRobotName = keyToRobot.first;

        for (auto keyFromRobot : _TBaseBaseMat[toRobotName])
        {
            std::string fromRobotName = keyFromRobot.first;

            _TBaseBaseMat[toRobotName][fromRobotName];
            msg << _name << " fromRobotName: " << fromRobotName << " toRobotName: " << toRobotName << " Tbb" << std::endl;
            msg << _TBaseBaseMat[toRobotName][fromRobotName];
            WriteLog(msg, LogType::TRS, SeverityLevel::DEBUG, __func__);
        }
    }

    // _Tic
    // for (auto keyRobot : _robotSettingsBuffer)
    //{
    //    std::string robotName = keyRobot.first;
    //    for (auto keyCam : _camSettingsBuffer)
    //    {
    //        std::string camName = keyCam.first;
    //        if (CalAlignCam(robotName, camName))
    //        {
    //            msg << _name << " robotName: " << robotName << " camName: " << camName << " Tic" << std::endl;
    //            msg << _Tic[robotName][camName];
    //            WriteLog(msg, LogType:TRS, SeverityLevel::DEBUG, __func__);
    //        }
    //    }
    //}
}

bool Transform::GetCaliFilePath(std::string camName, std::string &caliFilePath)
{
    std::stringstream msg;

    if (_caliFilePath.find(camName) == _caliFilePath.end())
    {
        msg << "camName: " << camName << " not found in _caliFilePath";
        WriteLog(msg, LogType::TRS, SeverityLevel::WARNING, __func__);

        msg << "Requesting bug fix for 'GetCaliFilePath Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    caliFilePath = _caliFilePath[camName];
    return true;
}

bool Transform::GetCamPose(std::string camName, Pose7D &pose)
{
    std::stringstream msg;

    if (_camPose.find(camName) == _camPose.end())
    {
        msg << "camName: " << camName << " not found in _camPose";
        WriteLog(msg, LogType::TRS, SeverityLevel::WARNING, __func__);

        msg << "Requesting bug fix for 'GetCamPose Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    pose = _camPose[camName];
    return true;
}

bool Transform::GetTtc(std::string camName, Eigen::Matrix4d &Ttc)
{
    std::stringstream msg;

    if (_Ttc.find(camName) == _Ttc.end())
    {
        msg << "camName: " << camName << " not found in _Ttc";
        WriteLog(msg, LogType::TRS, SeverityLevel::WARNING, __func__);

        msg << "Requesting bug fix for 'GetTtc Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    Ttc = _Ttc[camName];
    return true;
}

bool Transform::GetTbt(std::string camName, Eigen::Matrix4d &Tbt)
{
    std::stringstream msg;

    if (_Tbt.find(camName) == _Tbt.end())
    {
        msg << "camName: " << camName << " not found in _Tbt";
        WriteLog(msg, LogType::TRS, SeverityLevel::WARNING, __func__);

        msg << "Requesting bug fix for 'GetTbt Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    Tbt = _Tbt[camName];
    return true;
}

bool Transform::GetTbc(std::string camName, Eigen::Matrix4d &Tbc)
{
    std::stringstream msg;

    if (_Tbc.find(camName) == _Tbc.end())
    {
        msg << "camName: " << camName << " not found in _Tbc";
        WriteLog(msg, LogType::TRS, SeverityLevel::WARNING, __func__);

        msg << "Requesting bug fix for 'GetTbc Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    Tbc = _Tbc[camName];
    return true;
}

bool Transform::GetTbi(std::string robotName, Eigen::Matrix4d &Tbi)
{
    std::stringstream msg;

    if (_Tbi.find(robotName) == _Tbi.end())
    {
        msg << "robotName: " << robotName << " not found in _Tbi";
        WriteLog(msg, LogType::TRS, SeverityLevel::WARNING, __func__);

        msg << "Requesting bug fix for 'GetTbi Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    Tbi = _Tbi[robotName];
    return true;
}
