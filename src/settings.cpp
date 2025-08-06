#include "settings.h"

std::ostream &operator<<(std::ostream &o, const EngineSettings &settings)
{
    o << "totalRobotCount: " << settings.TotalRobotCount << std::endl;
    o << "totalCamCount: " << settings.TotalCamCount << std::endl;
    o << "totalScanCount: " << settings.TotalScanCount << std::endl;
    o << "masterDataPath: " << settings.MasterDataPath << std::endl;

    return o;
}

std::ostream &operator<<(std::ostream &o, const RobotSettings &settings)
{
    o << "robotMaker: " << static_cast<int>(settings.RobotMaker) << std::endl;
    o << "isRadian: " << static_cast<int>(settings.IsRadian) << std::endl;

    return o;
}

std::ostream &operator<<(std::ostream &o, const CamSettings &settings)
{
    o << "serial: " << settings.Serial << std::endl;
    o << "handeye: " << settings.Handeye << std::endl;
    o << "attachedRobotName: " << settings.AttachedRobotName << std::endl;

    return o;
}

std::ostream &operator<<(std::ostream &o, const AlignerSettings &settings)
{
    o << "Use: " << settings.Use << std::endl;
    o << "MinDepth: " << settings.MinDepth << std::endl;
    o << "MaxDepth: " << settings.MaxDepth << std::endl;
    o << "BaseRobot: " << settings.BaseRobot << std::endl;
    o << "UseScanPoint: " << settings.UseScanPoint << std::endl;
    o << "OptPolicy: " << settings.OptPolicy << std::endl;
    o << "ReducedStageThreshold: " << settings.ReducedStageThreshold << std::endl;
    o << "FinerStageThreshold: " << settings.FinerStageThreshold << std::endl;
    o << "FinalStageThreshold: " << settings.FinalStageThreshold << std::endl;
    o << "ReducedMaxNumIterations: " << settings.ReducedMaxNumIterations << std::endl;
    o << "FinerMaxNumIterations: " << settings.FinerMaxNumIterations << std::endl;
    o << "FinalMaxNumIterations: " << settings.FinalMaxNumIterations << std::endl;
    o << "MaxTranslationX: " << settings.MaxTranslationX << std::endl;
    o << "MaxTranslationY: " << settings.MaxTranslationY << std::endl;
    o << "MaxTranslationZ: " << settings.MaxTranslationZ << std::endl;
    o << "MaxRotationX: " << settings.MaxRotationX << std::endl;
    o << "MaxRotationY: " << settings.MaxRotationY << std::endl;
    o << "MaxRotationZ: " << settings.MaxRotationZ << std::endl;
    o << "MaxScoreThreshold: " << settings.MaxScoreThreshold << std::endl;
    o << "UseOtherAlignResult: " << settings.UseOtherAlignResult << std::endl;
    o << "OtherAlignResultIndex: " << settings.OtherAlignResultIndex << std::endl;
    o << "SamplingRateSource: " << settings.SamplingRateSource << std::endl;
    o << "SamplingRateRef: " << settings.SamplingRateRef << std::endl;
    o << "isScanPoseShift: " << settings.isScanPoseShift << std::endl;
    o << "isIndividualAlign: " << settings.isIndividualAlign << std::endl;
    o << "VisualizationXAverage: " << settings.VisualizationXAverage << std::endl;
    o << "VisualizationYAverage: " << settings.VisualizationYAverage << std::endl;
    o << "VisualizationZAverage: " << settings.VisualizationZAverage << std::endl;
    o << "VisualizationZMin: " << settings.VisualizationZMin << std::endl;
    o << "VisualizationZMax: " << settings.VisualizationZMax << std::endl;
    o << "VisualizationZRotation: " << settings.VisualizationZRotation << std::endl;
    o << "CheckEndValue: " << settings.CheckEndValue << std::endl;

    return o;
}

std::ostream &operator<<(std::ostream &o, const CountSettings &settings)
{
    o << "Use: " << settings.Use << std::endl;
    o << "MinDepth: " << settings.MinDistance << std::endl;
    o << "MaxDepth: " << settings.MaxDistance << std::endl;
    o << "CheckEndValue: " << settings.CheckEndValue << std::endl;

    return o;
}

std::ostream &operator<<(std::ostream &o, const TwoScanGapCheckSettings &settings)
{
    o << "Use: " << settings.Use << std::endl;
    o << "BaseScanIndex: " << settings.BaseScanIndex << std::endl;
    o << "CompareScanIndex: " << settings.CompareScanIndex << std::endl;
    o << "MaxTranslationX: " << settings.MaxTranslationX << std::endl;
    o << "MaxTranslationY: " << settings.MaxTranslationY << std::endl;
    o << "MaxTranslationZ: " << settings.MaxTranslationZ << std::endl;
    o << "MaxRotationX: " << settings.MaxRotationX << std::endl;
    o << "MaxRotationY: " << settings.MaxRotationY << std::endl;
    o << "MaxRotationZ: " << settings.MaxRotationZ << std::endl;
    o << "CheckEndValue: " << settings.CheckEndValue << std::endl;

    return o;
}

std::ostream &operator<<(std::ostream &o, const OneScanGapCheckSettings &settings)
{
    o << "Use: " << settings.Use << std::endl;

    o << "MinDepth: " << settings.MinDepth << std::endl;
    o << "MaxDepth: " << settings.MaxDepth << std::endl;
    o << "BaseRobot: " << settings.BaseRobot << std::endl;
    o << "OptPolicy: " << settings.OptPolicy << std::endl;
    o << "ReducedStageThreshold: " << settings.ReducedStageThreshold << std::endl;
    o << "FinerStageThreshold: " << settings.FinerStageThreshold << std::endl;
    o << "FinalStageThreshold: " << settings.FinalStageThreshold << std::endl;
    o << "ReducedMaxNumIterations: " << settings.ReducedMaxNumIterations << std::endl;
    o << "FinerMaxNumIterations: " << settings.FinerMaxNumIterations << std::endl;
    o << "FinalMaxNumIterations: " << settings.FinalMaxNumIterations << std::endl;
    o << "SamplingRateRef: " << settings.SamplingRateRef << std::endl;
    o << "SamplingRateSource: " << settings.SamplingRateSource << std::endl;

    o << "PartAlignCount: " << settings.PartAlignCount << std::endl;
    o << "GapCheckCount: " << settings.GapCheckCount << std::endl;
    o << "BasePartAlignIndex: " << settings.BasePartAlignIndex << std::endl;
    o << "ComparePartAlignIndex: " << settings.ComparePartAlignIndex << std::endl;
    o << "MaxTranslationX: " << settings.MaxTranslationX << std::endl;
    o << "MaxTranslationY: " << settings.MaxTranslationY << std::endl;
    o << "MaxTranslationZ: " << settings.MaxTranslationZ << std::endl;
    o << "MaxRotationX: " << settings.MaxRotationX << std::endl;
    o << "MaxRotationY: " << settings.MaxRotationY << std::endl;
    o << "MaxRotationZ: " << settings.MaxRotationZ << std::endl;
    o << "CheckEndValue: " << settings.CheckEndValue << std::endl;

    return o;
}

std::map<std::string, RobotMaker> stringToRobotMaker = {
    {"YASKAWA", RobotMaker::YASKAWA},
    {"KAWASAKI", RobotMaker::KAWASAKI},
    {"FANUC", RobotMaker::FANUC},
    {"HYUNDAI", RobotMaker::HYUNDAI},
    {"CRS", RobotMaker::CRS},
    {"STAUBLI", RobotMaker::STAUBLI},
    {"MECADEMIC", RobotMaker::MECADEMIC},
    {"ABB", RobotMaker::ABB},
    {"ABB_RAPID", RobotMaker::ABB_RAPID},
    {"KUKA", RobotMaker::KUKA},
    {"NACHI", RobotMaker::NACHI},
    {"ADEPT", RobotMaker::ADEPT},
    {"COMAU", RobotMaker::COMAU},
    {"CATIA", RobotMaker::CATIA},
    {"SOLIDWORKS", RobotMaker::SOLIDWORKS},
    {"UR_RADIAN", RobotMaker::UR_RADIAN},
    {"UR_DEGREE", RobotMaker::UR_DEGREE}};

std::map<RobotMaker, std::string> robotMakerToString = {
    {RobotMaker::YASKAWA, "YASKAWA"},
    {RobotMaker::KAWASAKI, "KAWASAKI"},
    {RobotMaker::FANUC, "FANUC"},
    {RobotMaker::HYUNDAI, "HYUNDAI"},
    {RobotMaker::CRS, "CRS"},
    {RobotMaker::STAUBLI, "STAUBLI"},
    {RobotMaker::MECADEMIC, "MECADEMIC"},
    {RobotMaker::ABB, "ABB"},
    {RobotMaker::ABB_RAPID, "ABB_RAPID"},
    {RobotMaker::KUKA, "KUKA"},
    {RobotMaker::NACHI, "NACHI"},
    {RobotMaker::ADEPT, "ADEPT"},
    {RobotMaker::COMAU, "COMAU"},
    {RobotMaker::CATIA, "CATIA"},
    {RobotMaker::SOLIDWORKS, "SOLIDWORKS"},
    {RobotMaker::UR_RADIAN, "UR_RADIAN"},
    {RobotMaker::UR_DEGREE, "UR_DEGREE"}};

RobotMaker getRobotMakerFromString(const std::string &str)
{
    auto it = stringToRobotMaker.find(str);
    if (it != stringToRobotMaker.end())
    {
        return it->second;
    }

    return RobotMaker::HYUNDAI;
}
