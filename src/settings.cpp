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

std::ostream &operator<<(std::ostream &o, const ScanSettings &settings)
{
    o << "Use: " << settings.Use << std::endl;
    o << "CalibFilePath: " << settings.CalibFilePath << std::endl;
    o << "OutputResolution: " << static_cast<int>(settings.OutputResolution) << std::endl;
    o << "SendNormalMap: " << settings.SendNormalMap << std::endl;
    o << "IsolationDistance: " << settings.IsolationDistance << std::endl;
    o << "IsolationMinNeighbors: " << settings.IsolationMinNeighbors << std::endl;
    o << "TextureExposureMultiplier: " << settings.TextureExposureMultiplier << std::endl;
    o << "TextureExposure1: " << settings.TextureExposure1 << std::endl;
    o << "TextureExposure2: " << settings.TextureExposure2 << std::endl;
    o << "TextureExposure3: " << settings.TextureExposure3 << std::endl;
    o << "TextureGain1: " << settings.TextureGain1 << std::endl;                           // Renamed from texture_gain
    o << "TextureGain2: " << settings.TextureGain2 << std::endl;                           // Added
    o << "TextureGain3: " << settings.TextureGain3 << std::endl;                           // Added
    o << "PatternExposureMultiplier: " << settings.PatternExposureMultiplier << std::endl; // Renamed from exposure_multiplier
    o << "PatternExposure1: " << settings.PatternExposure1 << std::endl;
    o << "PatternExposure2: " << settings.PatternExposure2 << std::endl;
    o << "PatternExposure3: " << settings.PatternExposure3 << std::endl;
    o << "PatternGain1: " << settings.PatternGain1 << std::endl;
    o << "PatternGain2: " << settings.PatternGain2 << std::endl;
    o << "PatternGain3: " << settings.PatternGain3 << std::endl;
    o << "DecodeThreshold1: " << settings.DecodeThreshold1 << std::endl;
    o << "DecodeThreshold2: " << settings.DecodeThreshold2 << std::endl;
    o << "DecodeThreshold3: " << settings.DecodeThreshold3 << std::endl;
    o << "NormalEstimationRadius: " << settings.NormalEstimationRadius << std::endl;
    o << "SurfaceSmoothness: " << static_cast<int>(settings.SurfaceSmoothness) << std::endl;
    o << "PatternStrategy: " << static_cast<int>(settings.PatternStrategy) << std::endl;
    o << "StructurePatternType: " << static_cast<int>(settings.StructurePatternType) << std::endl;
    o << "LedPower: " << settings.LedPower << std::endl;
    o << "TextureSource: " << static_cast<int>(settings.TextureSource) << std::endl;
    o << "PatternColor: " << static_cast<int>(settings.PatternColor) << std::endl;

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

std::map<std::string, copick3d::Property::OutputResolutionEnum> stringToOutputResolution = {
    {"W2448xH2048", copick3d::Property::OutputResolutionEnum::W2448xH2048},
    {"W1224xH1024", copick3d::Property::OutputResolutionEnum::W1224xH1024},
    {"W612xH512", copick3d::Property::OutputResolutionEnum::W612xH512}};

std::map<copick3d::Property::OutputResolutionEnum, std::string> outputResolutionToString = {
    {copick3d::Property::OutputResolutionEnum::W2448xH2048, "W2448xH2048"},
    {copick3d::Property::OutputResolutionEnum::W1224xH1024, "W1224xH1024"},
    {copick3d::Property::OutputResolutionEnum::W612xH512, "W612xH512"}};

std::map<std::string, copick3d::Property::SurfaceSmoothnessEnum> stringToSurfaceSmoothness = {
    {"Off", copick3d::Property::SurfaceSmoothnessEnum::OFF},
    {"Sharp", copick3d::Property::SurfaceSmoothnessEnum::SHARP},
    {"Normal", copick3d::Property::SurfaceSmoothnessEnum::NORMAL},
    {"Smooth", copick3d::Property::SurfaceSmoothnessEnum::SMOOTH}};

std::map<copick3d::Property::SurfaceSmoothnessEnum, std::string> surfaceSmoothnessToString = {
    {copick3d::Property::SurfaceSmoothnessEnum::OFF, "Off"},
    {copick3d::Property::SurfaceSmoothnessEnum::SHARP, "Sharp"},
    {copick3d::Property::SurfaceSmoothnessEnum::NORMAL, "Normal"},
    {copick3d::Property::SurfaceSmoothnessEnum::SMOOTH, "Smooth"}};

std::map<std::string, copick3d::Property::PatternStrategyEnum> stringToPatternStrategy = {
    {"Structure", copick3d::Property::PatternStrategyEnum::STRUCTURE},
    {"PhaseShift", copick3d::Property::PatternStrategyEnum::PHASE_SHIFT},
    {"PhaseShiftDouble", copick3d::Property::PatternStrategyEnum::PHASE_SHIFT_DOUBLE}};

std::map<copick3d::Property::PatternStrategyEnum, std::string> patternStrategyToString = {
    {copick3d::Property::PatternStrategyEnum::STRUCTURE, "Structure"},
    {copick3d::Property::PatternStrategyEnum::PHASE_SHIFT, "PhaseShift"},
    {copick3d::Property::PatternStrategyEnum::PHASE_SHIFT_DOUBLE, "PhaseShiftDouble"}};

std::map<std::string, copick3d::Property::StructurePatternTypeEnum> stringToStructurePatternType = {
    {"Normal", copick3d::Property::StructurePatternTypeEnum::NORMAL},
    {"NormalInverted", copick3d::Property::StructurePatternTypeEnum::NORMAL_INVERTED}};

std::map<copick3d::Property::StructurePatternTypeEnum, std::string> structurePatternTypeToString = {
    {copick3d::Property::StructurePatternTypeEnum::NORMAL, "Normal"},
    {copick3d::Property::StructurePatternTypeEnum::NORMAL_INVERTED, "NormalInverted"}};

std::map<std::string, copick3d::Property::TextureSourceEnum> stringToTextureSource = {
    {"Ambient", copick3d::Property::TextureSourceEnum::AMBIENT},
    {"Albedo", copick3d::Property::TextureSourceEnum::ALBEDO},
    {"Led", copick3d::Property::TextureSourceEnum::LED}};

std::map<copick3d::Property::TextureSourceEnum, std::string> textureSourceToString = {
    {copick3d::Property::TextureSourceEnum::AMBIENT, "Ambient"},
    {copick3d::Property::TextureSourceEnum::ALBEDO, "Albedo"},
    {copick3d::Property::TextureSourceEnum::LED, "Led"}};

std::map<std::string, copick3d::Property::PatternColorEnum> stringToPatternColor = {
    {"White", copick3d::Property::PatternColorEnum::WHITE},
    {"Red", copick3d::Property::PatternColorEnum::RED},
    {"Green", copick3d::Property::PatternColorEnum::GREEN},
    {"Blue", copick3d::Property::PatternColorEnum::BLUE}};

std::map<copick3d::Property::PatternColorEnum, std::string> patternColorToString = {
    {copick3d::Property::PatternColorEnum::WHITE, "White"},
    {copick3d::Property::PatternColorEnum::RED, "Red"},
    {copick3d::Property::PatternColorEnum::GREEN, "Green"},
    {copick3d::Property::PatternColorEnum::BLUE, "Blue"}};

RobotMaker getRobotMakerFromString(const std::string &str)
{
    auto it = stringToRobotMaker.find(str);
    if (it != stringToRobotMaker.end())
    {
        return it->second;
    }

    return RobotMaker::HYUNDAI;
}

std::string enumToString(RobotMaker robotMaker)
{
    auto it = robotMakerToString.find(robotMaker);
    if (it != robotMakerToString.end())
    {
        return it->second;
    }

    return "Unknown";
}

copick3d::Property::OutputResolutionEnum getOutputResolutionFromString(const std::string &str)
{
    auto it = stringToOutputResolution.find(str);
    if (it != stringToOutputResolution.end())
    {
        return it->second;
    }

    return copick3d::Property::OutputResolutionEnum::INVALID;
}

std::string enumToString(copick3d::Property::OutputResolutionEnum outputResolution)
{
    auto it = outputResolutionToString.find(outputResolution);
    if (it != outputResolutionToString.end())
    {
        return it->second;
    }

    return "Unknown";
}

copick3d::Property::SurfaceSmoothnessEnum getSurfaceSmoothnessFromString(const std::string &str)
{
    auto it = stringToSurfaceSmoothness.find(str);
    if (it != stringToSurfaceSmoothness.end())
    {
        return it->second;
    }
    return copick3d::Property::SurfaceSmoothnessEnum::INVALID;
}

std::string enumToString(copick3d::Property::SurfaceSmoothnessEnum surfaceSmoothness)
{
    auto it = surfaceSmoothnessToString.find(surfaceSmoothness);
    if (it != surfaceSmoothnessToString.end())
    {
        return it->second;
    }

    return "Unknown";
}

copick3d::Property::PatternStrategyEnum getPatternStrategyFromString(const std::string &str)
{
    auto it = stringToPatternStrategy.find(str);
    if (it != stringToPatternStrategy.end())
    {
        return it->second;
    }
    return copick3d::Property::PatternStrategyEnum::INVALID;
}

std::string enumToString(copick3d::Property::PatternStrategyEnum patternStrategy)
{
    auto it = patternStrategyToString.find(patternStrategy);
    if (it != patternStrategyToString.end())
    {
        return it->second;
    }

    return "Unknown";
}

copick3d::Property::StructurePatternTypeEnum getStructurePatternTypeFromString(const std::string &str)
{
    auto it = stringToStructurePatternType.find(str);
    if (it != stringToStructurePatternType.end())
    {
        return it->second;
    }
    return copick3d::Property::StructurePatternTypeEnum::INVALID;
}

std::string enumToString(copick3d::Property::StructurePatternTypeEnum structurePatternType)
{
    auto it = structurePatternTypeToString.find(structurePatternType);
    if (it != structurePatternTypeToString.end())
    {
        return it->second;
    }

    return "Unknown";
}

copick3d::Property::TextureSourceEnum getTextureSourceFromString(const std::string &str)
{
    auto it = stringToTextureSource.find(str);
    if (it != stringToTextureSource.end())
    {
        return it->second;
    }
    return copick3d::Property::TextureSourceEnum::INVALID;
}

std::string enumToString(copick3d::Property::TextureSourceEnum textureSource)
{
    auto it = textureSourceToString.find(textureSource);
    if (it != textureSourceToString.end())
    {
        return it->second;
    }

    return "Unknown";
}

copick3d::Property::PatternColorEnum getPatternColorFromString(const std::string &str)
{
    auto it = stringToPatternColor.find(str);
    if (it != stringToPatternColor.end())
    {
        return it->second;
    }
    return copick3d::Property::PatternColorEnum::INVALID;
}

std::string enumToString(copick3d::Property::PatternColorEnum patternColor)
{
    auto it = patternColorToString.find(patternColor);
    if (it != patternColorToString.end())
    {
        return it->second;
    }

    return "Unknown";
}