#ifndef SETTINGS_H_
#define SETTINGS_H_

#ifdef _WINDLL
#define DLLAPI extern "C" __declspec(dllexport)
#else
#define DLLAPI
#endif

#include <copick3d_api.hpp>
#include "core.h"

struct EngineSettings
{
    EngineSettings() : TotalRobotCount(1),
                       TotalCamCount(1),
                       TotalScanCount(1),
                       MasterDataPath("")
    {
    }

    int TotalRobotCount;
    int TotalCamCount;
    int TotalScanCount;
    char MasterDataPath[256];

    int CheckEndValue;
};

std::ostream &operator<<(std::ostream &o, const EngineSettings &settings);

struct RobotSettings
{
    RobotSettings() : RobotMaker(RobotMaker::HYUNDAI),
                      IsRadian(true)
    {
    }

    RobotMaker RobotMaker;
    bool IsRadian;

    int CheckEndValue;
};

std::ostream &operator<<(std::ostream &o, const RobotSettings &settings);

struct CamSettings
{
    CamSettings() : Serial(""),
                    Handeye(true),
                    AttachedRobotName("None")
    {
    }

    char Serial[256];
    bool Handeye;
    char AttachedRobotName[256];

    int CheckEndValue;
};

std::ostream &operator<<(std::ostream &o, const CamSettings &settings);

struct ScanSettings
{
    ScanSettings() : Use(false),
                     CalibFilePath(""),
                     OutputResolution(copick3d::Property::OutputResolutionEnum::W1224xH1024),
                     IsolationDistance(1), IsolationMinNeighbors(10),
                     SendNormalMap(true), TextureExposureMultiplier(1), PatternExposureMultiplier(1),
                     TextureExposure1(5), TextureGain1(0),
                     TextureExposure2(10), TextureGain2(0),
                     TextureExposure3(16), TextureGain3(10),
                     PatternExposure1(5), PatternGain1(0), DecodeThreshold1(1),
                     PatternExposure2(16), PatternGain2(5), DecodeThreshold2(1),
                     PatternExposure3(16), PatternGain3(10), DecodeThreshold3(1),
                     NormalEstimationRadius(2), SurfaceSmoothness(copick3d::Property::SurfaceSmoothnessEnum::SHARP),
                     PatternStrategy(copick3d::Property::PatternStrategyEnum::PHASE_SHIFT_DOUBLE),
                     StructurePatternType(copick3d::Property::StructurePatternTypeEnum::NORMAL_INVERTED),
                     LedPower(1),
                     TextureSource(copick3d::Property::TextureSourceEnum::LED),
                     PatternColor(copick3d::Property::PatternColorEnum::WHITE)
    {
    }

    bool Use;
    char CalibFilePath[256];
    copick3d::Property::OutputResolutionEnum OutputResolution;
    bool SendNormalMap;
    float IsolationDistance;
    int IsolationMinNeighbors;
    int TextureExposureMultiplier;
    float TextureExposure1;
    float TextureExposure2;
    float TextureExposure3;
    float TextureGain1;            // Renamed from texture_gain
    float TextureGain2;            // Added
    float TextureGain3;            // Added
    int PatternExposureMultiplier; // Renamed from exposure_multiplier
    float PatternExposure1;
    float PatternExposure2;
    float PatternExposure3;
    float PatternGain1;
    float PatternGain2;
    float PatternGain3;
    int DecodeThreshold1;
    int DecodeThreshold2;
    int DecodeThreshold3;
    float NormalEstimationRadius;
    copick3d::Property::SurfaceSmoothnessEnum SurfaceSmoothness;
    copick3d::Property::PatternStrategyEnum PatternStrategy;
    copick3d::Property::StructurePatternTypeEnum StructurePatternType;
    float LedPower;
    copick3d::Property::TextureSourceEnum TextureSource;
    copick3d::Property::PatternColorEnum PatternColor;

    int CheckEndValue;
};

std::ostream &operator<<(std::ostream &o, const ScanSettings &settings);

struct AlignerSettings
{
    AlignerSettings() : Use(false),
                        MinDepth(300), MaxDepth(1000),
                        BaseRobot(""),
                        UseScanPoint("1"),
                        OptPolicy("10 2 1"),
                        ReducedStageThreshold(10.0f), FinerStageThreshold(1.0f), FinalStageThreshold(0.5f),
                        ReducedMaxNumIterations(10), FinerMaxNumIterations(10), FinalMaxNumIterations(5),
                        MaxTranslationX(30), MaxTranslationY(30), MaxTranslationZ(30),
                        MaxRotationX(3), MaxRotationY(3), MaxRotationZ(3), MaxScoreThreshold(100),
                        UseOtherAlignResult(false), OtherAlignResultIndex(1),
                        SamplingRateRef(1), SamplingRateSource(2),
                        isScanPoseShift(false),
                        isIndividualAlign(true),
                        VisualizationXAverage(0),
                        VisualizationYAverage(0),
                        VisualizationZAverage(1000),
                        VisualizationZMin(600),
                        VisualizationZMax(1500),
                        VisualizationZRotation(90),
                        CheckEndValue(0)
    {
    }

    bool Use;
    float MinDepth;
    float MaxDepth;
    char BaseRobot[256];
    char UseScanPoint[256];
    char OptPolicy[256];
    float ReducedStageThreshold;
    float FinerStageThreshold;
    float FinalStageThreshold;
    int ReducedMaxNumIterations;
    int FinerMaxNumIterations;
    int FinalMaxNumIterations;
    float MaxTranslationX;
    float MaxTranslationY;
    float MaxTranslationZ;
    float MaxRotationX;
    float MaxRotationY;
    float MaxRotationZ;
    float MaxScoreThreshold;

    bool UseOtherAlignResult;
    int OtherAlignResultIndex;

    // 다른곳으로 위치 변경 예정
    int SamplingRateRef;
    int SamplingRateSource;

    bool isScanPoseShift;
    bool isIndividualAlign;

    float VisualizationXAverage;
    float VisualizationYAverage;
    float VisualizationZAverage;
    float VisualizationZMin;
    float VisualizationZMax;
    float VisualizationZRotation;

    int CheckEndValue;
};

std::ostream &operator<<(std::ostream &o, const AlignerSettings &settings);

struct CountSettings
{
    CountSettings() : Use(false),
                      MinDistance(585),
                      MaxDistance(771)
    {
    }

    bool Use;
    int MinDistance;
    int MaxDistance;

    int CheckEndValue;
};

std::ostream &operator<<(std::ostream &o, const CountSettings &settings);

struct TwoScanGapCheckSettings
{
    TwoScanGapCheckSettings() : Use(false),
                                BaseScanIndex(0), CompareScanIndex(1),
                                MaxTranslationX(30), MaxTranslationY(30), MaxTranslationZ(30),
                                MaxRotationX(3), MaxRotationY(3), MaxRotationZ(3),
                                CheckEndValue(0)
    {
    }

    bool Use;
    int BaseScanIndex;
    int CompareScanIndex;
    float MaxTranslationX;
    float MaxTranslationY;
    float MaxTranslationZ;
    float MaxRotationX;
    float MaxRotationY;
    float MaxRotationZ;

    int CheckEndValue;
};

std::ostream &operator<<(std::ostream &o, const TwoScanGapCheckSettings &settings);

struct OneScanGapCheckSettings
{
    OneScanGapCheckSettings() : Use(false),
                                MinDepth(300), MaxDepth(1000),
                                BaseRobot(""),
                                OptPolicy("10 2 1 0.5"),
                                ReducedStageThreshold(10.0f), FinerStageThreshold(1.0f), FinalStageThreshold(0.5f),
                                ReducedMaxNumIterations(10), FinerMaxNumIterations(10), FinalMaxNumIterations(5),
                                SamplingRateRef(1), SamplingRateSource(2),
                                PartAlignCount(2),
                                GapCheckCount(1),
                                BasePartAlignIndex("1"), ComparePartAlignIndex("2"),
                                MaxTranslationX("30"), MaxTranslationY("30"), MaxTranslationZ("30"),
                                MaxRotationX("3"), MaxRotationY("3"), MaxRotationZ("3"),
                                CheckEndValue(0)
    {
    }

    bool Use;

    float MinDepth;
    float MaxDepth;
    char BaseRobot[256];
    char OptPolicy[256];
    float ReducedStageThreshold;
    float FinerStageThreshold;
    float FinalStageThreshold;
    int ReducedMaxNumIterations;
    int FinerMaxNumIterations;
    int FinalMaxNumIterations;

    int SamplingRateRef;
    int SamplingRateSource;

    int PartAlignCount;
    int GapCheckCount;
    char BasePartAlignIndex[256];
    char ComparePartAlignIndex[256];
    char MaxTranslationX[256];
    char MaxTranslationY[256];
    char MaxTranslationZ[256];
    char MaxRotationX[256];
    char MaxRotationY[256];
    char MaxRotationZ[256];

    int CheckEndValue;
};

std::ostream &operator<<(std::ostream &o, const OneScanGapCheckSettings &settings);

RobotMaker getRobotMakerFromString(const std::string &str);
std::string enumToString(RobotMaker robotMaker);

copick3d::Property::OutputResolutionEnum getOutputResolutionFromString(const std::string &str);
std::string enumToString(copick3d::Property::OutputResolutionEnum outputResolution);

copick3d::Property::SurfaceSmoothnessEnum getSurfaceSmoothnessFromString(const std::string &str);
std::string enumToString(copick3d::Property::SurfaceSmoothnessEnum surfaceSmoothness);

copick3d::Property::PatternStrategyEnum getPatternStrategyFromString(const std::string &str);
std::string enumToString(copick3d::Property::PatternStrategyEnum patternStrategy);

copick3d::Property::StructurePatternTypeEnum getStructurePatternTypeFromString(const std::string &str);
std::string enumToString(copick3d::Property::StructurePatternTypeEnum structurePatternType);

copick3d::Property::TextureSourceEnum getTextureSourceFromString(const std::string &str);
std::string enumToString(copick3d::Property::TextureSourceEnum textureSource);

copick3d::Property::PatternColorEnum getPatternColorFromString(const std::string &str);
std::string enumToString(copick3d::Property::PatternColorEnum patternColor);

#endif
