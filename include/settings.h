#ifndef SETTINGS_H_
#define SETTINGS_H_

#ifdef _WINDLL
#define DLLAPI extern "C" __declspec(dllexport)
#else
#define DLLAPI
#endif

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

#endif
