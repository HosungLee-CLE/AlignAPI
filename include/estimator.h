#ifndef ESTIMATOR_H
#define ESTIMATOR_H

#include <common_lib.h>
#include "settings.h"
#include "core.h"
#include "copick3d_aligner.hpp"
#include "container.h"

// enum
enum class SamplingLevel
{
    FINAL = 0,
    FINER = 1,
    REDUCED = 2
};

class Estimator
{
public:
    Estimator();
    ~Estimator();

    bool EstimateShiftPose(Eigen::Matrix4d initialTransform, Eigen::Matrix4d &estimationTransformation, copick3d::RobotMaker robotMaker, Pose7D &pose, double &score);

    void TransformPointCloud(const std::vector<PointNormal> &sourcePointCloud, std::vector<PointNormal> &transformedPointCloud, const Eigen::Matrix4d &transformMatrix);

    void SetSettings(const AlignerSettings &settings);

    void SetReference(PointCloudBundle refPointCloudBundle);
    void ResetReferenceDatas();
    void SetSource(PointCloudBundle sourcePointCloudBundle);
    void ResetSourceDatas();
    bool IsReferenceSet() const;
    bool IsSourceSet() const;

    bool GetAlignedCloud(std::vector<PointNormal> *&alignedCloud);
    double GetFitnessScore();

private:
    Aligner _copick3DAligner;
    AlignerSettings _settings;

    bool _isReferenceSet;
    bool _isSourceSet;

    // Reference Clouds
    std::vector<PointNormal> _referenceCloudReduced;
    std::vector<PointNormal> _referenceCloudFiner;
    std::vector<PointNormal> _referenceCloud;
    // Source Clouds
    std::vector<PointNormal> _sourceCloudReduced;
    std::vector<PointNormal> _sourceCloudFiner;
    std::vector<PointNormal> _sourceCloud;
    // Aligned
    std::vector<PointNormal> _alignedCloudReduced;
    std::vector<PointNormal> _alignedCloudFiner;
    std::vector<PointNormal> _alignedCloud;

    bool EstimateShiftInStage(SamplingLevel samplingLevel, std::vector<double> optPolicy, Eigen::Matrix4d &estimationTransformation);   // Tsource_master, Tsi
    bool AlignPointCloud(const std::vector<PointNormal> &sourcePointCloud, std::vector<PointNormal> &targetPointCloud, std::vector<PointNormal> &alignedPointCloud,
                         Eigen::Matrix4d &estimationTransformation, const float maxCorrespondenceDistance, const int maxNumIteration, const double translationThreshold);

    bool CheckData();
    bool SplitOptPolicy(std::vector<double> &optPolicyReduced, std::vector<double> &optPolicyFiner, std::vector<double> &optPolicy);
    // bool ComputeTransformUseCenter(const std::vector<PointNormal> &source_points, const std::vector<PointNormal> &target_points, Eigen::Matrix4d &transform);
    // bool ComputeTransformInitialGuess(const std::vector<PointNormal> &source_points, const std::vector<PointNormal> &target_points, Eigen::Matrix4d &transform);
};

#endif