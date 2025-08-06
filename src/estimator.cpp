#include "estimator.h"

Estimator::Estimator()
{
    _isReferenceSet = false;
    _isSourceSet = false;

    _alignedCloudReduced.clear();
    _alignedCloudFiner.clear();
    _alignedCloud.clear();

    _copick3DAligner.setUseNaiveApproach(false);
}

Estimator::~Estimator()
{
}

bool Estimator::EstimateShiftPose(Eigen::Matrix4d initialTransform, Eigen::Matrix4d &estimationTransformation, copick3d::RobotMaker robotMaker, Pose7D &pose, double &score)
{
    WriteFunctionStartLog(LogType::EST, __func__);
    std::stringstream msg;
    estimationTransformation = initialTransform;
    bool isEstimateSucceed = true;
    if (!CheckData())
    {
        msg << "Data is not set.";
        WriteLog(msg, LogType::EST, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'EstimateShiftPose Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    std::vector<double> optPolicyReduced, optPolicyFiner, optPolicyFinal;
    if (!SplitOptPolicy(optPolicyReduced, optPolicyFiner, optPolicyFinal))
    {
        msg << "Opt Policy is empty.";
        WriteLog(msg, LogType::EST, SeverityLevel::ERR, __func__);

        msg << "OptPolicy value is invalid. Please check alignSetting manager. Default optPolicy : [10, 5, 2, 1]";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    };

    // Reduced
    if (optPolicyReduced.size() > 0)
    {
        isEstimateSucceed = EstimateShiftInStage(SamplingLevel::REDUCED, optPolicyReduced, estimationTransformation);
    }

    // Finer
    if (optPolicyFiner.size() > 0)
    {
        isEstimateSucceed = EstimateShiftInStage(SamplingLevel::FINER, optPolicyFiner, estimationTransformation);
    }

    // Final
    if (optPolicyFinal.size() > 0)
    {
        isEstimateSucceed = EstimateShiftInStage(SamplingLevel::FINAL, optPolicyFinal, estimationTransformation);
    }

    if (isEstimateSucceed)
    {
        score = _copick3DAligner.getFitnessScore();
    }

    _copick3DAligner.transformPointCloudWithNormals(_sourceCloud, _alignedCloud, estimationTransformation);

    Eigen::Matrix4d Tshift = InverseTransform(estimationTransformation);
    Eigen::Matrix3d rotationMatrix = Tshift.block(0, 0, 3, 3) * 1.0;
    RotationRepresentation representation = MakerToRotationRepresentation(robotMaker);
    Eigen::Vector3d rotationVector = RotationMatrixToRotationVector<double, false, false, false>(rotationMatrix, representation) * 180.0 / EIGEN_PI;

    pose.tx = Tshift(0, 3);
    pose.ty = Tshift(1, 3);
    pose.tz = Tshift(2, 3);
    pose.rx = rotationVector(0);
    pose.ry = rotationVector(1);
    pose.rz = rotationVector(2);

    msg << "Estimated shift value " << std::endl;
    msg << "Tx: " << Tshift(0, 3) << ", Ty: " << Tshift(1, 3) << ", Tz: " << Tshift(2, 3) << std::endl;
    msg << "Rx: " << rotationVector(0) << ", Ry: " << rotationVector(1) << ", Rz: " << rotationVector(2);
    WriteLog(msg, LogType::EST, SeverityLevel::INFO, __func__);

    return isEstimateSucceed;
}

bool Estimator::EstimateShiftInStage(SamplingLevel samplingLevel, std::vector<double> optPolicy, Eigen::Matrix4d &estimationTransformation)
{
    WriteFunctionStartLog(LogType::EST, __func__);
    std::stringstream msg;
    msg << __func__ << " SamplingLevel: " << (int)samplingLevel << " Called";
    WriteLog(msg, LogType::EST, SeverityLevel::DEBUG, __func__);

    int maxNumIterations;
    float translationScale;
    float translationOffset;

    std::vector<PointNormal> *sourceCloud = NULL;
    std::vector<PointNormal> *referenceCloud = NULL;
    std::vector<PointNormal> *alignedCloud = NULL;

    switch (samplingLevel)
    {
    case SamplingLevel::REDUCED:
        maxNumIterations = _settings.ReducedMaxNumIterations;
        // translationThreshold = (float)maxNumIterations * 0.1;
        translationScale = 0.1;
        translationOffset = 0;
        sourceCloud = &_sourceCloudReduced;
        referenceCloud = &_referenceCloudReduced;
        alignedCloud = &_alignedCloudReduced;
        break;
    case SamplingLevel::FINER:
        maxNumIterations = _settings.FinerMaxNumIterations;
        // translationThreshold = (float)maxNumIterations * 0.2;
        translationScale = 0.2;
        translationOffset = 0;
        sourceCloud = &_sourceCloudFiner;
        referenceCloud = &_referenceCloudFiner;
        alignedCloud = &_alignedCloudFiner;
        break;
    case SamplingLevel::FINAL:
        maxNumIterations = _settings.FinalMaxNumIterations;
        // translationThreshold = 0.1;
        translationScale = 0;
        translationOffset = 0.1;
        sourceCloud = &_sourceCloud;
        referenceCloud = &_referenceCloud;
        alignedCloud = &_alignedCloud;
        break;
    default:
        break;
    }

    if (maxNumIterations < 1)
    {
        maxNumIterations = 1;
    }

    Eigen::Matrix4d tempTransformation = estimationTransformation;
    for (size_t stage = 0; stage < optPolicy.size(); stage++)
    {
        double maxCorrespondenceDistance = optPolicy[stage];
        double translationThreshold = maxCorrespondenceDistance * translationScale + translationOffset; // a + b
        bool isConvergeSucceed = AlignPointCloud(*sourceCloud, *referenceCloud, *alignedCloud, tempTransformation, maxCorrespondenceDistance, maxNumIterations, translationThreshold);

        if (isConvergeSucceed)
        {
            estimationTransformation = tempTransformation;
        }
        else
        {
            if (samplingLevel == SamplingLevel::REDUCED)
            {
                double tempMaxCorrespondenceDistance = maxCorrespondenceDistance * 2.0;
                translationThreshold = tempMaxCorrespondenceDistance * 0.1;
                isConvergeSucceed = AlignPointCloud(*sourceCloud, *referenceCloud, *alignedCloud, tempTransformation, tempMaxCorrespondenceDistance, maxNumIterations, translationThreshold);

                if (isConvergeSucceed)
                {
                    estimationTransformation = tempTransformation;
                }
                else
                {
                    msg << "Converge Failed in " << _copick3DAligner.getIterations() << " iterations";
                    WriteLog(msg, LogType::EST, SeverityLevel::WARNING, __FUNCTION__);
                    alignedCloud->clear();
                    return false;
                }
            }
            else
            {
                msg << "Converge Failed in " << _copick3DAligner.getIterations() << " iterations";
                WriteLog(msg, LogType::EST, SeverityLevel::WARNING, __FUNCTION__);
                alignedCloud->clear();
                return false;
            }
        }
    }

    return true;
}

bool Estimator::AlignPointCloud(const std::vector<PointNormal> &sourcePointCloud, std::vector<PointNormal> &targetPointCloud, std::vector<PointNormal> &alignedPointCloud,
                                Eigen::Matrix4d &estimationTransformation, const float maxCorrespondenceDistance, const int maxNumIteration, const double translationThreshold)
{
    WriteFunctionStartLog(LogType::EST, __func__);
    std::stringstream msg;

    if (sourcePointCloud.empty())
    {
        msg << "Source Cloud is empty.";
        WriteLog(msg, LogType::EST, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'AlignPointCloud Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    if (targetPointCloud.empty())
    {
        msg << "Target Cloud is empty.";
        WriteLog(msg, LogType::EST, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'AlignPointCloud Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return false;
    }

    _copick3DAligner.setInputSource(sourcePointCloud);
    _copick3DAligner.setInputTarget(targetPointCloud);
    _copick3DAligner.setMaxCorrespondenceDistance(maxCorrespondenceDistance);
    _copick3DAligner.setMaxNumIterations(maxNumIteration);
    _copick3DAligner.setTranslationThreshold(translationThreshold);
    _copick3DAligner.align(alignedPointCloud, estimationTransformation);

    if (_copick3DAligner.hasConverged())
    {
        msg << "Converge Succeed in " << _copick3DAligner.getIterations() << " iterations";
        WriteLog(msg, LogType::EST, SeverityLevel::DEBUG, __FUNCTION__);

        double fitnessScore = _copick3DAligner.getFitnessScore();
        double numValidCorrespondences = _copick3DAligner.getNumValidCorrespondences();

        msg << "FitnessScore : " << fitnessScore;
        WriteLog(msg, LogType::EST, SeverityLevel::DEBUG, __FUNCTION__);
        msg << "NumValidCorrespondences : " << numValidCorrespondences;
        WriteLog(msg, LogType::EST, SeverityLevel::DEBUG, __FUNCTION__);

        if (numValidCorrespondences == 0)
        {
            msg << "numValidCorrespondences is zero";
            WriteLog(msg, LogType::EST, SeverityLevel::DEBUG, __FUNCTION__);
            return false;
        }

        estimationTransformation = _copick3DAligner.getFinalTransformation();
        msg << "Estimation Transformation " << std::endl;
        msg << estimationTransformation;
        WriteLog(msg, LogType::EST, SeverityLevel::DEBUG, __FUNCTION__);

        return true;
    }
    else
    {
        msg << "Converge Failed in " << _copick3DAligner.getIterations() << " iterations";
        WriteLog(msg, LogType::EST, SeverityLevel::DEBUG, __FUNCTION__);

        return false;
    }
}

void Estimator::TransformPointCloud(const std::vector<PointNormal> &sourcePointCloud, std::vector<PointNormal> &transformedPointCloud, const Eigen::Matrix4d &transformMatrix)
{
    std::stringstream msg;

    if (sourcePointCloud.empty())
    {
        msg << "Source Cloud is empty.";
        WriteLog(msg, LogType::EST, SeverityLevel::ERR, __func__);

        msg << "Requesting bug fix for 'TransformPointCloud Failed' to SW Part.";
        WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
        return;
    }

    transformedPointCloud.clear();
    transformedPointCloud.reserve(sourcePointCloud.size());

    _copick3DAligner.transformPointCloudWithNormals(sourcePointCloud, transformedPointCloud, transformMatrix);
}

void Estimator::SetSettings(const AlignerSettings &settings)
{
    WriteFunctionStartLog(LogType::EST, __func__);
    _settings = settings;
}

void Estimator::SetReference(PointCloudBundle refPointCloudBundle)
{
    WriteFunctionStartLog(LogType::EST, __func__);
    _referenceCloud = *refPointCloudBundle.PointCloud;
    _referenceCloudFiner = *refPointCloudBundle.PointCloudFiner;
    _referenceCloudReduced = *refPointCloudBundle.PointCloudReduced;
    // _referenceFeature3D = *refPointCloudBundle.Feature3D;
    _isReferenceSet = true;
}

void Estimator::ResetReferenceDatas()
{
    WriteFunctionStartLog(LogType::EST, __func__);
    _isReferenceSet = false;
    _referenceCloudReduced.clear();
    _referenceCloudFiner.clear();
    _referenceCloud.clear();
    // _referenceFeature3D.clear();

    _alignedCloudReduced.clear();
    _alignedCloudFiner.clear();
    _alignedCloud.clear();
    // _alignedFeature3D.clear();
}

void Estimator::SetSource(PointCloudBundle sourcePointCloudBundle)
{
    WriteFunctionStartLog(LogType::EST, __func__);
    _sourceCloud = *sourcePointCloudBundle.PointCloud;
    _sourceCloudFiner = *sourcePointCloudBundle.PointCloudFiner;
    _sourceCloudReduced = *sourcePointCloudBundle.PointCloudReduced;
    // _sourceFeature3D = *sourcePointCloudBundle.Feature3D;
    _isSourceSet = true;
}

void Estimator::ResetSourceDatas()
{
    WriteFunctionStartLog(LogType::EST, __func__);
    _isSourceSet = false;
    _sourceCloudReduced.clear();
    _sourceCloudFiner.clear();
    _sourceCloud.clear();
    // _sourceFeature3D.clear();

    _alignedCloudReduced.clear();
    _alignedCloudFiner.clear();
    _alignedCloud.clear();
    // _alignedFeature3D.clear();
}

bool Estimator::IsReferenceSet() const
{
    return _isReferenceSet;
}

bool Estimator::IsSourceSet() const
{
    return _isSourceSet;
}

bool Estimator::GetAlignedCloud(std::vector<PointNormal> *&alignedCloud)
{
    WriteFunctionStartLog(LogType::EST, __func__);
    std::stringstream msg;

    if (_alignedCloud.size() > 0)
    {
        alignedCloud = &_alignedCloud;
        std::cout << "alignedCloud = &_alignedCloud;" << std::endl;
    }
    else if (_alignedCloudFiner.size() > 0)
    {
        alignedCloud = &_alignedCloudFiner;
        std::cout << "alignedCloud = &_alignedCloudFiner;" << std::endl;
    }
    else if (_alignedCloudReduced.size() > 0)
    {
        alignedCloud = &_alignedCloudReduced;
        std::cout << "alignedCloud = &_alignedCloudReduced;" << std::endl;
    }
    // else if (_alignedFeature3D.size() > 0)
    //{
    //     alignedCloud = &_alignedFeature3D;
    //     std::cout << "alignedCloud = &_alignedFeature3D;" << std::endl;
    // }
    else
    {
        alignedCloud = &_alignedCloud;
        std::cout << "all zero size" << std::endl;
        return false;
    }

    return true;
}

double Estimator::GetFitnessScore()
{
    return 1e12;
}

bool Estimator::CheckData()
{
    WriteFunctionStartLog(LogType::EST, __func__);
    std::stringstream msg;

    if (!IsReferenceSet())
    {
        msg << "Reference Data is not set.";
        WriteLog(msg, LogType::EST, SeverityLevel::ERR, __func__);
        return false;
    }

    if (!IsSourceSet())
    {
        msg << "Source Data is not set.";
        WriteLog(msg, LogType::EST, SeverityLevel::ERR, __func__);
        return false;
    }

    if (_referenceCloudReduced.size() == 0)
    {
        msg << "Reference PointCloud Reduced Size: 0";
        WriteLog(msg, LogType::EST, SeverityLevel::WARNING, __func__);
        return false;
    }

    if (_referenceCloudFiner.size() == 0)
    {
        msg << "Reference PointCloud Finer Size: 0";
        WriteLog(msg, LogType::EST, SeverityLevel::WARNING, __func__);
        return false;
    }

    if (_referenceCloud.size() == 0)
    {
        msg << "Reference PointCloud Size: 0";
        WriteLog(msg, LogType::EST, SeverityLevel::WARNING, __func__);
        return false;
    }

    if (_sourceCloudReduced.size() == 0)
    {
        msg << "Source PointCloud Reduced Size: 0";
        WriteLog(msg, LogType::EST, SeverityLevel::WARNING, __func__);
        return false;
    }

    if (_sourceCloudFiner.size() == 0)
    {
        msg << "Source PointCloud Finer Size: 0";
        WriteLog(msg, LogType::EST, SeverityLevel::WARNING, __func__);
        return false;
    }

    if (_sourceCloud.size() == 0)
    {
        msg << "Source PointCloud Size: 0";
        WriteLog(msg, LogType::EST, SeverityLevel::WARNING, __func__);
        return false;
    }

    return true;
}

bool Estimator::SplitOptPolicy(std::vector<double> &optPolicyReduced, std::vector<double> &optPolicyFiner, std::vector<double> &optPolicy)
{
    std::vector<std::string> optPolicyString = copick3d::split(_settings.OptPolicy, ' ');
    std::vector<double> optPolicyAll;

    for (size_t i = 0; i < optPolicyString.size(); i++)
    {
        optPolicyAll.push_back(std::stod(optPolicyString[i]));
    }

    if (optPolicyAll.empty())
    {
        return false;
    }

    for (auto p : optPolicyAll)
    {
        if (p >= _settings.ReducedStageThreshold)
        {
            optPolicyReduced.push_back(p);
        }
        else if (p >= _settings.FinerStageThreshold)
        {
            optPolicyFiner.push_back(p);
        }
        else
        {
            optPolicy.push_back(p);
        }
    }
    return true;
}
