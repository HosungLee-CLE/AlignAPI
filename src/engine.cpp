#include "engine.h"

Engine::Engine()
{
    std::stringstream msg;

    _estimator = new Estimator;
    //_transformRef = new Transform("Ref");
    //_transformSource = new Transform("Source");
}

Engine::~Engine()
{
}

bool Engine::CheckPointCloudParameter(copick3d::PointNormalColor *inputPointCloud, int inputLength, copick3d::PointNormalColor *&outputPointCloud, int &outputLength)
{
    std::stringstream msg;

    // Input
    msg << "input PointCloud ";
    msg << "size: " << inputLength << std::endl;
    WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);

    for (int i = 0; i < inputLength; i++)
    {
        inputPointCloud[i];
        // std::cout << "i" << std::endl;
    }

    msg << "index 0 ";
    msg << " x: " << inputPointCloud[0].x;
    msg << " y: " << inputPointCloud[0].y;
    msg << " z: " << inputPointCloud[0].z;
    msg << " nx: " << inputPointCloud[0].nx;
    msg << " ny: " << inputPointCloud[0].ny;
    msg << " nz: " << inputPointCloud[0].nz;
    msg << " r: " << inputPointCloud[0].r;
    msg << " g: " << inputPointCloud[0].g;
    msg << " b: " << inputPointCloud[0].b;
    WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);

    msg << "index " << inputLength - 1 << " ";
    msg << " x: " << inputPointCloud[inputLength - 1].x;
    msg << " y: " << inputPointCloud[inputLength - 1].y;
    msg << " z: " << inputPointCloud[inputLength - 1].z;
    msg << " nx: " << inputPointCloud[inputLength - 1].nx;
    msg << " ny: " << inputPointCloud[inputLength - 1].ny;
    msg << " nz: " << inputPointCloud[inputLength - 1].nz;
    msg << " r: " << inputPointCloud[inputLength - 1].r;
    msg << " g: " << inputPointCloud[inputLength - 1].g;
    msg << " b: " << inputPointCloud[inputLength - 1].b;
    WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);

    // Output
    outputLength = inputLength;
    outputPointCloud = (copick3d::PointNormalColor *)::malloc(sizeof(copick3d::PointNormalColor) * (outputLength)); // 할당...
    msg << "output PointCloud ";
    msg << "size: " << outputLength << std::endl;
    WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);

    outputPointCloud[0].x = inputPointCloud[0].x + 1;
    outputPointCloud[0].y = inputPointCloud[0].y + 1;
    outputPointCloud[0].z = inputPointCloud[0].z + 1;
    outputPointCloud[0].nx = inputPointCloud[0].nx + 1;
    outputPointCloud[0].ny = inputPointCloud[0].ny + 1;
    outputPointCloud[0].nz = inputPointCloud[0].nz + 1;
    outputPointCloud[0].r = inputPointCloud[0].r + 1;
    outputPointCloud[0].g = inputPointCloud[0].g + 1;
    outputPointCloud[0].b = inputPointCloud[0].b + 1;

    outputPointCloud[outputLength - 1].x = inputPointCloud[outputLength - 1].x + 1;
    outputPointCloud[outputLength - 1].y = inputPointCloud[outputLength - 1].y + 1;
    outputPointCloud[outputLength - 1].z = inputPointCloud[outputLength - 1].z + 1;
    outputPointCloud[outputLength - 1].nx = inputPointCloud[outputLength - 1].nx + 1;
    outputPointCloud[outputLength - 1].ny = inputPointCloud[outputLength - 1].ny + 1;
    outputPointCloud[outputLength - 1].nz = inputPointCloud[outputLength - 1].nz + 1;
    outputPointCloud[outputLength - 1].r = inputPointCloud[outputLength - 1].r + 1;
    outputPointCloud[outputLength - 1].g = inputPointCloud[outputLength - 1].g + 1;
    outputPointCloud[outputLength - 1].b = inputPointCloud[outputLength - 1].b + 1;

    msg << "output 0 ";
    msg << " x: " << outputPointCloud[0].x;
    msg << " y: " << outputPointCloud[0].y;
    msg << " z: " << outputPointCloud[0].z;
    msg << " nx: " << outputPointCloud[0].nx;
    msg << " ny: " << outputPointCloud[0].ny;
    msg << " nz: " << outputPointCloud[0].nz;
    msg << " r: " << outputPointCloud[0].r;
    msg << " g: " << outputPointCloud[0].g;
    msg << " b: " << outputPointCloud[0].b;
    WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);

    msg << "output " << outputLength - 1 << " ";
    msg << " x: " << outputPointCloud[outputLength - 1].x;
    msg << " y: " << outputPointCloud[outputLength - 1].y;
    msg << " z: " << outputPointCloud[outputLength - 1].z;
    msg << " nx: " << outputPointCloud[outputLength - 1].nx;
    msg << " ny: " << outputPointCloud[outputLength - 1].ny;
    msg << " nz: " << outputPointCloud[outputLength - 1].nz;
    msg << " r: " << outputPointCloud[outputLength - 1].r;
    msg << " g: " << outputPointCloud[outputLength - 1].g;
    msg << " b: " << outputPointCloud[outputLength - 1].b;
    WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);

    return true;
}

bool Engine::TransformPointCloud(copick3d::PointNormalColor *inputPointCloud, int inputLength, copick3d::PointNormalColor *&outputPointCloud, int &outputLength, TransformMatrix transformMatrix)
{
    // Output
    outputLength = inputLength;
    outputPointCloud = (copick3d::PointNormalColor *)::malloc(sizeof(copick3d::PointNormalColor) * (outputLength));

    std::vector<copick3d::PointNormal> inputVector;
    std::vector<copick3d::PointNormal> outputVector;

    copick3d::PointNormal pointNormal;
    copick3d::PointNormalColor pointNormalColor;

    for (int i = 0; i < inputLength; i++)
    {
        pointNormal.x = inputPointCloud[i].x;
        pointNormal.y = inputPointCloud[i].y;
        pointNormal.z = inputPointCloud[i].z;
        pointNormal.nx = inputPointCloud[i].nx;
        pointNormal.ny = inputPointCloud[i].ny;
        pointNormal.nz = inputPointCloud[i].nz;
        inputVector.push_back(pointNormal);
    }
    Eigen::Matrix4d transformMatrixForEigen = TransformMatrixToEigen(transformMatrix);

    _copick3DAligner.transformPointCloudWithNormals(inputVector, outputVector, transformMatrixForEigen);

    for (int i = 0; i < outputLength; i++)
    {
        pointNormalColor.x = outputVector[i].x;
        pointNormalColor.y = outputVector[i].y;
        pointNormalColor.z = outputVector[i].z;
        pointNormalColor.nx = outputVector[i].nx;
        pointNormalColor.ny = outputVector[i].ny;
        pointNormalColor.nz = outputVector[i].nz;
        pointNormalColor.r = inputPointCloud[i].r;
        pointNormalColor.g = inputPointCloud[i].g;
        pointNormalColor.b = inputPointCloud[i].b;

        outputPointCloud[i] = pointNormalColor;
    }

    return true;
}

bool Engine::MergePointCloud(copick3d::PointNormalColor **dataPtrList, int *dataLengthList, int listLength, copick3d::PointNormalColor *&outputPointCloud, int &outputLength)
{
    // Output
    outputLength = 0;
    for (int listIdx = 0; listIdx < listLength; listIdx++)
    {
        outputLength += dataLengthList[listIdx];
    }
    outputPointCloud = (copick3d::PointNormalColor *)::malloc(sizeof(copick3d::PointNormalColor) * (outputLength));

    int outputIdx = 0;
    for (int listIdx = 0; listIdx < listLength; listIdx++)
    {
        int dataLength = dataLengthList[listIdx];
        for (int dataIdx = 0; dataIdx < dataLength; dataIdx++)
        {
            outputPointCloud[outputIdx++] = dataPtrList[listIdx][dataIdx];
        }
    }

    return true;
}

bool Engine::FilterPointCloud(copick3d::PointNormalColor *input, int inputLength, copick3d::PointNormalColor *&output, int &outputLength,
                              unsigned char *validMaskBuffer, int validMaskWidth, int validMaskHeight,
                              unsigned char *fillterMaskBuffer, int fillterMaskWidth, int fillterMaskHeight, int minDepth, int maxDepth, int samplingStep)
{
    std::stringstream msg;

    if (validMaskWidth != fillterMaskWidth || validMaskHeight != fillterMaskHeight)
    {
        msg << "Mask Size Mismatch Expected: "
            << fillterMaskWidth << "x" << fillterMaskHeight
            << ", Got: " << validMaskWidth << "x" << validMaskHeight;
        WriteLog(msg, LogType::API, SeverityLevel::WARNING, __func__);
        return false;
    }

    std::cout << "=================" << std::endl;
    msg << "inputLength: " << inputLength << std::endl;
    msg << "minDepth: " << minDepth << std::endl;
    msg << "maxDepth: " << maxDepth << std::endl;
    msg << "samplingStep: " << samplingStep << std::endl;
    std::cout << msg.str() << std::endl;
    std::cout << "=================" << std::endl;
    // WriteLog(msg, LogType::API, SeverityLevel::DEBUG, __func__);

    copick3d::PointNormalColor *allocatedBuffer = (copick3d::PointNormalColor *)::malloc(sizeof(copick3d::PointNormalColor) * (inputLength));
    int bufferIdx = 0;
    int inputPointIdx = 0;
    int outputPointIdx = 0;
    for (int row = 0; row < validMaskHeight; row++)
    {
        for (int col = 0; col < validMaskWidth; col++)
        {
            if (validMaskBuffer[bufferIdx++] == 0)
            {
                continue;
            }

            inputPointIdx++;

            if (fillterMaskBuffer[bufferIdx] == 0)
            {
                continue;
            }

            if (row % samplingStep != 0 || col % samplingStep != 0)
            {
                continue;
            }

            copick3d::PointNormalColor inputPoint = input[inputPointIdx - 1];
            float depth = sqrtf(inputPoint.x * inputPoint.x + inputPoint.y * inputPoint.y + inputPoint.z * inputPoint.z);

            if (depth < minDepth || depth > maxDepth)
            {
                continue;
            }

            allocatedBuffer[outputPointIdx++] = inputPoint;
        }
    }

    outputLength = outputPointIdx;
    output = (copick3d::PointNormalColor *)realloc(allocatedBuffer, sizeof(copick3d::PointNormalColor) * outputLength);
    return true;
}

bool Engine::EstimatePointCloudShift(copick3d::PointNormalColor *source, int sourceLength, copick3d::PointNormalColor *refer, int referLength,
                                     TransformMatrix initialTransform, TransformMatrix &Matrix4X4, double &score,
                                     std::string reducedOptPolicy, std::string finerOptPolicy, std::string finalOptPolicy,
                                     int reducedMaxNumIterations, int finerMaxNumIterations, int finalMaxNumIterations)
{
    std::stringstream msg;

    Eigen::Matrix4d estimationTransformation = TransformMatrixToEigen(initialTransform);
    bool isEstimateSucceed = true;

    // if (!CheckData())
    //{
    //     msg << "Data is not set.";
    //     WriteLog(msg, LogType::EST, SeverityLevel::ERR, __func__);
    //
    //     msg << "Requesting bug fix for 'EstimateShiftPose Failed' to SW Part.";
    //     WriteLog(msg, LogType::SOL, SeverityLevel::INFO, __func__);
    //     return false;
    // }

    std::vector<double> optPolicyReduced, optPolicyFiner, optPolicyFinal;

    SplitOptPolicy(reducedOptPolicy, optPolicyReduced);
    SplitOptPolicy(finerOptPolicy, optPolicyFiner);
    SplitOptPolicy(finalOptPolicy, optPolicyFinal);

    std::vector<PointNormal> sourcePointCloud;
    std::vector<PointNormal> targetPointCloud;

    PointNormal pointNormal;
    for (int i = 0; i < sourceLength; i++)
    {
        pointNormal.x = source[i].x;
        pointNormal.y = source[i].y;
        pointNormal.z = source[i].z;
        pointNormal.nx = source[i].nx;
        pointNormal.ny = source[i].ny;
        pointNormal.nz = source[i].nz;

        sourcePointCloud.push_back(pointNormal);
    }

    for (int i = 0; i < referLength; i++)
    {
        pointNormal.x = refer[i].x;
        pointNormal.y = refer[i].y;
        pointNormal.z = refer[i].z;
        pointNormal.nx = refer[i].nx;
        pointNormal.ny = refer[i].ny;
        pointNormal.nz = refer[i].nz;

        targetPointCloud.push_back(pointNormal);
    }

    std::vector<PointNormal> alignedPointCloud;

    _copick3DAligner.setInputSource(sourcePointCloud);
    _copick3DAligner.setInputTarget(targetPointCloud);

    // Reduced
    for (int i = 0; i < optPolicyReduced.size(); i++)
    {
        double maxCorrespondenceDistance = optPolicyReduced[i];
        double translationThreshold = maxCorrespondenceDistance * 0.1;

        _copick3DAligner.setMaxCorrespondenceDistance(maxCorrespondenceDistance);
        _copick3DAligner.setMaxNumIterations(reducedMaxNumIterations);
        _copick3DAligner.setTranslationThreshold(translationThreshold);
        _copick3DAligner.align(alignedPointCloud, estimationTransformation);

        //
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

            estimationTransformation = _copick3DAligner.getFinalTransformation();
            msg << "Estimation Transformation " << std::endl;
            msg << estimationTransformation;
            WriteLog(msg, LogType::EST, SeverityLevel::DEBUG, __FUNCTION__);
        }
        //
    }

    // Finer
    for (int i = 0; i < optPolicyFiner.size(); i++)
    {
        double maxCorrespondenceDistance = optPolicyFiner[i];
        double translationThreshold = maxCorrespondenceDistance * 0.2;

        _copick3DAligner.setMaxCorrespondenceDistance(maxCorrespondenceDistance);
        _copick3DAligner.setMaxNumIterations(finerMaxNumIterations);
        _copick3DAligner.setTranslationThreshold(translationThreshold);
        _copick3DAligner.align(alignedPointCloud, estimationTransformation);

        //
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

            estimationTransformation = _copick3DAligner.getFinalTransformation();
            msg << "Estimation Transformation " << std::endl;
            msg << estimationTransformation;
            WriteLog(msg, LogType::EST, SeverityLevel::DEBUG, __FUNCTION__);
        }
        //
    }

    // Final
    for (int i = 0; i < optPolicyFinal.size(); i++)
    {
        double maxCorrespondenceDistance = optPolicyFinal[i];
        double translationThreshold = 0.1;

        _copick3DAligner.setMaxCorrespondenceDistance(maxCorrespondenceDistance);
        _copick3DAligner.setMaxNumIterations(finalMaxNumIterations);
        _copick3DAligner.setTranslationThreshold(translationThreshold);
        _copick3DAligner.align(alignedPointCloud, estimationTransformation);
    }

    if (isEstimateSucceed)
    {
        score = _copick3DAligner.getFitnessScore();
    }

    // _copick3DAligner.transformPointCloudWithNormals(_sourceCloud, _alignedCloud, estimationTransformation);
    estimationTransformation = _copick3DAligner.getFinalTransformation();
    // Eigen::Matrix4d Tshift = InverseTransform(estimationTransformation);
    Matrix4X4 = EigenToTransformMatrix(estimationTransformation);

    return isEstimateSucceed;
}

bool Engine::FreeArray(copick3d::PointNormal *arr)
{
    ::free(arr);
    return true;
}