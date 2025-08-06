#include "engine.h"

// OMM
bool Engine::Fill2DImageBuffer(cv::Mat mat, int channel, unsigned char *buffer, int width, int height)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    cv::Mat converted;
    size_t dataSize;
    std::stringstream msg;

    if (mat.empty())
    {
        return false;
    }

    msg << "Requested image data type : " << matTypeToString(mat);
    WriteLog(msg.str(), LogType::ENG, SeverityLevel::DEBUG, __func__);

    if (channel == 1)
    {
        if (mat.channels() != 1)
        {
            msg << "Input mat channels " << mat.channels() << " differ with " << channel;
            WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
            return false;
        }
        else
        {
            // 8UC1 - depthMap
            converted = mat;
            dataSize = static_cast<size_t>(width) * (height) * 1;
        }
    }
    else if (channel == 4)
    {
        // 8UC4 - BGRA
        if (mat.channels() == 3)
        {
            cv::cvtColor(mat, converted, cv::COLOR_BGR2BGRA);
        }
        else if (mat.channels() == 4)
        {
            converted = mat;
        }
        else
        {
            msg << "Input mat channels " << mat.channels() << " differ with " << channel;
            WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
            return false;
        }
        dataSize = static_cast<size_t>(width) * (height) * 4;
    }

    memcpy(buffer, converted.data, dataSize);
    msg << "Fill2DImageBuffer channel  " << mat.channels() << " DONE";
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
    WriteFunctionEndLog(LogType::ENG, __func__);
    return true;
}

bool Engine::LoadScanViewData(std::string scanDataPath, std::string dataIdx)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    std::string texture_filepath = cv::format("%s/%s_IMG_Texture_8Bit.png", scanDataPath.c_str(), dataIdx.c_str());
    cv::Mat texture = cv::imread(texture_filepath, -1);

    if (texture.empty())
    {
        msg << "texture is empty" << std::endl;
        msg << "path : " << texture_filepath << std::endl;
        msg << "scan data path : " << scanDataPath << " camera_id : " << dataIdx;
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    // kungfu loading
    std::string kungfu_filepath = cv::format("%s/%s_IMG_Kungfu.png", scanDataPath.c_str(), dataIdx.c_str());
    cv::Mat kungfu = cv::imread(kungfu_filepath, -1);

    if (kungfu.empty())
    {
        msg << "kungfu is empty" << std::endl;
        msg << "path : " << kungfu_filepath;
        WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
    }
    else
    {
        msg << "kungfu succesfully loaded ";
        msg << "path : " << kungfu_filepath;
        WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
    }

    std::string point_x_filepath = cv::format("%s/%s_IMG_PointCloud_X.tif", scanDataPath.c_str(), dataIdx.c_str());
    std::string point_y_filepath = cv::format("%s/%s_IMG_PointCloud_Y.tif", scanDataPath.c_str(), dataIdx.c_str());
    std::string point_z_filepath = cv::format("%s/%s_IMG_PointCloud_Z.tif", scanDataPath.c_str(), dataIdx.c_str());

    cv::Mat point_x = cv::imread(point_x_filepath, -1);
    cv::Mat point_y = cv::imread(point_y_filepath, -1);
    cv::Mat point_z = cv::imread(point_z_filepath, -1);

    cv::Mat depthmap(point_x.size(), CV_32FC1);
    depthmap.setTo(0);

    std::vector<copick3d::Point> points;
    std::vector<copick3d::Point> points_masked;

    for (int r = 0; r < point_x.rows; ++r)
    {
        for (int c = 0; c < point_x.cols; ++c)
        {
            const float &x = point_x.at<float>(r, c);
            const float &y = point_y.at<float>(r, c);
            const float &z = point_z.at<float>(r, c);

            float depth = sqrtf(x * x + y * y + z * z);
            depthmap.at<float>(r, c) = depth;

            cv::Vec3b color = texture.at<cv::Vec3b>(r, c);

            copick3d::Point pt;
            pt.x = x;
            pt.y = y;
            pt.z = z;
            pt.r = color[2];
            pt.g = color[1];
            pt.b = color[0];

            points.push_back(pt);

            if (!kungfu.empty())
            {
                if (!kungfu.at<uchar>(r, c))
                {
                    continue;
                }
                points_masked.push_back(pt);
            }
        }
    }

    // apply to engine member
    _maskData = std::make_unique<OmmMaskData>(depthmap, texture);
    _maskData->points = points;
    _maskData->points_masked = points_masked;

    if (!kungfu.empty())
    {
        _maskData->mask_final = kungfu;
        _maskData->isKungfuExist = true;
    }

    msg << "data loading is done";
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
    WriteFunctionEndLog(LogType::ENG, __func__);
    return true;
}

bool Engine::Render2DData(bool isKungfuData, bool isApplyMask, bool isDepthMap, int channel, unsigned char *buffer, int width, int height)
{
    WriteFunctionStartLog(LogType::ENG, __func__);
    std::stringstream msg;

    // validate mask When required render needs masked data
    if (isKungfuData || isApplyMask)
    {
        if (!ValidateMaskStatus())
        {
            return false;
        }
    }

    if (isKungfuData)
    {
        if (!RenderKungfu(channel, buffer, width, height))
        {
            return false;
        }
    }
    else
    {
        if (isDepthMap)
        {
            if (!Render2DDepthMap(isApplyMask, channel, buffer, width, height))
            {
                msg << "Render2dDepthMap failed";
                WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
                return false;
            };
        }
        else
        {
            if (!Render2DTexture(isApplyMask, channel, buffer, width, height))
            {
                msg << "Render2dTexture failed";
                WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
                return false;
            };
        }
    }
    WriteFunctionEndLog(LogType::ENG, __func__);
    return true;
}

bool Engine::Render2DTexture(bool isApplyMask, int channel, unsigned char *buffer, int width, int height)
{
    cv::Mat texture_render;
    cv::Mat kungfu = _maskData->mask_final;
    cv::Mat texture = _maskData->texture;

    // render
    if (isApplyMask && !kungfu.empty())
    {
        texture.copyTo(texture_render, kungfu);
    }
    else
    {
        texture_render = texture;
    }

    if (!Fill2DImageBuffer(texture_render, channel, buffer, width, height))
    {
        return false;
    };
    return true;
}

bool Engine::Render2DDepthMap(bool isApplyMask, int channel, unsigned char *buffer, int width, int height)
{
    cv::Mat depthmap_8u_render;
    cv::Mat kungfu = _maskData->mask_final;
    cv::Mat depthmap_8u = _maskData->depth_8u;

    // render
    if (isApplyMask && !kungfu.empty())
    {
        depthmap_8u.copyTo(depthmap_8u_render, kungfu);
    }
    else
    {
        depthmap_8u_render = depthmap_8u;
    }

    if (!Fill2DImageBuffer(depthmap_8u_render, channel, buffer, width, height))
    {
        return false;
    };
    return true;
}

bool Engine::RenderKungfu(int channel, unsigned char *buffer, int width, int height)
{
    std::stringstream msg;
    cv::Mat kungfu = _maskData->mask_final;

    if (kungfu.empty())
    {
        msg << "kungfu is empty, RenderKungfu failed";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
        return false;
    }
    Fill2DImageBuffer(kungfu, channel, buffer, width, height);
    return true;
}

bool Engine::RenderPointCloud(bool isApplyMask, float *outPositions, float *outColors, int width, int height)
{
    std::stringstream msg;
    if (isApplyMask)
    {
        if (!ValidateMaskStatus())
        {
            return false;
        }
    }

    int cols = _maskData->depth.cols;
    int rows = _maskData->depth.rows;

    const auto &pts = (isApplyMask && !_maskData->points_masked.empty())
                          ? _maskData->points_masked
                          : _maskData->points;

    size_t count = pts.size();
    msg << cv::format("RenderPointCloud: ptCount=%zu, image=%dx%d", count, cols, rows);
    WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);

    //   - outPositions: [ X,Y,Z, X,Y,Z, ... ] (3 floats per point)
    //   - outColors:    [ R,G,B,A, R,G,B,A, ... ] (4 floats per point)
    for (size_t i = 0; i < count; ++i)
    {
        float *pPos = outPositions + i * 3;
        float *pCol = outColors + i * 4;

        // position
        pPos[0] = pts[i].x;
        pPos[1] = pts[i].y;
        pPos[2] = pts[i].z;

        // color
        pCol[0] = pts[i].r / 255.0f;
        pCol[1] = pts[i].g / 255.0f;
        pCol[2] = pts[i].b / 255.0f;
        pCol[3] = 1.0f; // alpha
    }
    msg << "RenderPointCloud: buffers filled successfully";
    WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);
    return true;
}

bool Engine::ValidateMaskStatus()
{
    std::stringstream msg;
    if (!_maskData)
    {
        msg << "_maskData is null, cannot process kungfu data or apply mask";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
        return false;
    }

    if (_maskData->mask_final.empty())
    {
        msg << "_maskData->mask_final is empty, cannot process kungfu data or apply mask";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
        return false;
    }

    if (_maskData->mask_final.type() != CV_8UC1)
    {
        msg << "_maskData->mask_final is not 8UC1 type (current type: " << _maskData->mask_final.type() << "), cannot process kungfu data or apply mask";
        WriteLog(msg, LogType::ENG, SeverityLevel::WARNING, __func__);
        return false;
    }
    return true;
}

bool Engine::UpdateKungfuData(std::string scanDataPath, std::string dataIdx)
{
    std::stringstream msg;

    // kungfu loading
    std::string kungfu_filepath = cv::format("%s/%s_IMG_Kungfu.png", scanDataPath.c_str(), dataIdx.c_str());
    cv::Mat kungfu = cv::imread(kungfu_filepath, -1);

    if (kungfu.empty())
    {
        msg << "kungfu is empty" << std::endl;
        msg << "path : " << kungfu_filepath;
        WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
        return false;
    }
    else
    {
        msg << "kungfu succesfully loaded ";
        msg << "path : " << kungfu_filepath;
        WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
    }

    std::vector<copick3d::Point> points_masked;

    int pointsIdx = 0;
    for (int r = 0; r < kungfu.rows; ++r)
    {
        for (int c = 0; c < kungfu.cols; ++c)
        {
            copick3d::Point pt = _maskData->points[pointsIdx++];

            if (!kungfu.at<uchar>(r, c))
            {
                continue;
            }
            points_masked.push_back(pt);
        }
    }

    // apply to engine member
    _maskData->points_masked = points_masked;
    _maskData->mask_final = kungfu;
    _maskData->isKungfuExist = true;

    msg << "update kungfu is done";
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);
    return true;
}

bool Engine::SaveKungfu(std::string scanDataPath, std::string scanIdx, unsigned char *buffer, int width, int height)
{
    std::stringstream msg;

    if (!buffer || width <= 0 || height <= 0)
    {
        msg << "SaveKungfu: invalid buffer or dimensions";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    int w = width;
    int h = height;
    // size_t expectedSize = static_cast<size_t>(w) * h;

    msg << "SaveKungfu: creating Mat " << w << "x" << h;
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    cv::Mat kungfu(h, w, CV_8UC1, buffer);
    _maskData->mask_final = kungfu.clone();

    std::string filename = scanDataPath;
    if (!filename.empty() && filename.back() != '/' && filename.back() != '\\')
    {
        filename += '/';
    }
    filename += scanIdx + "_IMG_Kungfu.png";

    msg << "SaveKungfu: writing to " << filename;
    WriteLog(msg, LogType::ENG, SeverityLevel::DEBUG, __func__);

    if (!cv::imwrite(filename, kungfu))
    {
        msg << "SaveKungfu: failed to write image";
        WriteLog(msg, LogType::ENG, SeverityLevel::ERR, __func__);
        return false;
    }

    msg << "SaveKungfu: saved successfully";
    WriteLog(msg, LogType::ENG, SeverityLevel::INFO, __func__);
    return true;
}
