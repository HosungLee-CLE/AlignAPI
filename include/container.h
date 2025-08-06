#pragma once
#ifndef CONTAINER_H
#define CONTAINER_H

#include "core.h"

struct Scan3DMapBundle
{
    Scan3DMapBundle()
    {
        PointMap = std::make_shared<cv::Mat>();
        NormalMap = std::make_shared<cv::Mat>();
        DepthMap = std::make_shared<cv::Mat>();
        TextureMap = std::make_shared<cv::Mat>();
        RefMap = std::make_shared<cv::Mat>();
        Time = "";
    }

    Scan3DMapBundle(const Scan3DMapBundle &scan3DMapBundle)
    {
        PointMap = scan3DMapBundle.PointMap;
        NormalMap = scan3DMapBundle.NormalMap;
        DepthMap = scan3DMapBundle.DepthMap;
        TextureMap = scan3DMapBundle.TextureMap;
        RefMap = scan3DMapBundle.RefMap;
        Time = scan3DMapBundle.Time;
    }

    Scan3DMapBundle(std::shared_ptr<cv::Mat> pointMap, std::shared_ptr<cv::Mat> normalMap, std::shared_ptr<cv::Mat> depthMap,
                    std::shared_ptr<cv::Mat> textureMap, std::shared_ptr<cv::Mat> refMap, std::string time)
    {
        PointMap = pointMap;
        NormalMap = normalMap;
        DepthMap = depthMap;
        TextureMap = textureMap;
        RefMap = refMap;
        Time = time;
    }

    Scan3DMapBundle &operator=(const Scan3DMapBundle scan3DMapBundle)
    {
        PointMap = scan3DMapBundle.PointMap;
        NormalMap = scan3DMapBundle.NormalMap;
        DepthMap = scan3DMapBundle.DepthMap;
        TextureMap = scan3DMapBundle.TextureMap;
        RefMap = scan3DMapBundle.RefMap;
        Time = scan3DMapBundle.Time;
        return *this;
    }

    std::shared_ptr<cv::Mat> PointMap;
    std::shared_ptr<cv::Mat> NormalMap;
    std::shared_ptr<cv::Mat> DepthMap;
    std::shared_ptr<cv::Mat> TextureMap;
    std::shared_ptr<cv::Mat> RefMap; // kungfu
    std::string Time;                // YYYYMMDDHHMMSSmm
};

struct PointCloudBundle
{
    PointCloudBundle()
    {
        PointCloud = std::make_shared<std::vector<PointNormal>>();
        PointCloudFiner = std::make_shared<std::vector<PointNormal>>();
        PointCloudReduced = std::make_shared<std::vector<PointNormal>>();
        // Feature3D = NULL;
        Time = "";
    }

    PointCloudBundle(const PointCloudBundle &PointCloudBundle)
    {
        PointCloud = PointCloudBundle.PointCloud;
        PointCloudFiner = PointCloudBundle.PointCloudFiner;
        PointCloudReduced = PointCloudBundle.PointCloudReduced;
        // Feature3D = PointCloudBundle.Feature3D;
        Time = PointCloudBundle.Time;
    }

    PointCloudBundle(std::shared_ptr<std::vector<PointNormal>> pointCloud,
                     std::shared_ptr<std::vector<PointNormal>> pointCloudFiner,
                     std::shared_ptr<std::vector<PointNormal>> pointCloudReduced,
                     // Feature feature3D,
                     std::string time)
    {
        PointCloud = pointCloud;
        PointCloudFiner = pointCloudFiner;
        PointCloudReduced = pointCloudReduced;
        // Feature3D = feature3D;
        Time = time;
    }

    PointCloudBundle &operator=(const PointCloudBundle PointCloudBundle)
    {
        PointCloud = PointCloudBundle.PointCloud;
        PointCloudFiner = PointCloudBundle.PointCloudFiner;
        PointCloudReduced = PointCloudBundle.PointCloudReduced;
        // Feature3D = PointCloudBundle.Feature3D;
        Time = PointCloudBundle.Time;
        return *this;
    }

    std::shared_ptr<std::vector<PointNormal>> PointCloud;
    std::shared_ptr<std::vector<PointNormal>> PointCloudFiner;
    std::shared_ptr<std::vector<PointNormal>> PointCloudReduced;
    // Feature Feature3D;

    std::string Time; // YYYYMMDDHHMMSSmm
};

#endif