#ifndef GUI_UTILS_HPP
#define GUI_UTILS_HPP

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include "copick3d_api.hpp"

#include <cstdio>
#include <iostream>

#include "core.h"

namespace copick3d
{

struct MaskData
{
    MaskData(const cv::Mat &depth_in, const cv::Mat &texture_in = cv::Mat());

    cv::Mat depth;
    cv::Mat depth_8u;
    cv::Mat texture;
    cv::Mat vis;

    cv::Mat updating_mask;
    cv::Mat mask_final;

    std::vector<cv::Mat> buffer;
    cv::Point2d last_cursor_pose;

    std::string title_add;
    std::string title_remove;

    bool clicked;
    bool showing_depth;
    bool isKungfuExist;
    int buffer_size;
    int buffer_current_index;
    float connectivity_depth_threshold;
};

static struct OmmMaskData : public MaskData
{
    OmmMaskData(const cv::Mat& depth_in, const cv::Mat& texture_in)
        : MaskData(depth_in, texture_in) 
    {
    }
    std::vector<copick3d::Point> points;
    std::vector<copick3d::Point> points_masked;
};

struct RoiData
{
    RoiData();

    RoiData(const cv::Point2d &center, const int width, const int height);

    bool empty() const;

    cv::Mat src;
    std::vector<cv::Point2d> points;
    cv::Point2d north;
    cv::Point2d east;
    cv::Point2d last_cursor_pose;

    std::string title;

    int selected_point_id;
    int close_point_id;
    int gap_type;

    bool should_quit;
    bool clicked;
};

struct RectData
{
    RectData();

    RectData(const cv::Point2d &top_left_corner, const int width, const int height);

    bool empty() const;

    std::vector<cv::Point2d> points;
    cv::Point2d last_cursor_pose;

    int selected_point_id;
    int close_point_id;
    bool clicked;
};



struct KungfuData
{
    KungfuData();
    KungfuData(const cv::Mat &src);

    enum class Mode
    {
        Including = 0,
        Excluding = 1
    };

    bool empty() const;
    KungfuData& operator=(const KungfuData &in);

    std::string title;
    cv::Mat src;
    cv::Mat mask;
    std::vector<cv::Point2f> selection_vertices;
    std::vector<cv::Point2f> ignoring_vertices;
    std::vector<std::pair<cv::Mat, cv::Mat> > buffer;

    bool should_quit;
    int connectivity_threshold;
    int buffer_current_index;
    int visualization_scale_factor;

    Mode mode;
};

void ShowRemainPart(MaskData &mask_data);

void PartSelectorMouseCallback(int event, int x, int y, int f, void *user_data);

void PartRemoverMouseCallback(int event, int x, int y, int f, void *user_data);

bool RemoveUnstablePart(MaskData &mask_data);

cv::Point2d Intersection(cv::Point2d o1, cv::Point2d o2, cv::Point2d p1, cv::Point2d p2);

void DrawRoi(const RoiData &roi_data, const int roi_id, cv::Mat &canvas);

void DrawAndShowRoi(const RoiData &roi_data);

void UpdateDirections(RoiData &roi_data);

void RoiMouseCallback(int event, int x, int y, int f, void *user_data);

cv::Mat CropRoi(const cv::Mat &src, const RoiData &roi_data, const int &flag);

void GetRoi(RoiData &roi_data);

void KungfuSelectorMouseCallback(int event, int x, int y, int f, void *user_data);

cv::Mat RenderKungfu(KungfuData &template_data);
void DrawKungfu(KungfuData &template_data);

void SelectGlassEdge(KungfuData &template_data);

cv::Mat GetFinalKungfu(const KungfuData &template_data, const int interpolation_flag, const bool return_color = false);

std::vector<cv::Point2f> RotateCenterPoint(const cv::Size &src_size,
                                           const std::vector<cv::Point2f> &points,
                                           double angle,
                                           bool fit_size);

cv::Mat RotateCenter(const cv::Mat &src,
                     double angle,
                     bool fit_size = false,
                     int interpolation_flag = cv::INTER_NEAREST,
                     bool do_exact_filtering = true,
                     bool fill_empty_part = true,
                     uchar fill_value = 255);

void OrganizeVertices(RoiData &roi_data);

std::string matTypeToString(const cv::Mat& m);
}

#endif