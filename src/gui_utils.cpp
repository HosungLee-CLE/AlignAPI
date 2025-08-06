#include "gui_utils.hpp"

namespace copick3d
{

    std::atomic_flag lock_data_access_roi = ATOMIC_FLAG_INIT;
    std::atomic_flag lock_data_access_kungfu = ATOMIC_FLAG_INIT;

    void OrganizeVertices(RoiData &roi_data)
    {
        UpdateDirections(roi_data);

        if (cv::norm(roi_data.north) < 2.0 || cv::norm(roi_data.east) < 2.0)
            return;

        while (lock_data_access_roi.test_and_set())
        {
        }

        int rotate_count = 0;

        while (!(roi_data.points[0].y < roi_data.points[3].y &&
                 roi_data.points[0].x < roi_data.points[1].x &&
                 roi_data.points[0].x < roi_data.points[2].x &&
                 roi_data.points[1].y < roi_data.points[2].y &&
                 cv::norm(roi_data.north) < cv::norm(roi_data.east)) &&
               rotate_count < 4)
        {

            cv::Point2d temp = roi_data.points[3];
            roi_data.points[3] = roi_data.points[2];
            roi_data.points[2] = roi_data.points[1];
            roi_data.points[1] = roi_data.points[0];
            roi_data.points[0] = temp;

            rotate_count++;
        }

        lock_data_access_roi.clear();

        UpdateDirections(roi_data);
    }

    std::vector<cv::Point2f> RotateCenterPoint(const cv::Size &src_size,
                                               const std::vector<cv::Point2f> &points,
                                               double angle,
                                               bool fit_size)
    {
        cv::Point2f center((src_size.width - 1) * 0.5f, (src_size.height - 1) * 0.5f);
        cv::Mat r = cv::getRotationMatrix2D(center, -angle, 1.0);
        if (fit_size)
        {
            cv::Rect2f bbox = cv::RotatedRect(cv::Point2f(), src_size, -angle).boundingRect2f();
            r.at<double>(0, 2) += bbox.width * 0.5 - src_size.width * 0.5;
            r.at<double>(1, 2) += bbox.height * 0.5 - src_size.height * 0.5;
        }

        std::vector<cv::Point2f> rotated_points(points.size());

        for (size_t i = 0; i < points.size(); ++i)
        {
            cv::Point2f pt = points[i];
            cv::Vec3d pt_vec(pt.x, pt.y, 1);
            cv::Mat pt_transformed = r * pt_vec;
            pt.x = (float)pt_transformed.at<double>(0, 0);
            pt.y = (float)pt_transformed.at<double>(1, 0);
            rotated_points[i] = pt;
        }

        return rotated_points;
    }

    cv::Mat RotateCenter(const cv::Mat &src,
                         double angle,
                         bool fit_size,
                         int interpolation_flag,
                         bool do_exact_filtering,
                         bool fill_empty_part,
                         uchar fill_value)
    {
        if (abs(angle) < 0.1)
        {
            return src.clone();
        }

        cv::Mat dst, dst_nearest, dst_filtered;

        cv::Point2f center((src.cols - 1) * 0.5f, (src.rows - 1) * 0.5f);
        cv::Mat r = cv::getRotationMatrix2D(center, -angle, 1.0);
        cv::Size dst_size = src.size();

        if (fit_size)
        {
            cv::Rect2f bbox = cv::RotatedRect(cv::Point2f(), src.size(), -angle).boundingRect2f();
            r.at<double>(0, 2) += bbox.width * 0.5 - src.cols * 0.5;
            r.at<double>(1, 2) += bbox.height * 0.5 - src.rows * 0.5;
            dst_size = bbox.size();
        }

        cv::warpAffine(src, dst, r, dst_size, interpolation_flag);

        if (do_exact_filtering)
        {
            if (interpolation_flag != cv::INTER_NEAREST)
            {
                cv::warpAffine(src, dst_nearest, r, dst_size, cv::INTER_NEAREST);

                cv::Mat mask;

                if (src.channels() == 3)
                    cv::cvtColor(dst_nearest, mask, cv::COLOR_BGR2GRAY);
                else if (src.channels() == 1)
                    mask = dst_nearest.clone();

                dst.copyTo(dst_filtered, mask);
            }

            if (fill_empty_part)
            {
                if (dst_filtered.channels() == 1)
                {
                    for (int r = 0; r < dst_filtered.rows; ++r)
                    {
                        uchar *dst_filtered_row = dst_filtered.ptr<uchar>(r);
                        for (int c = 0; c < dst_filtered.cols; ++c)
                        {
                            if (dst_filtered_row[c] == 0)
                                dst_filtered_row[c] = fill_value;
                        }
                    }
                }
                else if (dst_filtered.channels() == 3)
                {
                    for (int r = 0; r < dst_filtered.rows; ++r)
                    {
                        cv::Vec3b *dst_filtered_row = dst_filtered.ptr<cv::Vec3b>(r);
                        for (int c = 0; c < dst_filtered.cols; ++c)
                        {
                            if (dst_filtered_row[c] == cv::Vec3b(0, 0, 0))
                                dst_filtered_row[c] = cv::Vec3b(fill_value, fill_value, fill_value);
                        }
                    }
                }
            }

            dst = dst_filtered.clone();
        }

        return dst;
    }

    MaskData::MaskData(const cv::Mat &depth_in, const cv::Mat &texture_in)
    {
        clicked = false;
        last_cursor_pose = cv::Point2d(0, 0);
        buffer_size = 30;

        depth = depth_in.clone();

        if (!texture_in.empty())
            texture = texture_in.clone();

        double min_val, max_val;
        cv::minMaxLoc(depth, &min_val, &max_val);
        min_val = 300;
        cv::Mat depth_vis = (depth - min_val) / (max_val - min_val);

        depth_vis.convertTo(depth_8u, CV_8U, 255, 0);
        showing_depth = true;

        if (!texture_in.empty())
        {
            std::cout << "depth is empty, use texture" << std::endl;
            vis = texture_in.clone();
        }
        else
        {
            vis = depth_8u.clone();
        }

        buffer.push_back(cv::Mat::zeros(depth.size(), CV_8UC1));
        buffer_current_index = 0;
        connectivity_depth_threshold = 0.2f;

        title_add = "Original: select stable regions";
        title_remove = "Selected: remove unstable regions";
        isKungfuExist = false;
    }

    KungfuData::KungfuData()
    {
        should_quit = false;
        title = "Select glass edge pixels";
        connectivity_threshold = 5;
        cv::Mat zero_mask = cv::Mat::zeros(src.size(), CV_8UC1);
        buffer.push_back(std::pair<cv::Mat, cv::Mat>(zero_mask, zero_mask));
        buffer_current_index = 0;
        visualization_scale_factor = 4;
        selection_vertices.resize(4);
        ignoring_vertices.resize(4);
        mode = Mode::Including;
    }

    KungfuData::KungfuData(const cv::Mat &src_in) : src(src_in)
    {
        should_quit = false;
        title = "Select glass edge pixels";
        connectivity_threshold = 5;
        cv::Mat zero_mask = cv::Mat::zeros(src.size(), CV_8UC1);
        buffer.push_back(std::pair<cv::Mat, cv::Mat>(zero_mask, zero_mask));
        buffer_current_index = 0;
        visualization_scale_factor = 4;
        selection_vertices.resize(4);
        ignoring_vertices.resize(4);
        mode = Mode::Including;
    }

    KungfuData &KungfuData::operator=(const KungfuData &in)
    {
        if (this == &in)
            return *this;

        src = in.src.clone();

        should_quit = in.should_quit;
        title = in.title;
        connectivity_threshold = in.connectivity_threshold;
        buffer.clear();
        for (const auto &p : in.buffer)
        {
            buffer.push_back(std::pair<cv::Mat, cv::Mat>(p.first.clone(), p.second.clone()));
        }
        visualization_scale_factor = in.visualization_scale_factor;
        selection_vertices.clear();
        for (const auto &p : in.selection_vertices)
        {
            selection_vertices.push_back(p);
        }
        ignoring_vertices.clear();
        for (const auto &p : in.ignoring_vertices)
        {
            ignoring_vertices.push_back(p);
        }
        mode = in.mode;
        buffer_current_index = in.buffer_current_index;

        return *this;
    }

    bool KungfuData::empty() const
    {
        cv::RotatedRect rrect(selection_vertices[0], selection_vertices[1], selection_vertices[2]);
        return rrect.size.area() < 3 * src.cols;
    }

    void ShowRemainPart(MaskData &mask_data)
    {
        cv::Mat current_mask;

        if (mask_data.clicked)
        {
            current_mask = mask_data.updating_mask;
        }
        else
        {
            current_mask = mask_data.buffer[mask_data.buffer_current_index];
        }

        cv::Mat tmp_color;
        mask_data.vis.copyTo(tmp_color, current_mask);

        cv::putText(tmp_color, std::to_string(mask_data.connectivity_depth_threshold), cv::Point(5, 20),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 0.5, cv::LINE_AA);

        cv::Mat src_tmp_color = mask_data.vis.clone();
        cv::putText(src_tmp_color, std::to_string(mask_data.connectivity_depth_threshold), cv::Point(5, 20),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 0.5, cv::LINE_AA);

        cv::imshow(mask_data.title_add, src_tmp_color);
        cv::imshow(mask_data.title_remove, tmp_color);
    }

    void PartSelectorMouseCallback(int event, int x, int y, int f, void *user_data)
    {
        MaskData *mask_data = (MaskData *)user_data;
        cv::Point2d current_cursor_pose(x, y);
        cv::Point2d pose_diff = current_cursor_pose - mask_data->last_cursor_pose;
        mask_data->last_cursor_pose = current_cursor_pose;

        switch (event)
        {
        case cv::EVENT_MOUSEMOVE:
            if (mask_data->clicked)
            {
            }
            break;

        case cv::EVENT_LBUTTONDOWN:
        {
            cv::Mat src_prev = mask_data->depth.clone();
            cv::Mat src_tmp = mask_data->depth.clone();
            cv::floodFill(src_tmp,
                          current_cursor_pose,
                          cv::Scalar(0),
                          0,
                          cv::Scalar(mask_data->connectivity_depth_threshold),
                          cv::Scalar(mask_data->connectivity_depth_threshold));
            cv::Mat diff = (src_prev - src_tmp);

            cv::Mat new_adding_mask;
            diff.convertTo(new_adding_mask, CV_8UC1, 1, 0);
            if (cv::countNonZero(new_adding_mask) < 10)
            {
                std::cout << "No change" << std::endl;
                break;
            }
            cv::Mat &current_mask = mask_data->buffer[mask_data->buffer_current_index];
            cv::Mat update_mask = current_mask + new_adding_mask;
            mask_data->buffer.push_back(update_mask);
            mask_data->buffer_current_index = mask_data->buffer.size() - 1;
            break;
        }
        case cv::EVENT_LBUTTONUP:
            break;

        default:
            break;
        }

        ShowRemainPart(*mask_data);
    }

    void PartRemoverMouseCallback(int event, int x, int y, int f, void *user_data)
    {
        MaskData *mask_data = (MaskData *)user_data;
        cv::Point2d current_cursor_pose(x, y);
        cv::Point2d pose_diff = current_cursor_pose - mask_data->last_cursor_pose;
        mask_data->last_cursor_pose = current_cursor_pose;

        cv::Mat current_mask = mask_data->buffer[mask_data->buffer_current_index];
        cv::Mat processed;
        mask_data->depth.copyTo(processed, current_mask);

        switch (event)
        {

        case cv::EVENT_RBUTTONDOWN:
        {
            mask_data->clicked = true;

            mask_data->updating_mask = mask_data->buffer[mask_data->buffer_current_index].clone();
            cv::circle(mask_data->updating_mask, cv::Point(x, y), 3, 0, 6, cv::LineTypes::FILLED);

            break;
        }

        case cv::EVENT_RBUTTONUP:
        {
            mask_data->clicked = false;
            mask_data->buffer.push_back(mask_data->updating_mask);
            mask_data->buffer_current_index = mask_data->buffer.size() - 1;

            break;
        }

        case cv::EVENT_MOUSEMOVE:
            if (mask_data->clicked)
            {
                cv::circle(mask_data->updating_mask, cv::Point(x, y), 3, 0, 6, cv::LineTypes::FILLED);

                // cv::Mat new_mask = mask_data->buffer[mask_data->buffer_current_index].clone();
                // cv::circle(new_mask, cv::Point(x, y), 2, 0, 4, cv::LineTypes::FILLED);
                // mask_data->buffer.push_back(new_mask);
                // mask_data->buffer_current_index = mask_data->buffer.size() - 1;
            }
            break;

        case cv::EVENT_LBUTTONDOWN:
        {
            cv::Mat processed_prev = processed.clone();
            cv::floodFill(processed,
                          current_cursor_pose,
                          cv::Scalar(0),
                          0,
                          cv::Scalar(mask_data->connectivity_depth_threshold),
                          cv::Scalar(mask_data->connectivity_depth_threshold));

            cv::Mat diff = processed_prev - processed;

            cv::Mat new_removal_mask;
            diff.convertTo(new_removal_mask, CV_8UC1, 1, 0);
            if (cv::countNonZero(new_removal_mask) < 10)
            {
                // std::cout << "No change" << std::endl;
                break;
            }
            cv::Mat current_mask = mask_data->buffer[mask_data->buffer_current_index];
            cv::Mat update_mask = current_mask - new_removal_mask;
            mask_data->buffer.push_back(update_mask);
            mask_data->buffer_current_index = mask_data->buffer.size() - 1;
            break;
        }
        case cv::EVENT_LBUTTONUP:
            break;

        default:
            break;
        }

        ShowRemainPart(*mask_data);
    }

    bool RemoveUnstablePart(MaskData &mask_data)
    {
        if (mask_data.vis.empty())
        {
            std::cout << "Error: mask_data.vis is empty, cannot proceed with RemoveUnstablePart" << std::endl;
            return false;
        }

        cv::namedWindow(mask_data.title_add, cv::WINDOW_GUI_NORMAL);
        cv::setMouseCallback(mask_data.title_add, PartSelectorMouseCallback, &mask_data);
        cv::resizeWindow(mask_data.title_add, mask_data.vis.size().width * 0.7, mask_data.vis.size().height * 0.7);
        cv::moveWindow(mask_data.title_add, 100, 100);

        // cv::Mat tmp = mask_data.src.clone();
        // tmp.convertTo(tmp, CV_8UC1);
        // cv::Mat tmp_color;
        // cv::cvtColor(tmp, tmp_color, cv::COLOR_GRAY2BGR);

        cv::Mat tmp_color = mask_data.vis.clone();
        std::string message = std::to_string(mask_data.connectivity_depth_threshold);
        cv::putText(tmp_color, std::to_string(mask_data.connectivity_depth_threshold), cv::Point(5, 20),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 0.5, cv::LINE_AA);

        cv::imshow(mask_data.title_add, tmp_color);

        cv::namedWindow(mask_data.title_remove, cv::WINDOW_GUI_NORMAL);
        cv::setMouseCallback(mask_data.title_remove, PartRemoverMouseCallback, &mask_data);
        cv::resizeWindow(mask_data.title_remove, mask_data.vis.size().width * 0.7, mask_data.vis.size().height * 0.7);
        cv::moveWindow(mask_data.title_remove, 100 + mask_data.vis.size().width * 0.7, 100);

        cv::imshow(mask_data.title_remove, mask_data.vis * 0);

        bool should_quit = false;
        bool user_exit_tried = false;

        while (!should_quit)
        {
            if (cv::getWindowProperty(mask_data.title_add, cv::WND_PROP_VISIBLE) < 1 ||
                cv::getWindowProperty(mask_data.title_remove, cv::WND_PROP_VISIBLE) < 1)
            {
                std::cout << "Window closed by user" << std::endl;
                user_exit_tried = true;
                should_quit = true;
                continue;
            }
            std::cout << "while" << std::endl;

            // char ch = cv::waitKeyEx(10);
            char ch = cv::waitKey(10);

            if (ch == 27 || ch == 13)
            {
                std::cout << "while break: " << ch << std::endl;
                should_quit = true;
                continue;
            }

            bool update_draw = false;
            std::cout << "switch before" << std::endl;

            switch (ch)
            {
            case 'u':
            case 'U':
                mask_data.buffer_current_index--;
                if (mask_data.buffer_current_index < 0)
                {
                    mask_data.buffer_current_index = 0;
                    mask_data.buffer.clear();
                    mask_data.buffer.push_back(cv::Mat::zeros(mask_data.depth.size(), CV_8UC1));
                }
                update_draw = true;
                break;

            case 'r':
            case 'R':
                mask_data.buffer_current_index++;
                if (mask_data.buffer_current_index > mask_data.buffer.size() - 1)
                    mask_data.buffer_current_index = mask_data.buffer.size() - 1;
                update_draw = true;
                break;

            case '+':
            case '=':
                mask_data.connectivity_depth_threshold += 0.1f;
                if (mask_data.connectivity_depth_threshold > 10.0f)
                    mask_data.connectivity_depth_threshold = 10.0f;
                std::cout << "connectivity_depth_threshold: " << mask_data.connectivity_depth_threshold << std::endl;
                update_draw = true;
                break;

            case '-':
                mask_data.connectivity_depth_threshold -= 0.1f;
                if (mask_data.connectivity_depth_threshold < 0.1f)
                    mask_data.connectivity_depth_threshold = 0.1f;
                std::cout << "connectivity_depth_threshold: " << mask_data.connectivity_depth_threshold << std::endl;
                update_draw = true;
                break;

            case 'm':
            case 'M':
                if (!mask_data.texture.empty())
                {
                    if (mask_data.showing_depth)
                    {
                        mask_data.vis = mask_data.texture.clone();
                        mask_data.showing_depth = false;
                    }
                    else
                    {
                        mask_data.vis = mask_data.depth_8u.clone();
                        mask_data.showing_depth = true;
                    }
                    update_draw = true;
                }
                break;

            case '\n':
            case '\r\n':
                break;

            default:
                break;
            }

            std::cout << "switch after" << std::endl;
            if (update_draw)
            {
                std::cout << "update_draw" << std::endl;
                ShowRemainPart(mask_data);
            }
        }

        mask_data.mask_final = mask_data.buffer[mask_data.buffer_current_index] * 255;

        int num_nonzeros = cv::countNonZero(mask_data.mask_final);

        if (num_nonzeros == 0)
        {
            mask_data.mask_final = cv::Mat::ones(mask_data.depth.size(), CV_8UC1) * 255;
            WriteLog("Setting Entire Region As Stable", LogType::MSK, SeverityLevel::DEBUG, __func__);
        }

        if (user_exit_tried)
        {
            if (cv::getWindowProperty(mask_data.title_add, cv::WND_PROP_VISIBLE) >= 1)
            {
                std::cout << "Delete Mask-data-Adding window" << std::endl;
                cv::destroyWindow(mask_data.title_add);
                return false;
            }
            if (cv::getWindowProperty(mask_data.title_remove, cv::WND_PROP_VISIBLE) >= 1)
            {
                std::cout << "Delete Mask-data-removing window" << std::endl;
                cv::destroyWindow(mask_data.title_remove);
                return false;
            }
        }
        else
        {
            cv::destroyWindow(mask_data.title_remove);
            cv::destroyWindow(mask_data.title_add);
        }
        return true;
    }

    RoiData::RoiData(const cv::Point2d &center, const int width, const int height)
    {
        clicked = false;
        last_cursor_pose = cv::Point2d(0, 0);
        selected_point_id = -1;
        close_point_id = -1;
        gap_type = 0;
        should_quit = false;
        points.resize(6);

        east = cv::Point2d(width, 0);
        cv::Point2d unit_east = cv::Point2d(1, 0);
        north = cv::Point2d(0, -height);
        cv::Point2d unit_north = cv::Point2d(0, -1);

        points[4] = center;
        points[0] = points[4] - 0.5f * width * unit_east + 0.5f * height * unit_north;
        points[1] = points[4] + 0.5f * width * unit_east + 0.5f * height * unit_north;
        points[2] = points[4] + 0.5f * width * unit_east - 0.5f * height * unit_north;
        points[3] = points[4] - 0.5f * width * unit_east - 0.5f * height * unit_north;

        UpdateDirections(*this);
    }

    RoiData::RoiData()
    {
        clicked = false;
        last_cursor_pose = cv::Point2d(0, 0);
        selected_point_id = -1;
        close_point_id = -1;
        gap_type = 0;
        should_quit = false;
        points.resize(6);

        east = cv::Point2d(140, 0);
        cv::Point2d unit_east = cv::Point2d(1, 0);
        north = cv::Point2d(0, -160);
        cv::Point2d unit_north = cv::Point2d(0, -1);

        points[4] = cv::Point2d(612, 512);
        points[0] = points[4] - 0.5f * 140 * unit_east + 0.5f * 160 * unit_north;
        points[1] = points[4] + 0.5f * 140 * unit_east + 0.5f * 160 * unit_north;
        points[2] = points[4] + 0.5f * 140 * unit_east - 0.5f * 160 * unit_north;
        points[3] = points[4] - 0.5f * 140 * unit_east - 0.5f * 160 * unit_north;

        UpdateDirections(*this);
    }

    bool RoiData::empty() const
    {
        return (east == cv::Point2d(0, 0) && north == cv::Point2d(0, 0));
    }

    RectData::RectData(const cv::Point2d &top_left_corner, const int width, const int height)
    {
        clicked = false;
        last_cursor_pose = cv::Point2d(0, 0);
        selected_point_id = -1;
        close_point_id = -1;
        points.resize(4);

        points[0] = top_left_corner;
        points[1] = top_left_corner + cv::Point2d(0, width);
        points[2] = top_left_corner + cv::Point2d(height, width);
        points[3] = top_left_corner + cv::Point2d(height, 0);
    }

    RectData::RectData()
    {
        clicked = false;
        last_cursor_pose = cv::Point2d(0, 0);
        selected_point_id = -1;
        close_point_id = -1;
        points.resize(4);

        points[0] = cv::Point2d(0, 0);
        points[1] = cv::Point2d(0, 0);
        points[2] = cv::Point2d(0, 0);
        points[3] = cv::Point2d(0, 0);
    }

    bool RectData::empty() const
    {
        return (points[0] == cv::Point2d(0, 0) && points[1] == cv::Point2d(0, 0));
    }

    cv::Point2d Intersection(cv::Point2d o1, cv::Point2d o2, cv::Point2d p1, cv::Point2d p2)
    {
        cv::Vec3d o1_h(o1.x, o1.y, 1);
        cv::Vec3d o2_h(o2.x, o2.y, 1);
        cv::Vec3d p1_h(p1.x, p1.y, 1);
        cv::Vec3d p2_h(p2.x, p2.y, 1);
        cv::Vec3d line1 = o1_h.cross(o2_h);
        cv::Vec3d line2 = p1_h.cross(p2_h);
        cv::Vec3d cross_point = line1.cross(line2);
        cross_point /= cross_point(2);

        return cv::Point2d(cross_point(0), cross_point(1));
    }

    void DrawRoi(const RoiData &roi_data, const int roi_id, cv::Mat &canvas)
    {
        const std::vector<cv::Point2d> &vertices = roi_data.points;

        const cv::Point2d &center_point = roi_data.points[4];

        cv::Scalar line_color(255, 255, 255);
        switch (roi_data.gap_type)
        {
        case 0:
            line_color = cv::Scalar(255, 255, 255);
            break;
        case 1:
            line_color = cv::Scalar(0, 255, 255);
            break;
        case 2:
            line_color = cv::Scalar(0, 0, 255);
            break;
        default:
            break;
        }

        for (int i = 0; i < 4; ++i)
        {
            cv::line(canvas, vertices[i], vertices[(i + 1) % 4], line_color, 2, cv::LINE_AA);
        }

        const cv::Point2d &rotation_tip = roi_data.points[5];
        cv::line(canvas, center_point, rotation_tip, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);

        cv::Point2d east_point = center_point + 0.5f * roi_data.east;
        cv::line(canvas, center_point, east_point, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);

        for (auto p : vertices)
        {
            cv::circle(canvas, p, 4, cv::Scalar(255, 255, 153), 8, cv::LINE_AA);
        }

        if (roi_data.close_point_id > -1)
            cv::circle(canvas, vertices[roi_data.close_point_id], 4, cv::Scalar(0, 255, 0), 8, cv::LINE_AA);

        if (roi_data.selected_point_id > -1)
            cv::circle(canvas, vertices[roi_data.selected_point_id], 4, cv::Scalar(0, 0, 255), 8, cv::LINE_AA);

        int width = round(cv::norm(roi_data.east));
        int height = round(cv::norm(roi_data.north));

        cv::Point org;

        // if(abs(roi_data.north.y) > abs(roi_data.north.x * 2.0) && roi_data.north.y < 0) // Heading up
        // {
        //     org = vertices[4] + (roi_data.north / cv::norm(roi_data.north)) * 175;
        //     org.x -= 200;
        // }
        // else if(abs(roi_data.north.y) > abs(roi_data.north.x * 2.0) && roi_data.north.y > 0) // Heading down
        // {
        //     org = vertices[4] + (roi_data.north / cv::norm(roi_data.north)) * 175;
        //     org.x -= 200;
        // }
        // else if(abs(roi_data.north.y) < abs(roi_data.north.x * 0.5)) // Heading left or right
        // {
        //     org = vertices[4] + (roi_data.east / cv::norm(roi_data.east)) * 175;
        //     org.x -= 200;
        // }
        // else
        // {
        // 	org = vertices[4] - cv::Point2d(500, 100);
        // }

        cv::Point2d unit_north = roi_data.north / cv::norm(roi_data.north);
        org = vertices[4] - 30 * unit_north;

        if (org.x < 0)
            org.x = 0;
        if (org.x > canvas.cols - 1)
            org.x = canvas.cols - 1;
        if (org.y < 50)
            org.y = 50;
        if (org.y > canvas.rows - 50)
            org.y = canvas.rows - 50;

        std::string message1 = cv::format("%d", roi_id);
        // std::string message1 = cv::format("ROI ID: %d, ROI Size: %d x %d", roi_id, width, height);
        // std::string message2 = cv::format("Center x: %.1f, y: %.1f", center_point.x, center_point.y);

        cv::putText(canvas, message1, org,
                    cv::FONT_HERSHEY_SIMPLEX, 1.5, cv::Scalar(0, 255, 0), 3, cv::LINE_AA);
        // cv::putText(canvas, message2, org + cv::Point(0, 50),
        //             cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    }

    void DrawAndShowRoi(const RoiData &roi_data)
    {
        while (lock_data_access_roi.test_and_set())
        {
        }

        const std::vector<cv::Point2d> &vertices = roi_data.points;
        cv::Mat drawing = roi_data.src.clone();

        if (cv::norm(vertices[0] - vertices[2]) < 10.0)
        {
            cv::imshow(roi_data.title, drawing);
            lock_data_access_roi.clear();
            // cv::waitKey(10);
            return;
        }

        const cv::Point2d &center_point = roi_data.points[4];

        cv::Scalar line_color(255, 255, 255);
        switch (roi_data.gap_type)
        {
        case 0:
            line_color = cv::Scalar(255, 255, 255);
            break;
        case 1:
            line_color = cv::Scalar(0, 255, 255);
            break;
        case 2:
            line_color = cv::Scalar(0, 0, 255);
            break;
        default:
            break;
        }

        for (int i = 0; i < 4; ++i)
        {
            cv::line(drawing, vertices[i], vertices[(i + 1) % 4], line_color, 2, cv::LINE_AA);
        }

        const cv::Point2d &rotation_tip = roi_data.points[5];
        cv::line(drawing, center_point, rotation_tip, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);

        cv::Point2d east_point = center_point + 0.5f * roi_data.east;
        cv::line(drawing, center_point, east_point, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);

        for (auto p : vertices)
        {
            cv::circle(drawing, p, 4, cv::Scalar(255, 255, 153), 8, cv::LINE_AA);
        }

        if (roi_data.close_point_id > -1)
            cv::circle(drawing, vertices[roi_data.close_point_id], 4, cv::Scalar(0, 255, 0), 8, cv::LINE_AA);

        if (roi_data.selected_point_id > -1)
            cv::circle(drawing, vertices[roi_data.selected_point_id], 4, cv::Scalar(0, 0, 255), 8, cv::LINE_AA);

        int width = round(cv::norm(roi_data.east));
        int height = round(cv::norm(roi_data.north));

        std::string message = cv::format("ROI Size: %d x %d, Center x: %.1f, y: %.1f",
                                         width, height, center_point.x, center_point.y);

        cv::putText(drawing, message, cv::Point(5, 20),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 0.5, cv::LINE_AA);

        cv::imshow(roi_data.title, drawing);

        lock_data_access_roi.clear();
        // cv::waitKey(10);
    }

    void UpdateDirections(RoiData &roi_data)
    {
        if (roi_data.points.size() < 6)
            return;

        while (lock_data_access_roi.test_and_set())
        {
        }

        cv::Point2d &center_point = roi_data.points[4];
        center_point = cv::Point2d(0, 0);

        for (int i = 0; i < 4; ++i)
        {
            center_point += roi_data.points[i];
        }

        center_point *= 0.25f;

        const std::vector<cv::Point2d> &vertices = roi_data.points;

        roi_data.north = -vertices[2] + vertices[1];
        roi_data.east = -vertices[0] + vertices[1];

        if (cv::norm(roi_data.north) < 0.1 || cv::norm(roi_data.east) < 0.1)
        {
            lock_data_access_roi.clear();
            return;
        }

        cv::Point2d &rotation_tip = roi_data.points[5];
        cv::Point2d unit_north = roi_data.north / cv::norm(roi_data.north);
        rotation_tip = center_point + 0.5 * roi_data.north + 20.0 * unit_north;

        lock_data_access_roi.clear();
    }

    void RoiMouseCallback(int event, int x, int y, int f, void *user_data)
    {
        while (lock_data_access_roi.test_and_set())
        {
        }

        RoiData *roi_data = (RoiData *)user_data;

        if (roi_data->points.size() < 6)
        {
            lock_data_access_roi.clear();
            return;
        }

        cv::Point2d current_cursor_pose(x, y);
        cv::Point2d pose_diff = current_cursor_pose - roi_data->last_cursor_pose;
        roi_data->last_cursor_pose = current_cursor_pose;
        roi_data->close_point_id = -1;

        for (size_t i = 0; i < roi_data->points.size(); ++i)
        {
            float dist = cv::norm(current_cursor_pose - roi_data->points[i]);
            if (dist < 15.0)
            {
                roi_data->close_point_id = i;
                break;
            }
        }

        switch (event)
        {

        case cv::EVENT_LBUTTONDOWN:
            roi_data->clicked = true;
            if (roi_data->close_point_id == -1)
            {
                cv::Point2d point(x, y);
                roi_data->points = std::vector<cv::Point2d>(6, point);
                roi_data->selected_point_id = -1;
            }
            else
            {
                roi_data->selected_point_id = roi_data->close_point_id;
            }
            break;

        case cv::EVENT_LBUTTONUP:
            roi_data->clicked = false;
            roi_data->selected_point_id = -1;
            if (cv::norm(roi_data->points[0] - roi_data->points[2]) < 10.0)
                roi_data->points = std::vector<cv::Point2d>(6, cv::Point2d(-1, -1));
            break;

        case cv::EVENT_MOUSEMOVE:
            if (roi_data->clicked)
            {
                switch (roi_data->selected_point_id)
                {
                case -1:
                {
                    const cv::Point2d &starting_point = roi_data->points[0];
                    roi_data->points[1] = cv::Point2d(current_cursor_pose.x, starting_point.y);
                    roi_data->points[2] = current_cursor_pose;
                    roi_data->points[3] = cv::Point2d(starting_point.x, current_cursor_pose.y);
                    break;
                }
                case 0: // Top left
                {
                    roi_data->points[0] = current_cursor_pose;

                    cv::Point2d east_point = current_cursor_pose + roi_data->east;
                    cv::Point2d north_point = roi_data->points[2] + roi_data->north;
                    roi_data->points[1] = Intersection(current_cursor_pose, east_point, roi_data->points[2], north_point);

                    cv::Point2d west_point = roi_data->points[2] - roi_data->east;
                    cv::Point2d south_point = current_cursor_pose - roi_data->north;
                    roi_data->points[3] = Intersection(current_cursor_pose, south_point, roi_data->points[2], west_point);
                    break;
                }
                case 1: // Top right
                {
                    roi_data->points[1] = current_cursor_pose;

                    cv::Point2d west_point = roi_data->points[1] - roi_data->east;
                    cv::Point2d north_point = roi_data->points[3] + roi_data->north;
                    roi_data->points[0] = Intersection(current_cursor_pose, west_point, roi_data->points[3], north_point);

                    cv::Point2d south_point = current_cursor_pose - roi_data->north;
                    cv::Point2d east_point = roi_data->points[3] + roi_data->east;
                    roi_data->points[2] = Intersection(current_cursor_pose, south_point, roi_data->points[3], east_point);
                    break;
                }
                case 2: // Bottom right
                {
                    roi_data->points[2] = current_cursor_pose;

                    cv::Point2d east_point = roi_data->points[0] + roi_data->east;
                    cv::Point2d north_point = roi_data->points[2] + roi_data->north;
                    roi_data->points[1] = Intersection(current_cursor_pose, north_point, roi_data->points[0], east_point);

                    cv::Point2d west_point = current_cursor_pose - roi_data->east;
                    cv::Point2d south_point = roi_data->points[0] - roi_data->north;
                    roi_data->points[3] = Intersection(current_cursor_pose, west_point, roi_data->points[0], south_point);
                    break;
                }
                case 3: // Bottom left
                {
                    roi_data->points[3] = current_cursor_pose;

                    cv::Point2d west_point = roi_data->points[1] - roi_data->east;
                    cv::Point2d north_point = current_cursor_pose + roi_data->north;
                    roi_data->points[0] = Intersection(current_cursor_pose, north_point, roi_data->points[1], west_point);

                    cv::Point2d east_point = current_cursor_pose + roi_data->east;
                    cv::Point2d south_point = roi_data->points[1] - roi_data->north;
                    roi_data->points[2] = Intersection(current_cursor_pose, east_point, roi_data->points[1], south_point);
                    break;
                }
                case 4: // Center
                {
                    for (auto &p : roi_data->points)
                    {
                        p += pose_diff;
                    }
                    break;
                }
                case 5: // Rotation tip
                {
                    std::vector<cv::Point2d> &vertices = roi_data->points;
                    const cv::Point2d &center = roi_data->points[4];
                    cv::Point2d d1 = roi_data->points[5] - center;
                    cv::Point2d d2 = current_cursor_pose - center;
                    double angle = atan2(d2.y, d2.x) - atan2(d1.y, d1.x);
                    if (angle > CV_PI)
                        angle -= 2 * CV_PI;
                    else if (angle <= -CV_PI)
                        angle += 2 * CV_PI;

                    cv::Mat rotation(2, 2, CV_64F);
                    rotation.at<double>(0, 0) = cos(angle);
                    rotation.at<double>(0, 1) = -sin(angle);
                    rotation.at<double>(1, 0) = sin(angle);
                    rotation.at<double>(1, 1) = cos(angle);
                    cv::Mat v1 = rotation * cv::Vec2d(cv::Point2d(vertices[0] - center));
                    cv::Mat v2 = rotation * cv::Vec2d(cv::Point2d(vertices[1] - center));
                    cv::Mat v3 = rotation * cv::Vec2d(cv::Point2d(vertices[2] - center));
                    cv::Mat v4 = rotation * cv::Vec2d(cv::Point2d(vertices[3] - center));
                    cv::Point2d v1p(v1.at<double>(0, 0), v1.at<double>(1, 0));
                    cv::Point2d v2p(v2.at<double>(0, 0), v2.at<double>(1, 0));
                    cv::Point2d v3p(v3.at<double>(0, 0), v3.at<double>(1, 0));
                    cv::Point2d v4p(v4.at<double>(0, 0), v4.at<double>(1, 0));
                    v1p += cv::Point2d(center);
                    v2p += cv::Point2d(center);
                    v3p += cv::Point2d(center);
                    v4p += cv::Point2d(center);
                    vertices[0] = v1p;
                    vertices[1] = v2p;
                    vertices[2] = v3p;
                    vertices[3] = v4p;
                    break;
                }
                default:
                    break;
                }
            }
            else
            {
            }
            break;

        default:
            break;
        }

        lock_data_access_roi.clear();

        UpdateDirections(*roi_data);
        DrawAndShowRoi(*roi_data);
    }

    cv::Mat CropRoi(const cv::Mat &src, const RoiData &roi_data, const int &flag)
    {
        cv::Size rect_size(cv::norm(roi_data.east), cv::norm(roi_data.north));
        cv::Point2d east_dst(cv::norm(roi_data.east), 0);

        double angle = atan2(roi_data.east.y, roi_data.east.x) - atan2(east_dst.y, east_dst.x);
        angle *= 180.0 / CV_PI;
        cv::Mat rotation = getRotationMatrix2D(roi_data.points[4], angle, 1.0);

        cv::Mat src_rotated;
        cv::warpAffine(src, src_rotated, rotation, src.size(), flag);

        cv::Point2d top_left = cv::Point2d(roi_data.points[4]) - 0.5 * cv::Point2d(rect_size);
        cv::Point2d bottom_right = cv::Point2d(roi_data.points[4]) + 0.5 * cv::Point2d(rect_size);

        int x_start = round(top_left.x);
        int x_end = round(bottom_right.x);
        int y_start = round(top_left.y);
        int y_end = round(bottom_right.y);

        if (x_start < 0)
            x_start = 0;
        if (y_start < 0)
            y_start = 0;
        if (x_end > src_rotated.cols - 1)
            x_end = src_rotated.cols - 1;
        if (y_end > src_rotated.rows - 1)
            y_end = src_rotated.rows - 1;

        cv::Mat cropped = src_rotated.colRange(x_start, x_end + 1).rowRange(y_start, y_end + 1).clone();

        return cropped;
    }

    void GetRoi(RoiData &roi_data)
    {
        WriteFunctionStartLog(LogType::MSK, __func__);
        roi_data.should_quit = false;

        cv::namedWindow(roi_data.title, cv::WINDOW_GUI_NORMAL);
        int height = roi_data.src.rows;
        int width = roi_data.src.cols;
        double aspect_ratio = (double)width / height;
        int new_height = 1024;
        int new_width = aspect_ratio * new_height;
        cv::resizeWindow(roi_data.title, cv::Size(new_width, new_height));
        cv::setMouseCallback(roi_data.title, RoiMouseCallback, &roi_data);
        cv::imshow(roi_data.title, roi_data.src);
        // cv::waitKey(10);

        if (roi_data.north != cv::Point2d(0, 0) && roi_data.east != cv::Point2d(0, 0))
            DrawAndShowRoi(roi_data);

        while (true)
        {
            // char ch = cv::waitKeyEx(10);
            char ch = cv::waitKey(10);

            if (ch == ' ' || ch == 27)
            {
                roi_data.should_quit = true;
                break;
            }
            else if (ch == 13)
                break;

            double angle = 0;
            bool step_north = false;
            bool step_south = false;
            bool step_east = false;
            bool step_west = false;
            bool increase_width = false;
            bool decrease_width = false;
            bool increase_height = false;
            bool decrease_height = false;

            bool update_draw = false;

            switch (ch)
            {
                // Rotate clockwise
            case 'e':
            case 'E':
                angle = 0.5 * CV_PI / 180.0;
                update_draw = true;
                break;
                // Rotate counter-clockwise
            case 'q':
            case 'Q':
                angle = -0.5 * CV_PI / 180.0;
                update_draw = true;
                break;
                // Step north
            case 'w':
            case 'W':
                step_north = true;
                update_draw = true;
                break;
                // Step south
            case 's':
            case 'S':
                step_south = true;
                update_draw = true;
                break;
                // Step east
            case 'd':
            case 'D':
                step_east = true;
                update_draw = true;
                break;
                // Step west
            case 'a':
            case 'A':
                step_west = true;
                update_draw = true;
                break;
            case 'z':
            case 'Z':
                increase_height = true;
                update_draw = true;
                break;
            case 'x':
            case 'X':
                decrease_height = true;
                update_draw = true;
                break;
            case 'c':
            case 'C':
                increase_width = true;
                update_draw = true;
                break;
            case 'v':
            case 'V':
                decrease_width = true;
                update_draw = true;
                break;
            case 'r':
            case 'R':
                roi_data.gap_type++;
                roi_data.gap_type %= 3;
                update_draw = true;
                break;

            case '\n':
            case '\r\n':
                break;

            default:
                break;
            }

            if (update_draw)
            {
                while (lock_data_access_roi.test_and_set())
                {
                }
            }

            if (step_north)
            {
                cv::Point2d unit_north = roi_data.north / cv::norm(roi_data.north);
                std::vector<cv::Point2d> &vertices = roi_data.points;
                for (auto &p : vertices)
                {
                    p += unit_north;
                }
            }
            if (step_south)
            {
                cv::Point2d unit_south = -roi_data.north / cv::norm(roi_data.north);
                std::vector<cv::Point2d> &vertices = roi_data.points;
                for (auto &p : vertices)
                    p += unit_south;
            }
            if (step_east)
            {
                cv::Point2d unit_east = roi_data.east / cv::norm(roi_data.east);
                std::vector<cv::Point2d> &vertices = roi_data.points;
                for (auto &p : vertices)
                    p += unit_east;
            }
            if (step_west)
            {
                cv::Point2d unit_west = -roi_data.east / cv::norm(roi_data.east);
                std::vector<cv::Point2d> &vertices = roi_data.points;
                for (auto &p : vertices)
                    p += unit_west;
            }

            if (increase_height)
            {
                cv::Point2d unit_north = roi_data.north / cv::norm(roi_data.north);
                std::vector<cv::Point2d> &vertices = roi_data.points;
                vertices[0] += unit_north;
                vertices[1] += unit_north;
                // vertices[2] -= unit_north;
                // vertices[3] -= unit_north;
                increase_height = false;
            }
            if (decrease_height)
            {
                cv::Point2d unit_north = roi_data.north / cv::norm(roi_data.north);
                std::vector<cv::Point2d> &vertices = roi_data.points;
                vertices[0] -= unit_north;
                vertices[1] -= unit_north;
                // vertices[2] += unit_north;
                // vertices[3] += unit_north;
            }
            if (increase_width)
            {
                cv::Point2d unit_east = roi_data.east / cv::norm(roi_data.east);
                std::vector<cv::Point2d> &vertices = roi_data.points;
                vertices[1] += unit_east;
                vertices[2] += unit_east;
                // vertices[0] -= unit_east;
                // vertices[3] -= unit_east;
            }
            if (decrease_width)
            {
                cv::Point2d unit_east = roi_data.east / cv::norm(roi_data.east);
                std::vector<cv::Point2d> &vertices = roi_data.points;
                vertices[1] -= unit_east;
                vertices[2] -= unit_east;
                // vertices[0] += unit_east;
                // vertices[3] += unit_east;
            }

            if (fabs(angle) > 0)
            {
                std::vector<cv::Point2d> &vertices = roi_data.points;
                cv::Point2d center = roi_data.points[4];
                cv::Mat rotation(2, 2, CV_64F);
                rotation.at<double>(0, 0) = cos(angle);
                rotation.at<double>(0, 1) = -sin(angle);
                rotation.at<double>(1, 0) = sin(angle);
                rotation.at<double>(1, 1) = cos(angle);
                cv::Mat v1 = rotation * cv::Vec2d(vertices[0] - center);
                cv::Mat v2 = rotation * cv::Vec2d(vertices[1] - center);
                cv::Mat v3 = rotation * cv::Vec2d(vertices[2] - center);
                cv::Mat v4 = rotation * cv::Vec2d(vertices[3] - center);
                cv::Point2d v1p(v1.at<double>(0, 0), v1.at<double>(1, 0));
                cv::Point2d v2p(v2.at<double>(0, 0), v2.at<double>(1, 0));
                cv::Point2d v3p(v3.at<double>(0, 0), v3.at<double>(1, 0));
                cv::Point2d v4p(v4.at<double>(0, 0), v4.at<double>(1, 0));
                v1p += center;
                v2p += center;
                v3p += center;
                v4p += center;
                vertices[0] = v1p;
                vertices[1] = v2p;
                vertices[2] = v3p;
                vertices[3] = v4p;
            }

            lock_data_access_roi.clear();

            if (update_draw)
            {
                UpdateDirections(roi_data);
                DrawAndShowRoi(roi_data);
            }
        }

        cv::destroyWindow(roi_data.title);
    }

    cv::Mat RenderKungfu(KungfuData &template_data)
    {
        cv::Mat current_selection_mask = template_data.buffer[template_data.buffer_current_index].first * 255;
        std::vector<cv::Point> points;
        for (int r = 0; r < current_selection_mask.rows; ++r)
        {
            for (int c = 0; c < current_selection_mask.cols; ++c)
            {
                if (!current_selection_mask.at<uchar>(r, c))
                    continue;
                points.push_back(cv::Point(c, r));
            }
        }

        std::vector<cv::Point> ignore_points;
        cv::Mat current_ignore_mask = template_data.buffer[template_data.buffer_current_index].second * 255;
        for (int r = 0; r < current_ignore_mask.rows; ++r)
        {
            for (int c = 0; c < current_ignore_mask.cols; ++c)
            {
                if (!current_ignore_mask.at<uchar>(r, c))
                    continue;
                ignore_points.push_back(cv::Point(c, r));
            }
        }

        cv::Mat tmp = template_data.src.clone();

        for (int r = 0; r < tmp.rows; ++r)
        {
            cv::Vec3b *tmp_row = tmp.ptr<cv::Vec3b>(r);
            uchar *ignore_mask_row = current_ignore_mask.ptr<uchar>(r);

            for (int c = 0; c < tmp.cols; ++c)
            {
                if (ignore_mask_row[c] > 0)
                    tmp_row[c] = cv::Vec3b(127, 127, 0);
            }
        }

        cv::Mat tmp_resized;

        cv::resize(tmp, tmp_resized, cv::Size(),
                   template_data.visualization_scale_factor,
                   template_data.visualization_scale_factor);

        std::string mode_string;
        switch (template_data.mode)
        {
        case KungfuData::Mode::Including:
            mode_string = "Selection Mode";
            break;
        case KungfuData::Mode::Excluding:
            mode_string = "Removing Mode";
            break;
        }

        // std::string text = cv::format("%s, %d", mode_string.c_str(), template_data.connectivity_threshold);
        // cv::putText(tmp_resized, text, cv::Point(5, 20),
        //             cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 0.5, cv::LINE_AA);

        if (points.size() > 0)
        {
            // cv::RotatedRect rrect = cv::minAreaRect(points);
            cv::Rect bbox = cv::boundingRect(points);
            cv::Point2f vertices2f[4];
            cv::Point vertices[4];
            // rrect.points(vertices2f);
            vertices2f[0] = cv::Point2f(bbox.x, bbox.y);
            vertices2f[1] = cv::Point2f(bbox.x + bbox.width, bbox.y);
            vertices2f[2] = cv::Point2f(bbox.x + bbox.width, bbox.y + bbox.height);
            vertices2f[3] = cv::Point2f(bbox.x, bbox.y + bbox.height);
            int s = template_data.visualization_scale_factor;

            std::vector<cv::Point2f> vis_points(4);

            for (size_t i = 0; i < 4; ++i)
            {
                template_data.selection_vertices[i] = vertices2f[i];

                vis_points[i] = vertices2f[i] * s;

                if (vis_points[i].x >= tmp_resized.cols - 3)
                {
                    vis_points[i].x = tmp_resized.cols - 1;
                    template_data.selection_vertices[i].x = tmp.cols - 1;
                }

                vertices[i] = vis_points[i];
            }

            cv::Mat canvas(tmp_resized.size(), CV_8UC3);
            canvas.setTo(cv::Vec3b(0, 0, 0));

            cv::line(tmp_resized, vis_points[0], vis_points[1], cv::Scalar(0, 0, 255), 1, cv::LINE_AA);
            cv::line(tmp_resized, vis_points[1], vis_points[2], cv::Scalar(0, 0, 255), 1, cv::LINE_AA);
            cv::line(tmp_resized, vis_points[2], vis_points[3], cv::Scalar(0, 0, 255), 1, cv::LINE_AA);
            cv::line(tmp_resized, vis_points[3], vis_points[0], cv::Scalar(0, 0, 255), 1, cv::LINE_AA);

            cv::fillConvexPoly(canvas, vertices, 4, cv::Scalar(50, 0, 50));
            tmp_resized += canvas;
        }

        if (ignore_points.size() > 0)
        {
            // cv::RotatedRect rrect = cv::minAreaRect(ignore_points);
            cv::Rect bbox = cv::boundingRect(ignore_points);
            std::vector<cv::Point2f> vis_points(4);
            int s = template_data.visualization_scale_factor;

            cv::Mat canvas(tmp_resized.size(), CV_8UC3);
            canvas.setTo(cv::Vec3b(0, 0, 0));

            // cv::Rect bbox = rrect.boundingRect();
            template_data.ignoring_vertices[0] = cv::Point2f(bbox.x, bbox.y);
            template_data.ignoring_vertices[1] = cv::Point2f(bbox.x + bbox.width, bbox.y);
            template_data.ignoring_vertices[2] = cv::Point2f(bbox.x + bbox.width, bbox.y + bbox.height);
            template_data.ignoring_vertices[3] = cv::Point2f(bbox.x, bbox.y + bbox.height);

            for (size_t i = 0; i < 4; ++i)
            {
                vis_points[i] = template_data.ignoring_vertices[i] * s;

                if (vis_points[i].x >= tmp_resized.cols - 3)
                {
                    vis_points[i].x = tmp_resized.cols - 1;
                    template_data.ignoring_vertices[i].x = tmp.cols - 1;
                }

                // template_data.ignoring_vertices[i] = vis_points[i] / (float)s;
            }

            cv::line(tmp_resized, vis_points[0], vis_points[1], cv::Scalar(255, 0, 0), 1, cv::LINE_AA);
            cv::line(tmp_resized, vis_points[1], vis_points[2], cv::Scalar(255, 0, 0), 1, cv::LINE_AA);
            cv::line(tmp_resized, vis_points[2], vis_points[3], cv::Scalar(255, 0, 0), 1, cv::LINE_AA);
            cv::line(tmp_resized, vis_points[3], vis_points[0], cv::Scalar(255, 0, 0), 1, cv::LINE_AA);

            bbox.x *= s;
            bbox.y *= s;
            bbox.width *= s;
            bbox.height *= s;

            cv::rectangle(canvas, bbox, cv::Scalar(50, 50, 0), cv::LineTypes::FILLED, cv::LINE_4);

            tmp_resized += canvas;
        }

        return tmp_resized;
    }

    void DrawKungfu(KungfuData &template_data)
    {
        cv::Mat canvas = RenderKungfu(template_data);
        cv::imshow(template_data.title, canvas);
        cv::waitKey(10);
    }

    cv::Mat GetFinalKungfu(const KungfuData &template_data, const int interpolation_flag, const bool return_color)
    {
        // cv::RotatedRect rrect(template_data.vertices[0], template_data.vertices[1], template_data.vertices[2]);
        // //rrect.size.width = template_data.src.cols;
        // cv::Point2f vertices2f[4];
        // rrect.points(vertices2f);

        RoiData roi_data;

        roi_data.points[0] = template_data.selection_vertices[0];
        roi_data.points[1] = template_data.selection_vertices[1];
        roi_data.points[2] = template_data.selection_vertices[2];
        roi_data.points[3] = template_data.selection_vertices[3];

        OrganizeVertices(roi_data);

        std::vector<cv::Point> ignore_points;
        cv::Mat current_ignore_mask = template_data.buffer[template_data.buffer_current_index].second * 255;
        cv::Mat src_cloned = template_data.src.clone();
        for (int r = 0; r < current_ignore_mask.rows; ++r)
        {
            for (int c = 0; c < current_ignore_mask.cols; ++c)
            {
                cv::Vec3b &color = src_cloned.at<cv::Vec3b>(r, c);
                if (color[0] > 254 && color[1] > 254 && color[2] > 254)
                {
                    color = cv::Vec3b(254, 254, 254);
                }

                if (!current_ignore_mask.at<uchar>(r, c))
                    continue;

                ignore_points.push_back(cv::Point(c, r));
            }
        }

        if (ignore_points.size() > 0)
        {
            cv::RotatedRect rrect = cv::minAreaRect(ignore_points);
            // cv::Point2f vertices2f[4];
            // cv::Point vertices[4];
            // rrect.points(vertices2f);

            // for(size_t i = 0; i < 4; ++i)
            // {
            //     vertices[i] = vertices2f[i];
            // }
            // cv::fillConvexPoly(src_cloned, vertices, 4, cv::Scalar(255, 255, 255), cv::LINE_4);

            cv::Rect bbox = rrect.boundingRect();
            cv::rectangle(src_cloned, bbox, cv::Scalar(255, 255, 255), cv::LineTypes::FILLED, cv::LINE_4);
        }

        if (return_color)
        {
            return CropRoi(src_cloned, roi_data, interpolation_flag);
        }
        else
        {
            cv::Mat result = CropRoi(src_cloned, roi_data, interpolation_flag);
            cv::Mat result_gray;
            cv::cvtColor(result, result_gray, cv::COLOR_BGR2GRAY);

            return result_gray;
        }
    }

    void KungfuSelectorMouseCallback(int event, int x, int y, int f, void *user_data)
    {
        KungfuData *template_data = (KungfuData *)user_data;
        cv::Point2d current_cursor_pose(x, y);
        // current_cursor_pose *= 0.25;
        // current_cursor_pose /= (double)template_data->visualization_scale_factor;
        current_cursor_pose /= template_data->visualization_scale_factor;
        current_cursor_pose.x = floor(current_cursor_pose.x);
        current_cursor_pose.y = floor(current_cursor_pose.y);

        if (current_cursor_pose.x < 0)
            current_cursor_pose.x = 0;
        else if (current_cursor_pose.x > template_data->src.cols - 1)
            current_cursor_pose.x = template_data->src.cols - 1;
        if (current_cursor_pose.y < 0)
            current_cursor_pose.y = 0;
        else if (current_cursor_pose.y > template_data->src.rows - 1)
            current_cursor_pose.y = template_data->src.rows - 1;

        bool update_draw = false;

        // cv::Mat mask = template_data->mask.clone();
        int connectivity_threshold = template_data->connectivity_threshold;

        while (lock_data_access_kungfu.test_and_set())
        {
        }

        if (template_data->mode == KungfuData::Mode::Including)
        {
            switch (event)
            {
            case cv::EVENT_MOUSEMOVE:
                break;

            case cv::EVENT_RBUTTONDOWN:
            {
                cv::Mat &current_mask = template_data->buffer[template_data->buffer_current_index].first;

                cv::Mat new_adding_mask = current_mask.clone();
                new_adding_mask.at<uchar>(current_cursor_pose) = 255;

                cv::Mat update_mask = current_mask + new_adding_mask;
                cv::Mat current_ignore_mask = template_data->buffer[template_data->buffer_current_index].second;
                template_data->buffer.push_back(std::pair<cv::Mat, cv::Mat>(update_mask, current_ignore_mask.clone()));
                template_data->buffer_current_index = template_data->buffer.size() - 1;
                update_draw = true;
                break;
            }
            case cv::EVENT_LBUTTONDOWN:
            {
                cv::Mat src_prev = template_data->src.clone();
                cv::Mat src_tmp = template_data->src.clone();
                cv::Scalar diff_low(connectivity_threshold,
                                    connectivity_threshold,
                                    connectivity_threshold);
                cv::Scalar diff_up(connectivity_threshold,
                                   connectivity_threshold,
                                   connectivity_threshold);
                cv::floodFill(src_tmp,
                              current_cursor_pose,
                              cv::Scalar(0),
                              0,
                              diff_low,
                              diff_up);
                cv::Mat diff = (src_prev - src_tmp);

                cv::Mat new_adding_mask;
                cv::cvtColor(diff, new_adding_mask, cv::COLOR_BGR2GRAY);
                // diff.convertTo(new_adding_mask, CV_8UC1, 1, 0);
                if (cv::countNonZero(new_adding_mask) < 1)
                {
                    std::cout << "No change" << std::endl;
                    break;
                }

                cv::Mat &current_mask = template_data->buffer[template_data->buffer_current_index].first;
                cv::Mat update_mask = current_mask + new_adding_mask;
                cv::Mat current_ignore_mask = template_data->buffer[template_data->buffer_current_index].second;
                template_data->buffer.push_back(std::pair<cv::Mat, cv::Mat>(update_mask, current_ignore_mask.clone()));
                template_data->buffer_current_index = template_data->buffer.size() - 1;
                update_draw = true;
                break;
            }
            case cv::EVENT_LBUTTONUP:
                break;

            default:
                break;
            }
        }
        else
        {
            switch (event)
            {
            case cv::EVENT_MOUSEMOVE:
                break;

            case cv::EVENT_RBUTTONDOWN:
            {
                cv::Mat &current_mask = template_data->buffer[template_data->buffer_current_index].second;

                cv::Mat new_ignoring_mask = current_mask.clone();
                new_ignoring_mask.at<uchar>(current_cursor_pose) = 255;

                cv::Mat update_mask = current_mask + new_ignoring_mask;
                cv::Mat current_selection_mask = template_data->buffer[template_data->buffer_current_index].first;
                template_data->buffer.push_back(std::pair<cv::Mat, cv::Mat>(current_selection_mask, update_mask));
                template_data->buffer_current_index = template_data->buffer.size() - 1;
                update_draw = true;
            }
            case cv::EVENT_LBUTTONDOWN:
            {
                cv::Mat src_prev = template_data->src.clone();
                cv::Mat src_tmp = template_data->src.clone();
                cv::Scalar diff_low(connectivity_threshold,
                                    connectivity_threshold,
                                    connectivity_threshold);
                cv::Scalar diff_up(connectivity_threshold,
                                   connectivity_threshold,
                                   connectivity_threshold);
                cv::floodFill(src_tmp,
                              current_cursor_pose,
                              cv::Scalar(0),
                              0,
                              diff_low,
                              diff_up);
                cv::Mat diff = (src_prev - src_tmp);

                cv::Mat new_ignoring_mask;
                cv::cvtColor(diff, new_ignoring_mask, cv::COLOR_BGR2GRAY);
                if (cv::countNonZero(new_ignoring_mask) < 1)
                {
                    std::cout << "No change" << std::endl;
                    break;
                }

                cv::Mat &current_mask = template_data->buffer[template_data->buffer_current_index].second;
                cv::Mat update_mask = current_mask + new_ignoring_mask;
                cv::Mat current_selection_mask = template_data->buffer[template_data->buffer_current_index].first;
                template_data->buffer.push_back(std::pair<cv::Mat, cv::Mat>(current_selection_mask, update_mask));
                template_data->buffer_current_index = template_data->buffer.size() - 1;
                update_draw = true;
                break;
            }
            case cv::EVENT_LBUTTONUP:
                break;

            default:
                break;
            }
        }

        lock_data_access_kungfu.clear();

        if (update_draw)
            DrawKungfu(*template_data);
    }

    void SelectGlassEdge(KungfuData &template_data)
    {
        cv::namedWindow(template_data.title, cv::WINDOW_GUI_NORMAL | cv::WINDOW_KEEPRATIO);
        int src_width = template_data.src.cols;
        int src_height = template_data.src.rows;
        double aspect_ratio = (double)src_width / src_height;
        int new_height = 800;
        int new_width = new_height * aspect_ratio;
        cv::resizeWindow(template_data.title, cv::Size(new_width, new_height));
        cv::setMouseCallback(template_data.title, KungfuSelectorMouseCallback, &template_data);

        std::string mode_string;
        switch (template_data.mode)
        {
        case KungfuData::Mode::Including:
            mode_string = "Selection Mode";
            break;
        case KungfuData::Mode::Excluding:
            mode_string = "Removing Mode";
            break;
        }
        std::string text = cv::format("%s, %d", mode_string.c_str(), template_data.connectivity_threshold);

        // cv::Mat src_clone;
        // cv::resize(template_data.src, src_clone, cv::Size(),
        //            template_data.visualization_scale_factor,
        //            template_data.visualization_scale_factor);

        // cv::putText(src_clone, text, cv::Point(5, 20),
        //             cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 0.5, cv::LINE_AA);
        // cv::imshow(template_data.title, src_clone);

        DrawKungfu(template_data);

        bool should_quit = false;

        while (!should_quit)
        {
            // char ch = cv::waitKeyEx(100);
            char ch = cv::waitKey(10);

            while (lock_data_access_kungfu.test_and_set())
            {
            }

            if (ch == 27 || ch == 13)
            {
                should_quit = true;
                template_data.should_quit = true;
                lock_data_access_kungfu.clear();
                break;
            }

            bool update_draw = false;

            switch (ch)
            {
            case 'u':
            case 'U':
                // case '��':
                template_data.buffer_current_index--;
                if (template_data.buffer_current_index < 0)
                    template_data.buffer_current_index = 0;
                update_draw = true;
                break;

            case 'r':
            case 'R':
                // case '��':
                // case '��':
                template_data.buffer_current_index++;
                if (template_data.buffer_current_index > template_data.buffer.size() - 1)
                    template_data.buffer_current_index = template_data.buffer.size() - 1;
                update_draw = true;
                break;

            case '+':
            case '=':
                template_data.connectivity_threshold += 1;
                if (template_data.connectivity_threshold > 50)
                    template_data.connectivity_threshold = 50;
                std::cout << "connectivity_threshold: " << template_data.connectivity_threshold << std::endl;
                update_draw = true;
                break;

            case '-':
                template_data.connectivity_threshold -= 1;
                if (template_data.connectivity_threshold < 1)
                    template_data.connectivity_threshold = 1;
                std::cout << "connectivity_threshold: " << template_data.connectivity_threshold << std::endl;
                update_draw = true;
                break;

            case 'm':
            case 'M':
                if (template_data.mode == KungfuData::Mode::Including)
                    template_data.mode = KungfuData::Mode::Excluding;
                else
                    template_data.mode = KungfuData::Mode::Including;
                update_draw = true;
                break;

            case 'q':
            case 'Q':
            {
                cv::Mat *mask;
                RoiData roi_data;

                if (template_data.mode == KungfuData::Mode::Including)
                {
                    mask = &template_data.buffer[template_data.buffer_current_index].first;
                    roi_data.points[0] = template_data.selection_vertices[0];
                    roi_data.points[1] = template_data.selection_vertices[1];
                    roi_data.points[2] = template_data.selection_vertices[2];
                    roi_data.points[3] = template_data.selection_vertices[3];
                }
                else
                {
                    mask = &template_data.buffer[template_data.buffer_current_index].second;
                    roi_data.points[0] = template_data.ignoring_vertices[0];
                    roi_data.points[1] = template_data.ignoring_vertices[1];
                    roi_data.points[2] = template_data.ignoring_vertices[2];
                    roi_data.points[3] = template_data.ignoring_vertices[3];
                }

                OrganizeVertices(roi_data);

                cv::Point2d unit_north = roi_data.north / cv::norm(roi_data.north);

                cv::Point2f new_top_left = roi_data.points[0] + unit_north;
                cv::Point2f new_top_right = roi_data.points[1] + unit_north;

                cv::line(*mask, new_top_left, new_top_right, 255);

                update_draw = true;
                break;
            }

            case 'a':
            case 'A':
            {
                cv::Mat *mask;
                RoiData roi_data;

                if (template_data.mode == KungfuData::Mode::Including)
                {
                    mask = &template_data.buffer[template_data.buffer_current_index].first;
                    roi_data.points[0] = template_data.selection_vertices[0];
                    roi_data.points[1] = template_data.selection_vertices[1];
                    roi_data.points[2] = template_data.selection_vertices[2];
                    roi_data.points[3] = template_data.selection_vertices[3];
                }
                else
                {
                    mask = &template_data.buffer[template_data.buffer_current_index].second;
                    roi_data.points[0] = template_data.ignoring_vertices[0];
                    roi_data.points[1] = template_data.ignoring_vertices[1];
                    roi_data.points[2] = template_data.ignoring_vertices[2];
                    roi_data.points[3] = template_data.ignoring_vertices[3];
                }

                OrganizeVertices(roi_data);

                cv::line(*mask, roi_data.points[0], roi_data.points[1], 0);

                // cv::Point2d unit_north = roi_data.north / cv::norm(roi_data.north);

                // cv::Point2f new_bottom_left = roi_data.points[0] - unit_north;
                // cv::Point2f new_bottom_right = roi_data.points[1] - unit_north;

                // cv::line(*mask, roi_data.points[0], roi_data.points[1], 0);
                // cv::line(*mask, new_bottom_left, new_bottom_right, 0);

                update_draw = true;
                break;
            }

            case 'w':
            case 'W':
            {
                cv::Mat *mask;
                RoiData roi_data;

                if (template_data.mode == KungfuData::Mode::Including)
                {
                    mask = &template_data.buffer[template_data.buffer_current_index].first;
                    roi_data.points[0] = template_data.selection_vertices[0];
                    roi_data.points[1] = template_data.selection_vertices[1];
                    roi_data.points[2] = template_data.selection_vertices[2];
                    roi_data.points[3] = template_data.selection_vertices[3];
                }
                else
                {
                    mask = &template_data.buffer[template_data.buffer_current_index].second;
                    roi_data.points[0] = template_data.ignoring_vertices[0];
                    roi_data.points[1] = template_data.ignoring_vertices[1];
                    roi_data.points[2] = template_data.ignoring_vertices[2];
                    roi_data.points[3] = template_data.ignoring_vertices[3];
                }

                OrganizeVertices(roi_data);

                cv::line(*mask, roi_data.points[2], roi_data.points[3], 0, 2);

                // cv::Point2d unit_north = roi_data.north / cv::norm(roi_data.north);

                // cv::Point2f new_bottom_left = roi_data.points[2] + unit_north;
                // cv::Point2f new_bottom_right = roi_data.points[3] + unit_north;

                // cv::line(*mask, roi_data.points[2], roi_data.points[3], 0);
                // cv::line(*mask, new_bottom_left, new_bottom_right, 0);

                update_draw = true;
                break;
            }

            case 's':
            case 'S':
            {
                cv::Mat *mask;
                RoiData roi_data;

                if (template_data.mode == KungfuData::Mode::Including)
                {
                    mask = &template_data.buffer[template_data.buffer_current_index].first;
                    roi_data.points[0] = template_data.selection_vertices[0];
                    roi_data.points[1] = template_data.selection_vertices[1];
                    roi_data.points[2] = template_data.selection_vertices[2];
                    roi_data.points[3] = template_data.selection_vertices[3];
                }
                else
                {
                    mask = &template_data.buffer[template_data.buffer_current_index].second;
                    roi_data.points[0] = template_data.ignoring_vertices[0];
                    roi_data.points[1] = template_data.ignoring_vertices[1];
                    roi_data.points[2] = template_data.ignoring_vertices[2];
                    roi_data.points[3] = template_data.ignoring_vertices[3];
                }

                OrganizeVertices(roi_data);

                cv::Point2d unit_north = roi_data.north / cv::norm(roi_data.north);

                cv::Point2f new_bottom_left = roi_data.points[2] - unit_north;
                cv::Point2f new_bottom_right = roi_data.points[3] - unit_north;

                cv::line(*mask, new_bottom_left, new_bottom_right, 255);

                update_draw = true;
                break;
            }

            case '\n':
            case '\r\n':
                break;

            default:
                break;
            }

            lock_data_access_kungfu.clear();

            if (update_draw)
                DrawKungfu(template_data);
        }

        cv::destroyWindow(template_data.title);
    }

    std::string matTypeToString(const cv::Mat &m)
    {
        static const char *depthNames[] = {"8U", "8S", "16U", "16S", "32S", "32F", "64F"};
        int d = m.type() & CV_MAT_DEPTH_MASK;
        int c = 1 + (m.type() >> CV_CN_SHIFT);
        std::ostringstream ss;
        ss << depthNames[d] << "C" << c;
        return ss.str();
    }
}
