#pragma once

#include <opencv2/core.hpp>
#include <Eigen/Core>
#include <chrono>

namespace rmcs_dart_guidance {

class DartGuidanceAngleSolver {
public:
    DartGuidanceAngleSolver() {
        Init();
    }

    void Init() {
        principal_point_x_ = 320.0;
        principal_point_y_ = 240.0;
        scale_yaw_ = 0.001;      // default_value：0.001 rad/pixel ≈ 0.057 degree/pixel
        scale_pitch_ = 0.001;
        last_angle_error_ = Eigen::Vector2d::Zero();
        last_pixel_ = cv::Point2i(-1, -1);
    }

    void set_principal_point(double cx, double cy) {
        principal_point_x_ = cx;
        principal_point_y_ = cy;
    }

    void set_scale(double yaw_scale, double pitch_scale) {
        scale_yaw_ = yaw_scale;
        scale_pitch_ = pitch_scale;
    }

    Eigen::Vector2d update(const cv::Point2i& pixel) {
        last_pixel_ = pixel;
        double dx = pixel.x - principal_point_x_;
        double dy = pixel.y - principal_point_y_;
        last_angle_error_.x() = dx * scale_yaw_;
        last_angle_error_.y() = dy * scale_pitch_;
        last_update_time_ = std::chrono::steady_clock::now();
        return last_angle_error_;
    }

    Eigen::Vector2d getLastAngleError() const { return last_angle_error_; }
    cv::Point2i getLastPixel() const { return last_pixel_; }

private:
    double principal_point_x_;
    double principal_point_y_;
    double scale_yaw_;
    double scale_pitch_;

    cv::Point2i last_pixel_;
    Eigen::Vector2d last_angle_error_;
    std::chrono::steady_clock::time_point last_update_time_;
};

class AdaptiveHSV {
public:
    AdaptiveHSV() {
        lower_ = cv::Scalar(0, 0, 0);
        upper_ = cv::Scalar(180, 255, 255);
    }

    void set_initial_thresholds(const cv::Scalar& lower, const cv::Scalar& upper) {
        lower_ = lower;
        upper_ = upper;
    }

    cv::Scalar get_lower() const { return lower_; }
    cv::Scalar get_upper() const { return upper_; }

    void update(const cv::Mat& hsv_image, double k = 2.0) {
        int roi_width = hsv_image.cols / 3;
        int roi_height = hsv_image.rows / 3;
        int roi_x = (hsv_image.cols - roi_width) / 2;
        int roi_y = (hsv_image.rows - roi_height) / 2;
        cv::Rect roi(roi_x, roi_y, roi_width, roi_height);
        cv::Mat roi_hsv = hsv_image(roi);

        cv::Scalar mean, stddev;
        cv::meanStdDev(roi_hsv, mean, stddev);
        
        double s_min = mean[1] - k * stddev[1];
        double s_max = mean[1] + k * stddev[1];
        double v_min = mean[2] - k * stddev[2];
        double v_max = mean[2] + k * stddev[2];

        s_min = std::max(0.0, std::min(s_min, 255.0));
        s_max = std::max(0.0, std::min(s_max, 255.0));
        v_min = std::max(0.0, std::min(v_min, 255.0));
        v_max = std::max(0.0, std::min(v_max, 255.0));

        lower_ = cv::Scalar(lower_[0], s_min, v_min);
        upper_ = cv::Scalar(upper_[0], s_max, v_max);
    }

private:
    cv::Scalar lower_;
    cv::Scalar upper_;
};
} // namespace rmcs_dart_guidance