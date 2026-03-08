#pragma once

#include "action.hpp"

#include <eigen3/Eigen/Dense>
#include <limits>

namespace rmcs_dart_guidance::manager {

class DartPitchPrepareAction : public IAction {
public:
    DartPitchPrepareAction(
        double& pitch_angle_setpoint,
        const Eigen::Vector2d& joystick_right,
        double max_transform_rate,
        double* pitch_control_velocity = nullptr,
        const double* pitch_feedback = nullptr)
        : IAction("dart_pitch_prepare")
        , pitch_angle_setpoint_(pitch_angle_setpoint)
        , joystick_right_(joystick_right)
        , max_transform_rate_(max_transform_rate)
        , pitch_control_velocity_(pitch_control_velocity)
        , pitch_feedback_(pitch_feedback) {}

    ActionStatus update() override {
        pitch_angle_setpoint_ = joystick_right_.x() * max_transform_rate_;

        if (pitch_control_velocity_ != nullptr) {
            *pitch_control_velocity_ = nan_;
        }
        return ActionStatus::RUNNING;
    }

private:
    static constexpr double nan_ = std::numeric_limits<double>::quiet_NaN();

    double& pitch_angle_setpoint_;

    const Eigen::Vector2d& joystick_right_;
    double max_transform_rate_;

    double* pitch_control_velocity_;
    const double* pitch_feedback_;
};

} // namespace rmcs_dart_guidance::manager
