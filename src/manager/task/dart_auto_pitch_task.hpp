#pragma once

#include "manager/action/dart_pitch_prepare_action.hpp"
#include "manager/task/task.hpp"

#include <eigen3/Eigen/Dense>
#include <memory>

namespace rmcs_dart_guidance::manager {

// dart_settings.cpp: 左上 + 右中 + 自动俯仰模式
class DartAutoPitchTask : public Task {
public:
    DartAutoPitchTask(
        double& pitch_angle_setpoint,
        const Eigen::Vector2d& joystick_right,
        double max_transform_rate,
        double* pitch_control_velocity = nullptr,
        const double* pitch_feedback = nullptr)
        : Task("dart_auto_pitch", "自动俯仰控制准备") {
        then(std::make_shared<DartPitchPrepareAction>(
            pitch_angle_setpoint,
            joystick_right,
            max_transform_rate,
            pitch_control_velocity,
            pitch_feedback));
    }
};

} // namespace rmcs_dart_guidance::manager
