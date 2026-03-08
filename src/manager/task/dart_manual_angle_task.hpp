#pragma once

#include "manager/action/dart_manual_angle_control_action.hpp"
#include "manager/task/task.hpp"

#include <eigen3/Eigen/Dense>
#include <memory>

namespace rmcs_dart_guidance::manager {

// dart_settings.cpp: 左上 + 右中 + 手动角度模式
class DartManualAngleTask : public Task {
public:
    DartManualAngleTask(
        double& yaw_control_velocity,
        double& pitch_control_velocity,
        const Eigen::Vector2d& joystick_left,
        const Eigen::Vector2d& joystick_right,
        double max_transform_rate)
        : Task("dart_manual_angle", "手动角度控制") {
        then(std::make_shared<DartManualAngleControlAction>(
            yaw_control_velocity,
            pitch_control_velocity,
            joystick_left,
            joystick_right,
            max_transform_rate));
    }
};

} // namespace rmcs_dart_guidance::manager
