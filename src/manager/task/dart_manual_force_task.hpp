#pragma once

#include "manager/action/dart_manual_force_control_action.hpp"
#include "manager/task/task.hpp"

#include <eigen3/Eigen/Dense>
#include <memory>

namespace rmcs_dart_guidance::manager {

// dart_settings.cpp: 左上 + 右下 + 手动力控模式
class DartManualForceTask : public Task {
public:
    DartManualForceTask(
        double& force_control_velocity,
        const Eigen::Vector2d& joystick_right,
        double max_transform_rate,
        double manual_force_scale = 5.0)
        : Task("dart_manual_force", "手动力控") {
        then(std::make_shared<DartManualForceControlAction>(
            force_control_velocity,
            joystick_right,
            max_transform_rate,
            manual_force_scale));
    }
};

} // namespace rmcs_dart_guidance::manager
