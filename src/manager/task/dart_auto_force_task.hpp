#pragma once

#include "manager/action/dart_auto_force_control_action.hpp"
#include "manager/task/task.hpp"

#include <memory>

namespace rmcs_dart_guidance::manager {

// dart_settings.cpp: 左上 + 右下 + 自动力控模式
class DartAutoForceTask : public Task {
public:
    DartAutoForceTask(
        double& force_control_velocity,
        double& average_force,
        const int& force_sensor_ch1,
        const int& force_sensor_ch2,
        double force_setpoint)
        : Task("dart_auto_force", "自动力控") {
        then(std::make_shared<DartAutoForceControlAction>(
            force_control_velocity,
            average_force,
            force_sensor_ch1,
            force_sensor_ch2,
            force_setpoint));
    }
};

} // namespace rmcs_dart_guidance::manager
