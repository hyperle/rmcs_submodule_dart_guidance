#pragma once

#include "action.hpp"

namespace rmcs_dart_guidance::manager {

class LaunchDisableAction : public IAction {
public:
    static void stop_commands(double& left_drive_belt_torque, double& right_drive_belt_torque) {
        left_drive_belt_torque = 0.0;
        right_drive_belt_torque = 0.0;
    }

    LaunchDisableAction(
        double& left_drive_belt_torque,
        double& right_drive_belt_torque)
        : IAction("launch_disable")
        , left_drive_belt_torque_(left_drive_belt_torque)
        , right_drive_belt_torque_(right_drive_belt_torque) {}

    void on_enter() override {
        stop_commands(left_drive_belt_torque_, right_drive_belt_torque_);
    }

    ActionStatus update() override { return ActionStatus::SUCCESS; }

private:
    double& left_drive_belt_torque_;
    double& right_drive_belt_torque_;
};

} // namespace rmcs_dart_guidance::manager
