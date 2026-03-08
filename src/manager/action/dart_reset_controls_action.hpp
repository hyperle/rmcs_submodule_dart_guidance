#pragma once

#include "action.hpp"

#include <limits>

namespace rmcs_dart_guidance::manager {

// 将 dart_settings.cpp 的 reset_all_controls() 拆成独立动作。
class DartResetControlsAction : public IAction {
public:
    static void reset_controls(
        double& yaw_control_velocity,
        double& pitch_control_velocity,
        double& force_control_velocity,
        double reset_value = std::numeric_limits<double>::quiet_NaN()) {
        yaw_control_velocity = reset_value;
        pitch_control_velocity = reset_value;
        force_control_velocity = reset_value;
    }

    DartResetControlsAction(
        double& yaw_control_velocity,
        double& pitch_control_velocity,
        double& force_control_velocity,
        double reset_value = std::numeric_limits<double>::quiet_NaN())
        : IAction("dart_reset_controls")
        , yaw_control_velocity_(yaw_control_velocity)
        , pitch_control_velocity_(pitch_control_velocity)
        , force_control_velocity_(force_control_velocity)
        , reset_value_(reset_value) {}

    void on_enter() override {
        reset_controls(
            yaw_control_velocity_,
            pitch_control_velocity_,
            force_control_velocity_,
            reset_value_);
    }

    ActionStatus update() override { return ActionStatus::SUCCESS; }

private:
    double& yaw_control_velocity_;
    double& pitch_control_velocity_;
    double& force_control_velocity_;
    double reset_value_;
};

} // namespace rmcs_dart_guidance::manager
