#pragma once

#include "manager/action/action.hpp"
#include "manager/action/dart_reset_controls_action.hpp"
#include "manager/action/launch_disable_action.hpp"

#include <cstdint>

namespace rmcs_dart_guidance::manager {

// 统一停止动作：执行清零并将舵机目标回到安全位。
class StopAllAction : public IAction {
public:
    StopAllAction(
        double& belt_target_velocity,
        double& force_screw_target_velocity,
        double& trigger_target_angle,
        uint16_t& lifting_left_target_angle,
        uint16_t& lifting_right_target_angle,
        uint16_t& limiting_target_angle,
        uint16_t lifting_safe_left_angle,
        uint16_t lifting_safe_right_angle,
        uint16_t limiting_lock_angle,
        double trigger_safe_angle,
        bool rehome_servos = true)
        : IAction("stop_all")
        , belt_target_velocity_(belt_target_velocity)
        , force_screw_target_velocity_(force_screw_target_velocity)
        , trigger_target_angle_(trigger_target_angle)
        , lifting_left_target_angle_(lifting_left_target_angle)
        , lifting_right_target_angle_(lifting_right_target_angle)
        , limiting_target_angle_(limiting_target_angle)
        , lifting_safe_left_angle_(lifting_safe_left_angle)
        , lifting_safe_right_angle_(lifting_safe_right_angle)
        , limiting_lock_angle_(limiting_lock_angle)
        , trigger_safe_angle_(trigger_safe_angle)
        , rehome_servos_(rehome_servos) {}

    void on_enter() override {
        LaunchDisableAction::stop_commands(belt_target_velocity_, force_screw_target_velocity_);

        DartResetControlsAction::reset_controls(
            belt_target_velocity_,
            force_screw_target_velocity_,
            trigger_target_angle_,
            0.0);

        limiting_target_angle_ = limiting_lock_angle_;

        if (rehome_servos_) {
            trigger_target_angle_ = trigger_safe_angle_;
            lifting_left_target_angle_ = lifting_safe_left_angle_;
            lifting_right_target_angle_ = lifting_safe_right_angle_;
        }
    }

    ActionStatus update() override { return ActionStatus::SUCCESS; }

private:
    double& belt_target_velocity_;
    double& force_screw_target_velocity_;
    double& trigger_target_angle_;

    uint16_t& lifting_left_target_angle_;
    uint16_t& lifting_right_target_angle_;
    uint16_t& limiting_target_angle_;

    uint16_t lifting_safe_left_angle_;
    uint16_t lifting_safe_right_angle_;
    uint16_t limiting_lock_angle_;
    double trigger_safe_angle_;
    bool rehome_servos_;
};

} // namespace rmcs_dart_guidance::manager
