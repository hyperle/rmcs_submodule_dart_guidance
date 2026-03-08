#pragma once

#include "manager/action/belt_move_action.hpp"
#include "manager/action/limiting_fill_action.hpp"
#include "manager/action/lifting_servo_action.hpp"
#include "manager/action/trigger_lock_action.hpp"
#include "manager/action/wait_ticks_action.hpp"
#include "manager/task/task.hpp"

#include <cstdint>
#include <memory>

namespace rmcs_dart_guidance::manager {

// 第3发及之后的发射准备：
// 升降平台上升 -> 等待 -> 限位舵机补弹 -> 等待 -> 升降平台下降 -> 同步带下行 -> 扳机锁定 -> 同步带复位
class LaunchPreparationWithLimitFillTask : public Task {
public:
    LaunchPreparationWithLimitFillTask(
        double& belt_target_velocity,
        const double& left_belt_velocity,
        const double& right_belt_velocity,
        double& trigger_target_angle,
        uint16_t& lifting_left_target_angle,
        uint16_t& lifting_right_target_angle,
        uint16_t lifting_up_left_angle,
        uint16_t lifting_up_right_angle,
        uint16_t lifting_down_left_angle,
        uint16_t lifting_down_right_angle,
        uint16_t& limiting_target_angle,
        uint16_t limiting_trigger_angle,
        uint16_t limiting_lock_angle,
        uint64_t lifting_settle_ticks = 1500,
        uint64_t wait_before_fill_ticks = 500,
        uint64_t fill_ticks = 2000,
        uint64_t wait_after_fill_ticks = 500)
        : Task("launch_preparation", "滑块发射准备(补弹)") {

        then(std::make_shared<LiftingServoAction>(
            "lifting_up_for_fill",
            lifting_left_target_angle,
            lifting_right_target_angle,
            lifting_up_left_angle,
            lifting_up_right_angle,
            lifting_settle_ticks));

        then(std::make_shared<WaitTicksAction>("wait_before_limit_fill", wait_before_fill_ticks));

        then(std::make_shared<LimitingFillAction>(
            limiting_target_angle,
            limiting_trigger_angle,
            limiting_lock_angle,
            fill_ticks));

        then(std::make_shared<WaitTicksAction>("wait_after_limit_fill", wait_after_fill_ticks));

        then(std::make_shared<LiftingServoAction>(
            "lifting_down_after_fill",
            lifting_left_target_angle,
            lifting_right_target_angle,
            lifting_down_left_angle,
            lifting_down_right_angle,
            lifting_settle_ticks));

        then(std::make_shared<BeltMoveAction>(
            "belt_move_down",
            belt_target_velocity,
            left_belt_velocity,
            right_belt_velocity,
            -100.0,
            1000,
            1.0,
            20,
            50));

        then(std::make_shared<TriggerLockAction>(
            trigger_target_angle,
            1.57,
            50));

        then(std::make_shared<BeltMoveAction>(
            "belt_reset",
            belt_target_velocity,
            left_belt_velocity,
            right_belt_velocity,
            100.0,
            1000,
            1.0,
            20,
            50));
    }
};

} // namespace rmcs_dart_guidance::manager
