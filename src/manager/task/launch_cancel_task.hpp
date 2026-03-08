#pragma once

#include "manager/action/belt_move_action.hpp"
#include "manager/action/lifting_servo_action.hpp"
#include "manager/task/task.hpp"

#include <cstdint>
#include <memory>

namespace rmcs_dart_guidance::manager {

// launch_controller.cpp: 退膛流程（新框架不再维护老 launch/filling 状态机）。
class LaunchCancelTask : public Task {
public:
    LaunchCancelTask(
        double& belt_target_velocity,
        const double& left_drive_belt_velocity,
        const double& right_drive_belt_velocity,
        uint16_t& lifting_left_target_angle,
        uint16_t& lifting_right_target_angle,
        uint16_t lifting_up_left_angle,
        uint16_t lifting_up_right_angle,
        uint64_t lifting_settle_ticks = 1500)
        : Task("launch_cancel", "退膛流程") {

        then(std::make_shared<BeltMoveAction>(
            "belt_cancel_move",
            belt_target_velocity,
            left_drive_belt_velocity,
            right_drive_belt_velocity,
            100.0,                    // 退膛指令速度（正值 = 上行）
            1000,                     // 超时帧数
            1.0,                      // 堵转阈值
            20,                       // 堵转确认帧数
            50                        // 最短运行帧数
        ));

        then(std::make_shared<LiftingServoAction>(
            "lifting_up",
            lifting_left_target_angle,
            lifting_right_target_angle,
            lifting_up_left_angle,
            lifting_up_right_angle,
            lifting_settle_ticks));
    }
};

} // namespace rmcs_dart_guidance::manager
