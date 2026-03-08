#pragma once

#include "manager/action/belt_move_action.hpp"
#include "manager/action/lifting_servo_action.hpp"
#include "manager/action/trigger_lock_action.hpp"
#include "manager/task/task.hpp"

#include <cstdint>
#include <memory>

namespace rmcs_dart_guidance::manager {

// ─────────────────────────────────────────────────────────────────────────────
// LaunchPreparationTask
//   滑块发射准备任务。
//
//   顺序执行：同步带下行 → 扳机锁定 → 同步带复位
//
//   流程说明：
//     1. 同步带下行：驱动滑块到底部填装位，堵转检测判定到位
//     2. 扳机锁定：舵机旋转到锁定角度，等待物理到位
//     3. 升降电机下降：升降平台降下，等待到位
//     4. 同步带复位：驱动滑块回到顶部初始位，堵转检测判定到位
// ─────────────────────────────────────────────────────────────────────────────
class LaunchPreparationWithFillingTask : public Task {
public:
    /// @param belt_target_velocity   【输出引用】同步带目标速度
    /// @param left_belt_velocity     【输入引用】左同步带实际速度
    /// @param right_belt_velocity    【输入引用】右同步带实际速度
    /// @param trigger_target_angle   【输出引用】扳机目标角度
    /// @param lifting_left_target_angle  升降左舵机目标角输出
    /// @param lifting_right_target_angle 升降右舵机目标角输出
    /// @param lifting_down_left_angle    升降左舵机下压角
    /// @param lifting_down_right_angle   升降右舵机下压角
    /// @param lifting_settle_ticks       升降舵机到位等待帧数
    LaunchPreparationWithFillingTask(
        double& belt_target_velocity,
        const double& left_belt_velocity,
        const double& right_belt_velocity,
        double& trigger_target_angle,
        uint16_t& lifting_left_target_angle,
        uint16_t& lifting_right_target_angle,
        uint16_t lifting_down_left_angle,
        uint16_t lifting_down_right_angle,
        uint64_t lifting_settle_ticks = 1500)
        : Task("launch_preparation", "滑块发射准备") {

        // Step 1: 同步带下行 —— 驱动滑块到底部填装位
        then(std::make_shared<BeltMoveAction>(
            "belt_move_down",        // 动作名称
            belt_target_velocity,    // 同步带目标速度（输出）
            left_belt_velocity,      // 左同步带反馈（输入）
            right_belt_velocity,     // 右同步带反馈（输入）
            -100.0,                  // 指令速度（负值 = 下行）
            1000,                    // 超时帧数
            1.0,                     // 堵转阈值
            20,                      // 堵转确认帧数
            50                       // 最短运行帧数
        ));

        // Step 2: 扳机锁定 —— 舵机旋转到锁定位
        then(std::make_shared<TriggerLockAction>(
            trigger_target_angle,    // 扳机目标角度（输出）
            1.57,                    // 锁定角度（弧度）
            50                       // 舵机到位等待帧数
        ));

        // Step 3: 升降平台降下 —— 驱动升降平台下降到指定位置
        then(std::make_shared<LiftingServoAction>(
            "lifting_down",
            lifting_left_target_angle,     // 左舵机目标角度（输出）
            lifting_right_target_angle,    // 右舵机目标角度（输出）
            lifting_down_left_angle,       // 左舵机下降角度
            lifting_down_right_angle,      // 右舵机下降角度
            lifting_settle_ticks           // 舵机等待帧数
        ));

        // Step 4: 同步带复位 —— 驱动滑块回到顶部初始位
        then(std::make_shared<BeltMoveAction>(
            "belt_reset",            // 动作名称
            belt_target_velocity,    // 同步带目标速度（输出）
            left_belt_velocity,      // 左同步带反馈（输入）
            right_belt_velocity,     // 右同步带反馈（输入）
            100.0,                   // 指令速度（正值 = 上行复位）
            1000,                    // 超时帧数
            1.0,                     // 堵转阈值
            20,                      // 堵转确认帧数
            50                       // 最短运行帧数
        ));
    }
};

} // namespace rmcs_dart_guidance::manager
