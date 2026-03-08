#pragma once

#include "action.hpp"

namespace rmcs_dart_guidance::manager {

// 兼容占位动作：新框架不再维护老 launch/filling 状态机。新框架测通后删除。
class SetLaunchStageAction : public IAction {
public:
    template <typename... Args>
    explicit SetLaunchStageAction(Args&&...)
        : IAction("set_launch_stage") {}

    ActionStatus update() override { return ActionStatus::SUCCESS; }
};

} // namespace rmcs_dart_guidance::manager
