#pragma once

#include "action.hpp"

namespace rmcs_dart_guidance::manager {

// 兼容占位动作：新框架不再维护老 launch/filling 状态机。新框架测通后删除。
class StageFinalizeAction : public IAction {
public:
    template <typename... Args>
    explicit StageFinalizeAction(Args&&...)
        : IAction("stage_finalize") {}

    ActionStatus update() override { return ActionStatus::SUCCESS; }
};

} // namespace rmcs_dart_guidance::manager
