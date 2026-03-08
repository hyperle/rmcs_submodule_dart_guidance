#pragma once

#include "action.hpp"

#include <cstdint>
#include <string>

namespace rmcs_dart_guidance::manager {

class WaitTicksAction : public IAction {
public:
    WaitTicksAction(std::string name, uint64_t wait_ticks)
        : IAction(std::move(name))
        , wait_ticks_(wait_ticks) {}

    ActionStatus update() override {
        return (elapsed_ticks() >= wait_ticks_) ? ActionStatus::SUCCESS : ActionStatus::RUNNING;
    }

private:
    uint64_t wait_ticks_;
};

} // namespace rmcs_dart_guidance::manager
