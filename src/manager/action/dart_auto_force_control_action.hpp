#pragma once

#include "action.hpp"

#include <limits>

namespace rmcs_dart_guidance::manager {

class DartAutoForceControlAction : public IAction {
public:
    DartAutoForceControlAction(
        double& force_control_velocity,
        double& average_force,
        const int& force_sensor_ch1,
        const int& force_sensor_ch2,
        double force_setpoint,
        double* force_setpoint_output = nullptr)
        : IAction("dart_auto_force_control")
        , force_control_velocity_(force_control_velocity)
        , average_force_(average_force)
        , force_sensor_ch1_(force_sensor_ch1)
        , force_sensor_ch2_(force_sensor_ch2)
        , force_setpoint_(force_setpoint)
        , force_setpoint_output_(force_setpoint_output) {}

    ActionStatus update() override {
        average_force_ = (force_sensor_ch1_ + force_sensor_ch2_) * 0.5;

        if (force_setpoint_output_ != nullptr) {
            *force_setpoint_output_ = force_setpoint_;
        }

        force_control_velocity_ = nan_;
        return ActionStatus::RUNNING;
    }

private:
    static constexpr double nan_ = std::numeric_limits<double>::quiet_NaN();

    double& force_control_velocity_;
    double& average_force_;

    const int& force_sensor_ch1_;
    const int& force_sensor_ch2_;

    double force_setpoint_;
    double* force_setpoint_output_;
};

} // namespace rmcs_dart_guidance::manager
