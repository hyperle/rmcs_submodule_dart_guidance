#include "manager/action/action.hpp"
#include "manager/task/launch_cancel_task.hpp"
#include "manager/task/launch_preparation_task.hpp"
#include "manager/task/launch_preparation_with_filling_task.hpp"
#include "manager/task/launch_preparation_with_limit_fill_task.hpp"
#include "manager/task/stop_all_actions.hpp"
#include "manager/task/task.hpp"

#include <cstdint>
#include <deque>
#include <memory>
#include <string>

#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_dart_guidance::manager {

class DartManager
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    enum class State : uint8_t {
        IDLE = 0,
        RUNNING = 1,
        ERROR = 2,
    };

    DartManager()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , logger_(get_logger()) {

        register_input("/dart/drive_belt/left/velocity", left_belt_velocity_);
        register_input("/dart/drive_belt/right/velocity", right_belt_velocity_);
        register_input("/dart/force_screw/velocity", force_screw_velocity_);

        register_output("/dart/manager/belt/target_velocity", belt_target_velocity_, 0.0);
        register_output(
            "/dart/manager/force_screw/target_velocity", force_screw_target_velocity_, 0.0);
        register_output("/dart/manager/trigger/target_angle", trigger_target_angle_, 0.0);
        register_output("/dart/manager/lifting_left/target_angle", lifting_left_target_angle_, uint16_t{0});
        register_output("/dart/manager/lifting_right/target_angle", lifting_right_target_angle_, uint16_t{0});
        register_output("/dart/manager/limiting/target_angle", limiting_target_angle_, uint16_t{0});

        register_output("/dart/manager/state", state_output_, static_cast<uint8_t>(State::IDLE));

        register_input("/dart/manager/command", command_input_, false);

        lifting_down_left_angle_ =
            static_cast<uint16_t>(declare_parameter<int>("lifting_down_angle_left", 1000));
        lifting_down_right_angle_ =
            static_cast<uint16_t>(declare_parameter<int>("lifting_down_angle_right", 1000));
        lifting_up_left_angle_ =
            static_cast<uint16_t>(declare_parameter<int>("lifting_up_angle_left", 0));
        lifting_up_right_angle_ =
            static_cast<uint16_t>(declare_parameter<int>("lifting_up_angle_right", 0));
        limiting_trigger_angle_ =
            static_cast<uint16_t>(declare_parameter<int>("limiting_trigger_angle", 500));
        limiting_lock_angle_ =
            static_cast<uint16_t>(declare_parameter<int>("limiting_lock_angle", 1000));
        trigger_safe_angle_ = declare_parameter<double>("trigger_safe_angle", 1.57);
        rehome_servos_on_stop_ = declare_parameter<bool>("rehome_servos_on_stop", true);
        initial_dart_preloaded_ = declare_parameter<bool>("initial_dart_preloaded", true);

        RCLCPP_INFO(
            logger_,
            "[DartManager] initialized, state=IDLE, initial_dart_preloaded=%s",
            initial_dart_preloaded_ ? "true" : "false");
    }

    void update() override {
        poll_command();

        switch (state_) {
        case State::IDLE: dispatch_next_task(); break;
        case State::RUNNING: tick_current_task(); break;
        case State::ERROR: break;
        }
    }

private:
    // 命令轮询
    void poll_command() {
        if (!command_input_.ready())
            return;

        const std::string& cmd = *command_input_;

        if (cmd.empty()) {
            last_command_.clear();
            return;
        }

        if (cmd == last_command_)
            return;

        last_command_ = cmd;

        if (cmd == "cancel") {
            cancel_all();
        } else if (cmd == "recover") {
            recover();
        } else if (cmd == "reset_preload") {
            reset_initial_preload();
        } else {
            auto task = make_task(cmd);
            if (task) {
                submit_task(std::move(task));
            } else {
                RCLCPP_WARN(logger_, "[DartManager] unknown command: '%s'", cmd.c_str());
            }
        }
    }

    // 提交任务到队尾
    void submit_task(std::shared_ptr<Task> task) {
        task_queue_.push_back(std::move(task));
        RCLCPP_INFO(
            logger_, "[DartManager] task queued: %s (queue size=%zu)",
            task_queue_.back()->name().c_str(), task_queue_.size());
    }

    // 清空队列并取消当前任务
    void cancel_all() {
        task_queue_.clear();
        if (current_task_) {
            current_task_->cancel();
            current_task_.reset();
            RCLCPP_WARN(logger_, "[DartManager] all tasks cancelled");
        }
        is_launch_prepare_task_ = false;
        prepare_count_ = 0;
        prepare_planned_count_ = 0;

        run_stop_all_action();

        transition_to(State::IDLE);
    }

    void recover() {
        if (state_ == State::ERROR) {
            current_task_.reset();
            RCLCPP_INFO(logger_, "[DartManager] recovered from ERROR, state=IDLE");
            transition_to(State::IDLE);
        }
    }

    void reset_initial_preload() {
        prepare_count_ = 0;
        prepare_planned_count_ = 0;
        if (initial_dart_preloaded_) {
            RCLCPP_INFO(
                logger_,
                "[DartManager] preload and prepare counter reset, next launch_prepare skips lifting");
            return;
        }

        RCLCPP_INFO(
            logger_,
            "[DartManager] prepare counter reset, initial_dart_preloaded=false so next launch_prepare uses lifting");
    }

    void dispatch_next_task() {
        if (task_queue_.empty())
            return;

        current_task_ = std::move(task_queue_.front());
        task_queue_.pop_front();
        is_launch_prepare_task_ = is_launch_prepare_task(current_task_.get());

        RCLCPP_INFO(logger_, "[DartManager] dispatching task: '%s'", current_task_->name().c_str());
        transition_to(State::RUNNING);

        tick_current_task();
    }

    void tick_current_task() {
        if (!current_task_)
            return;

        ActionStatus status =
            first_tick_of_task_ ? current_task_->tick_first() : current_task_->tick();
        first_tick_of_task_ = false;

        if (status == ActionStatus::SUCCESS) {
            current_task_->on_exit();
            RCLCPP_INFO(logger_, "[DartManager] task '%s' SUCCESS", current_task_->name().c_str());

            if (is_launch_prepare_task_) {
                ++prepare_count_;
                if (prepare_planned_count_ < prepare_count_) {
                    prepare_planned_count_ = prepare_count_;
                }
                RCLCPP_INFO(
                    logger_,
                    "[DartManager] launch_prepare success count=%d (planned=%d)",
                    prepare_count_,
                    prepare_planned_count_);
            }

            current_task_.reset();
            is_launch_prepare_task_ = false;
            transition_to(State::IDLE);

        } else if (status == ActionStatus::FAILURE) {
            RCLCPP_ERROR(
                logger_, "[DartManager] task '%s' FAILURE -> state=ERROR",
                current_task_->name().c_str());
            on_task_failure();
        }
        // RUNNING: 什么都不做，等下一帧
    }

    // 失败处理
    void on_task_failure() {
        current_task_->on_exit();
        current_task_.reset();
        is_launch_prepare_task_ = false;
        task_queue_.clear(); // 清空后续队列
        prepare_planned_count_ = prepare_count_;

        run_stop_all_action();

        transition_to(State::ERROR);
    }

    // 状态转换
    void transition_to(State new_state) {
        state_ = new_state;
        *state_output_ = static_cast<uint8_t>(new_state); // 同步到 Interface
        first_tick_of_task_ = true;
    }

    // 任务工厂
    // 新增任务时新建独立的 Task 类 hpp 文件和 if-else
    std::shared_ptr<Task> make_task(const std::string& cmd) {
        if (cmd == "launch_prepare" || cmd == "load") {
            // 使用“已规划发数”决定本次构造类型，避免队列中提前构造导致模式错位。
            const int prepare_index = prepare_planned_count_;
            const bool skip_lifting = initial_dart_preloaded_ && prepare_index == 0;
            const bool need_limit_fill = prepare_index >= 2;

            RCLCPP_INFO(
                logger_,
                "[DartManager] launch_prepare mode: %s (index=%d, success=%d, planned=%d)",
                skip_lifting
                    ? "skip_lifting_for_initial_preload"
                    : (need_limit_fill ? "with_limit_fill" : "with_lifting"),
                prepare_index,
                prepare_count_,
                prepare_planned_count_);

            ++prepare_planned_count_;

            if (skip_lifting) {
                return std::make_shared<LaunchPreparationTask>(
                    *belt_target_velocity_, *left_belt_velocity_, *right_belt_velocity_,
                    *trigger_target_angle_);
            }

            if (need_limit_fill) {
                return std::make_shared<LaunchPreparationWithLimitFillTask>(
                    *belt_target_velocity_, *left_belt_velocity_, *right_belt_velocity_,
                    *trigger_target_angle_,
                    *lifting_left_target_angle_, *lifting_right_target_angle_,
                    lifting_up_left_angle_, lifting_up_right_angle_,
                    lifting_down_left_angle_, lifting_down_right_angle_,
                    *limiting_target_angle_,
                    limiting_trigger_angle_, limiting_lock_angle_);
            }

            return std::make_shared<LaunchPreparationWithFillingTask>(
                *belt_target_velocity_, *left_belt_velocity_, *right_belt_velocity_,
                *trigger_target_angle_,
                *lifting_left_target_angle_, *lifting_right_target_angle_,
                lifting_down_left_angle_, lifting_down_right_angle_);
        }

        if (cmd == "launch_cancel") {
            return std::make_shared<LaunchCancelTask>(
                *belt_target_velocity_, *left_belt_velocity_, *right_belt_velocity_,
                *lifting_left_target_angle_, *lifting_right_target_angle_,
                lifting_up_left_angle_, lifting_up_right_angle_);
        }
        return nullptr;
    }

    static bool is_launch_prepare_task(Task* task)  {
        return dynamic_cast<LaunchPreparationTask*>(task) != nullptr ||
               dynamic_cast<LaunchPreparationWithFillingTask*>(task) != nullptr ||
               dynamic_cast<LaunchPreparationWithLimitFillTask*>(task) != nullptr;
    }

    void run_stop_all_action() {
        StopAllAction stop_all(
            *belt_target_velocity_,
            *force_screw_target_velocity_,
            *trigger_target_angle_,
            *lifting_left_target_angle_,
            *lifting_right_target_angle_,
            *limiting_target_angle_,
            lifting_up_left_angle_,
            lifting_up_right_angle_,
            limiting_lock_angle_,
            trigger_safe_angle_,
            rehome_servos_on_stop_);
        (void)stop_all.tick_first();
    }

    rclcpp::Logger logger_;

    InputInterface<double> left_belt_velocity_;
    InputInterface<double> right_belt_velocity_;
    InputInterface<double> force_screw_velocity_;

    OutputInterface<double> belt_target_velocity_;
    OutputInterface<double> force_screw_target_velocity_;
    OutputInterface<double> trigger_target_angle_;
    OutputInterface<uint16_t> lifting_left_target_angle_;
    OutputInterface<uint16_t> lifting_right_target_angle_;
    OutputInterface<uint16_t> limiting_target_angle_;

    OutputInterface<uint8_t> state_output_;

    InputInterface<std::string> command_input_;
    std::string last_command_;

    State state_{State::IDLE};

    std::shared_ptr<Task> current_task_;
    std::deque<std::shared_ptr<Task>> task_queue_;
    bool first_tick_of_task_{true};
    bool is_launch_prepare_task_{false};
    int prepare_count_{0};
    int prepare_planned_count_{0};

    uint16_t lifting_down_left_angle_{};
    uint16_t lifting_down_right_angle_{};
    uint16_t lifting_up_left_angle_{0};
    uint16_t lifting_up_right_angle_{0};
    uint16_t limiting_trigger_angle_{};
    uint16_t limiting_lock_angle_{};
    double trigger_safe_angle_{1.57};
    bool rehome_servos_on_stop_{true};
    bool initial_dart_preloaded_{true};
};

} // namespace rmcs_dart_guidance::manager

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_dart_guidance::manager::DartManager, rmcs_executor::Component)
