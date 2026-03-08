#include <rclcpp/rclcpp.hpp>
#include <rmcs_executor/component.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include <string>
namespace rmcs_dart_guidance {

class ColorTunerComponent
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    ColorTunerComponent()
        : Node(get_component_name(), rclcpp::NodeOptions()
              .automatically_declare_parameters_from_overrides(true))
        , logger_(get_logger()) {

        subscribed_topic_ = get_parameter("subscribed_topic").as_string();

        lower_h_ = static_cast<int>(get_parameter("L_H").as_double());
        lower_s_ = static_cast<int>(get_parameter("L_S").as_double());
        lower_v_ = static_cast<int>(get_parameter("L_V").as_double());
        upper_h_ = static_cast<int>(get_parameter("U_H").as_double());
        upper_s_ = static_cast<int>(get_parameter("U_S").as_double());
        upper_v_ = static_cast<int>(get_parameter("U_V").as_double());

        subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
            subscribed_topic_, rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
                image_callback(msg);
            });

        cv::namedWindow("Color Tuner", cv::WINDOW_NORMAL);
        cv::resizeWindow("Color Tuner", 640, 480);

        param_callback_handle_ = this->add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter>& params) {
                return param_callback(params);
            });

        RCLCPP_INFO(logger_, "ColorTunerComponent started, subscribed to %s", subscribed_topic_.c_str());
        RCLCPP_INFO(logger_, "Initial HSV: [%d,%d,%d] - [%d,%d,%d]", lower_h_, lower_s_, lower_v_, upper_h_, upper_s_, upper_v_);
    }

    ~ColorTunerComponent() {
        cv::destroyWindow("Color Tuner");
    }

    void update() override {}

private:
    void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
        try {
            if (msg->encoding != "bgr8") {
                RCLCPP_WARN_THROTTLE(logger_, *this->get_clock(), 1000, 
                    "Expected image encoding 'bgr8', but got '%s'. Skipping.", msg->encoding.c_str());
                return;
            }

            cv::Mat frame = cv_bridge::toCvShare(msg, "bgr8")->image;
            if (frame.empty()) {
                RCLCPP_WARN_THROTTLE(logger_, *this->get_clock(), 1000, "Received empty image");
                return;
            }

            cv::Mat hsv, binary;
            cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);
            cv::inRange(hsv,
                        cv::Scalar(lower_h_, lower_s_, lower_v_),
                        cv::Scalar(upper_h_, upper_s_, upper_v_),
                        binary);

            static cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
            cv::morphologyEx(binary, binary, cv::MORPH_OPEN, kernel);
            cv::morphologyEx(binary, binary, cv::MORPH_CLOSE, kernel);

            cv::Mat display;
            cv::cvtColor(binary, display, cv::COLOR_GRAY2BGR);
            display.setTo(cv::Scalar(0, 255, 0), binary);

            std::string info = cv::format("H:%d-%d S:%d-%d V:%d-%d",
                lower_h_, upper_h_, lower_s_, upper_s_, lower_v_, upper_v_);
            cv::putText(display, info, cv::Point(10, 30),
                        cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 255), 2);

            cv::imshow("Color Tuner", display);
            cv::waitKey(1);
        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR(logger_, "cv_bridge error: %s", e.what());
        } catch (const cv::Exception& e) {
            RCLCPP_ERROR(logger_, "OpenCV error: %s", e.what());
        }
    }

    rcl_interfaces::msg::SetParametersResult param_callback(const std::vector<rclcpp::Parameter>& params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        for (const auto& p : params) {
            if (p.get_name() == "L_H") lower_h_ = static_cast<int>(p.as_int());
            else if (p.get_name() == "L_S") lower_s_ = static_cast<int>(p.as_int());
            else if (p.get_name() == "L_V") lower_v_ = static_cast<int>(p.as_int());
            else if (p.get_name() == "U_H") upper_h_ = static_cast<int>(p.as_int());
            else if (p.get_name() == "U_S") upper_s_ = static_cast<int>(p.as_int());
            else if (p.get_name() == "U_V") upper_v_ = static_cast<int>(p.as_int());
            else {
                result.successful = false;
                result.reason = "Unknown parameter: " + p.get_name();
            }
        }

        RCLCPP_INFO(logger_, "HSV updated: [%d,%d,%d] - [%d,%d,%d]",
                    lower_h_, lower_s_, lower_v_, upper_h_, upper_s_, upper_v_);
        return result;
    }

    rclcpp::Logger logger_;

    std::string subscribed_topic_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;

    int lower_h_, lower_s_, lower_v_;
    int upper_h_, upper_s_, upper_v_;

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
};

} // namespace rmcs_dart_guidance

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_dart_guidance::ColorTunerComponent, rmcs_executor::Component)