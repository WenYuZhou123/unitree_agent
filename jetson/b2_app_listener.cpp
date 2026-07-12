#include <array>
#include <cstdlib>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

class B2AppListener final : public rclcpp::Node {
 public:
  B2AppListener() : Node("b2_app_listener") {
    for (int command = 1; command <= 6; ++command) {
      const auto name = "command_" + std::to_string(command);
      commands_[command] = declare_parameter<std::string>(name, "");
    }
    subscription_ = create_subscription<std_msgs::msg::Int32>(
        "/app_publish", 10,
        std::bind(&B2AppListener::on_command, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "Listening on /app_publish for commands 1..6");
  }

 private:
  std::array<std::string, 7> commands_{};
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscription_;

  void on_command(const std_msgs::msg::Int32::SharedPtr message) {
    const int command = message->data;
    if (command < 1 || command > 6) {
      RCLCPP_WARN(get_logger(), "Rejected unsupported command: %d", command);
      return;
    }
    const auto& program = commands_[command];
    if (program.empty()) {
      RCLCPP_ERROR(get_logger(), "Command %d has no configured host action", command);
      return;
    }
    RCLCPP_INFO(get_logger(), "Executing configured action for command %d", command);
    const int result = std::system(program.c_str());
    if (result != 0) {
      RCLCPP_ERROR(get_logger(), "Command %d failed with code %d", command, result);
    }
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<B2AppListener>());
  rclcpp::shutdown();
  return 0;
}
