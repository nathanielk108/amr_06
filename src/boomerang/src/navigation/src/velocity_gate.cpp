#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using geometry_msgs::msg::Twist;
using geometry_msgs::msg::PoseStamped;
using sensor_msgs::msg::LaserScan;
using std_msgs::msg::String;

class VelocityGate : public rclcpp::Node {
public:
  VelocityGate() : Node("velocity_gate") {
    pub_ = create_publisher<Twist>("cmd_vel", 10);
    state_sub_ = create_subscription<String>("mission_state",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](const String &msg) {
          auto now = Clock::now();
          if (msg.data != state_ || now - last_state_ > 500ms) {
            state_ = msg.data;
            last_cmd_ = {};
            pub_->publish(Twist{});
          }
          last_state_ = now;
        });
    explore_sub_ = create_subscription<Twist>("exploration_cmd_vel", 1,
        [this](const Twist &msg) { command(msg, "EXPLORATION"); });
    return_sub_ = create_subscription<Twist>("return_cmd_vel", 1,
        [this](const Twist &msg) { command(msg, "RETURN_HOME"); });
    pose_sub_ = create_subscription<PoseStamped>("estimated_pose", rclcpp::SensorDataQoS(),
        [this](const PoseStamped &msg) {
          const auto &p = msg.pose.position;
          if (msg.header.frame_id == "map" && std::isfinite(p.x) && std::isfinite(p.y))
            last_pose_ = Clock::now();
          else
            last_pose_ = {};
        });
    scan_sub_ = create_subscription<LaserScan>("scan", rclcpp::SensorDataQoS(),
        [this](const LaserScan &msg) {
          last_scan_ = msg.ranges.empty() ? Clock::time_point{} : Clock::now();
        });
    timer_ = create_wall_timer(50ms, [this]() {
      auto now = Clock::now();
      if (now - last_state_ > 500ms || now - last_cmd_ > 300ms ||
          now - last_pose_ > 500ms || now - last_scan_ > 500ms ||
          (state_ != "EXPLORATION" && state_ != "RETURN_HOME")) {
        last_cmd_ = {};
        pub_->publish(Twist{});
      } else {
        pub_->publish(cmd_);
      }
    });
  }

private:
  void command(const Twist &msg, const std::string &source) {
    auto now = Clock::now();
    if (state_ != source || now - last_state_ > 500ms) return;
    if (!std::isfinite(msg.linear.x) || !std::isfinite(msg.angular.z)) {
      last_cmd_ = {};
      pub_->publish(Twist{});
      return;
    }
    cmd_ = Twist{};
    cmd_.linear.x = msg.linear.x;
    cmd_.angular.z = msg.angular.z;
    last_cmd_ = now;
  }

  std::string state_ = "IDLE";
  Twist cmd_;
  Clock::time_point last_state_{}, last_cmd_{}, last_pose_{}, last_scan_{};
  rclcpp::Publisher<Twist>::SharedPtr pub_;
  rclcpp::Subscription<String>::SharedPtr state_sub_;
  rclcpp::Subscription<Twist>::SharedPtr explore_sub_, return_sub_;
  rclcpp::Subscription<PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VelocityGate>());
  rclcpp::shutdown();
  return 0;
}
