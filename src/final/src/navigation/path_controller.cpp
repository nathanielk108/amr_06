#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <functional>
#include <stdexcept>
#include <cstdint>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::Twist;
using nav_msgs::msg::Path;
using std_msgs::msg::Bool;
using std_msgs::msg::String;

class PathController : public rclcpp::Node {
public:
  PathController() : Node("path_controller") {
    kp_ = declare_parameter("kp", 1.5);
    kv_ = declare_parameter("kv", 0.5);
    max_v_ = declare_parameter("max_velocity", 0.2);
    max_w_ = declare_parameter("max_angular_velocity", 1.0);
    margin_ = declare_parameter("waypoint_margin", 0.08);
    stop_distance_ = declare_parameter("stop_distance", 0.35);
    slow_distance_ = declare_parameter("slowdown_distance", 0.80);
    corridor_ = declare_parameter("corridor_half_width", 0.25);
    rotation_clearance_ = declare_parameter("rotation_clearance", 0.30);
    frame_ = declare_parameter<std::string>("global_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "");
    if (!(kp_ > 0 && kv_ > 0 && max_v_ > 0 && max_w_ > 0 && margin_ > 0 &&
          rotation_clearance_ > 0 && corridor_ > 0 && stop_distance_ > 0 && slow_distance_ > stop_distance_)) {
      throw std::invalid_argument("Invalid controller parameters");
    }
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    cmd_pub_ = create_publisher<Twist>("cmd_vel", 10);
    complete_pub_ = create_publisher<Bool>("path_complete", 10);
    blocked_pub_ = create_publisher<Bool>("path_blocked", 10);
    pose_sub_ = create_subscription<PoseStamped>("estimated_pose", rclcpp::SensorDataQoS(),
        [this](PoseStamped::ConstSharedPtr m) { pose_callback(*m); });
    // Odometry is used only to discover the base frame, not as global pose feedback.
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("odom", rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          if (base_frame_.empty()) base_frame_ = m->child_frame_id;
        });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) { scan_callback(*m); });
    state_sub_ = create_subscription<String>("mission_state", rclcpp::QoS(1).reliable().transient_local(),
        [this](String::ConstSharedPtr m) { state_callback(m->data); });
    path_sub_ = create_subscription<Path>("planned_path", 10,
        [this](Path::ConstSharedPtr m) { path_callback(*m); });
    timer_ = create_wall_timer(100ms, [this]() { control_loop(); });
  }

private:
  double kp_, kv_, max_v_, max_w_, margin_, stop_distance_, slow_distance_, corridor_, rotation_clearance_;
  std::string frame_, base_frame_, state_ = "IDLE";
  double x_ = 0, y_ = 0, yaw_ = 0;
  double front_ = 0, nearest_ = 0;
  bool pose_ok_ = false, scan_ok_ = false, active_ = false, complete_ = false;
  Clock::time_point last_pose_, last_scan_, last_state_;
  bool state_received_ = false;
  int64_t state_stamp_ns_ = 0, last_path_ns_ = -1;
  Path path_;
  size_t index_ = 0;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<Bool>::SharedPtr complete_pub_, blocked_pub_;
  rclcpp::Subscription<PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<String>::SharedPtr state_sub_;
  rclcpp::Subscription<Path>::SharedPtr path_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool moving_state() const { return state_ == "EXPLORATION" || state_ == "RETURN_HOME"; }
  void status(bool blocked) {
    Bool m; m.data = complete_; complete_pub_->publish(m);
    m.data = blocked; blocked_pub_->publish(m);
  }
  void stop(bool blocked = false) { cmd_pub_->publish(Twist{}); status(blocked); }
  void state_callback(const std::string &s) {
    state_received_ = true; last_state_ = Clock::now();
    if (s == state_) return;
    state_ = s;
    state_stamp_ns_ = now().nanoseconds();
    last_path_ns_ = -1;
    active_ = complete_ = false;
    index_ = 0; path_ = Path{};
    stop();
    RCLCPP_INFO(get_logger(), "Mission state: %s; waiting for a fresh path", s.c_str());
  }
  void pose_callback(const PoseStamped &m) {
    pose_ok_ = false;
    if (m.header.frame_id != frame_) return;
    const auto &p = m.pose.position; const auto &q = m.pose.orientation;
    double n = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(n) || n < 1e-6) return;
    x_ = p.x; y_ = p.y;
    double a=q.x/n, b=q.y/n, c=q.z/n, d=q.w/n;
    yaw_ = std::atan2(2*(d*c+a*b), 1-2*(b*b+c*c));
    last_pose_ = Clock::now(); pose_ok_ = true;
  }
  void path_callback(const Path &m) {
    if (!moving_state()) return;
    // Planner must stamp each new route with its current ROS time after seeing mission_state.
    int64_t stamp = rclcpp::Time(m.header.stamp).nanoseconds();
    if (stamp <= 0 || stamp < state_stamp_ns_ || stamp <= last_path_ns_) return;
    if (m.header.frame_id != frame_) { active_ = complete_ = false; stop(); return; }
    for (const auto &p : m.poses) {
      if ((!p.header.frame_id.empty() && p.header.frame_id != frame_) ||
          !std::isfinite(p.pose.position.x) || !std::isfinite(p.pose.position.y)) {
        active_ = complete_ = false; stop(); return;
      }
    }
    last_path_ns_ = stamp;
    // Repeated identical active paths do not reset waypoint progress.
    if ((active_ || complete_) && m.poses.size() == path_.poses.size()) {
      bool same = true;
      for (size_t i=0; i<m.poses.size(); ++i) {
        const auto &a=m.poses[i].pose.position, &b=path_.poses[i].pose.position;
        if (std::hypot(a.x-b.x,a.y-b.y) > 1e-6) { same=false; break; }
      }
      if (same) return;
    }
    path_ = m; index_ = 0; complete_ = false; active_ = !m.poses.empty();
    stop();
    RCLCPP_INFO(get_logger(), "Accepted %zu waypoints", m.poses.size());
  }
  void scan_callback(const sensor_msgs::msg::LaserScan &m) {
    scan_ok_ = false;
    if (base_frame_.empty() || m.header.frame_id.empty() || m.ranges.empty() ||
        !std::isfinite(m.angle_min) || !std::isfinite(m.angle_increment) ||
        !std::isfinite(m.range_min) || !std::isfinite(m.range_max) || m.range_min < 0 ||
        m.range_max < slow_distance_ || std::abs(m.angle_increment)*m.ranges.size() < 5.5) return;
    tf2::Transform tf;
    try {
      auto t = tf_buffer_->lookupTransform(base_frame_, m.header.frame_id, tf2::TimePointZero);
      const auto &q=t.transform.rotation; const auto &p=t.transform.translation;
      tf = tf2::Transform(tf2::Quaternion(q.x,q.y,q.z,q.w), tf2::Vector3(p.x,p.y,p.z));
    } catch (const tf2::TransformException &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Scan TF unavailable: %s", e.what());
      return;
    }
    double front=std::numeric_limits<double>::infinity(), nearest=front;
    size_t valid=0, front_rays=0, valid_front=0;
    for (size_t i=0; i<m.ranges.size(); ++i) {
      double r=m.ranges[i], a=m.angle_min+i*m.angle_increment;
      tf2::Vector3 ray(std::cos(a),std::sin(a),0);
      auto direction=tf.getBasis()*ray;
      bool forward=direction.x()>0 && std::abs(direction.y())<=direction.x();
      if (forward) ++front_rays;
      if (std::isinf(r)) {
        ++valid; if (forward) ++valid_front;
        if (r<0) { nearest=0; front=0; }
        continue;
      }
      if (!std::isfinite(r) || r>m.range_max) continue;
      if (r<m.range_min) { nearest=0; front=0; ++valid; if(forward) ++valid_front; continue; }
      ++valid; if (forward) ++valid_front;
      auto p=tf*(ray*r);
      nearest=std::min(nearest,std::hypot(p.x(),p.y()));
      if (p.x()>0 && std::abs(p.y())<=corridor_) front=std::min(front,p.x());
    }
    if (valid < 0.7*m.ranges.size() || front_rays==0 || valid_front < 0.7*front_rays) return;
    front_=front; nearest_=nearest; last_scan_=Clock::now(); scan_ok_=true;
  }
  void control_loop() {
    if (!state_received_ || Clock::now()-last_state_>1000ms) {
      active_=complete_=false; stop(); return;
    }
    if (!moving_state() || !active_) { stop(); return; }
    if (!pose_ok_ || !scan_ok_ || Clock::now()-last_pose_>500ms || Clock::now()-last_scan_>500ms) {
      stop(); return;
    }
    while (index_ < path_.poses.size()) {
      const auto &g=path_.poses[index_].pose.position;
      if (std::hypot(g.x-x_,g.y-y_)>=margin_) break;
      ++index_;
    }
    if (index_ == path_.poses.size()) {
      active_=false; complete_=true; stop(); RCLCPP_INFO(get_logger(), "Path complete"); return;
    }
    if (nearest_<=rotation_clearance_) { stop(true); return; }
    const auto &g=path_.poses[index_].pose.position;
    double dx=g.x-x_, dy=g.y-y_, distance=std::hypot(dx,dy);
    double e=std::atan2(dy,dx)-yaw_;
    e=std::atan2(std::sin(e),std::cos(e));
    double v=std::min(kv_*distance,max_v_)*std::max(0.0,std::cos(e));
    double w=std::clamp(kp_*e,-max_w_,max_w_);
    // Turn in place for large heading errors, or when the front corridor is blocked
    // but the waypoint is substantially off-axis and the rotation footprint is clear.
    if (std::abs(e)>0.65) v=0;
    if (front_<=stop_distance_) {
      if (std::abs(e)>0.45) { Twist m; m.angular.z=w; cmd_pub_->publish(m); status(false); }
      else stop(true);
      return;
    }
    v*=std::clamp((front_-stop_distance_)/(slow_distance_-stop_distance_),0.0,1.0);
    Twist cmd; cmd.linear.x=v; cmd.angular.z=w;
    cmd_pub_->publish(cmd); status(false);
  }
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<PathController>());
  rclcpp::shutdown();
  return 0;
}
