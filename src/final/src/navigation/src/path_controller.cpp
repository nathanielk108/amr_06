#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <functional>
#include <stdexcept>
#include <cstdint>
#include <vector>
#include <utility>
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

// Pure control math: no ROS dependencies.
namespace navigation_math {
struct Point { double x, y; };
struct Command { double v, w; };

// Only compare stamps from the same input stream, never with our wall clock.
// The steady-clock receipt watchdog separately detects missing updates.
bool newer_stamp(int64_t stamp, int64_t previous) {
  return stamp > 0 && stamp > previous;
}

// Speed is governed by the remaining route, not each intermediate target.
Command tracking(double remaining_distance, double error, double kv, double kp,
                 double max_v, double max_w, double enter, double exit,
                 bool &turning) {
  if (std::abs(error) >= enter) turning = true;
  else if (std::abs(error) <= exit) turning = false;
  return {turning ? 0.0 : std::min(kv*remaining_distance,max_v)*std::max(0.0,std::cos(error)),
          std::clamp(kp*error,-max_w,max_w)};
}

// Conservative circular footprint swept along a constant-twist prediction.
// Extra half-step padding covers the gap between sampled centers.
bool swept_clear(const std::vector<Point>& points, Command c,
                 double horizon, double radius) {
  constexpr int steps = 12;
  const double pad = std::abs(c.v)*horizon/(2.0*steps);
  for (int i=0; i<=steps; ++i) {
    const double t = horizon*i/steps;
    double x, y;
    if (std::abs(c.w)<1e-6) { x=c.v*t; y=0.0; }
    else { x=c.v/c.w*std::sin(c.w*t); y=c.v/c.w*(1-std::cos(c.w*t)); }
    for (const auto &p: points) {
      if (std::hypot(p.x-x,p.y-y)<=radius+pad) return false;
    }
  }
  return true;
}
// Choose a turn direction using clearance along candidate headings. All
// obstacle points are in the base frame, including the measured LiDAR yaw.
double heading_clearance(const std::vector<Point>& points, double angle,
                         double corridor, double cap) {
  double clearance = cap;
  const double c = std::cos(angle), s = std::sin(angle);
  for (const auto& p : points) {
    const double x = c*p.x+s*p.y, y = -s*p.x+c*p.y;
    if (x > 0 && std::abs(y) <= corridor) clearance = std::min(clearance,x);
  }
  return clearance;
}
}  // namespace navigation_math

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
    turn_enter_ = declare_parameter("turn_enter_angle", 0.65);
    turn_exit_ = declare_parameter("turn_exit_angle", 0.35);
    prediction_ = declare_parameter("collision_prediction_seconds", 1.0);
    explore_v_ = declare_parameter("exploration_velocity", 0.20);
    explore_w_ = declare_parameter("exploration_turn_velocity", 0.65);
    explore_release_ = declare_parameter("exploration_clear_distance", 0.60);
    frame_ = declare_parameter<std::string>("global_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "");
    // Explicit alternative to TF for the measured, rigid TTB06 LiDAR mount.
    // Do not apply both transforms: fixed mode replaces the TF lookup.
    fixed_lidar_transform_ = declare_parameter("fixed_lidar_transform", false);
    if (fixed_lidar_transform_) {
      if (base_frame_.empty()) base_frame_ = "base_link";
      if (base_frame_ != "base_link") {
        throw std::invalid_argument("Fixed LiDAR transform requires base_link");
      }
      RCLCPP_WARN(get_logger(), "Fixed LiDAR transform enabled: base_link <- rplidar_link, yaw=+90 deg, offset=(-0.040, 0.000, 0.193) m; verify mount before motion");
    }
    for (double x : {kp_, kv_, max_v_, max_w_, margin_, stop_distance_, slow_distance_,
                     corridor_, rotation_clearance_, turn_enter_, turn_exit_, prediction_, explore_v_, explore_w_, explore_release_}) {
      if (!std::isfinite(x)) throw std::invalid_argument("Nonfinite controller parameter");
    }
    if (!(turn_exit_ > 0 && turn_enter_ > turn_exit_ && turn_enter_ < 1.57 &&
          prediction_ > 0 && explore_v_ > 0 && explore_w_ > 0 &&
          explore_release_ > stop_distance_ && explore_release_ <= slow_distance_ &&
          kp_ > 0 && kv_ > 0 && max_v_ > 0 && max_w_ > 0 && margin_ > 0 &&
          rotation_clearance_ > 0 && corridor_ > 0 && stop_distance_ > 0 && slow_distance_ > stop_distance_)) {
      throw std::invalid_argument("Invalid controller parameters");
    }
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    cmd_pub_ = create_publisher<Twist>("cmd_vel", 10);
    complete_pub_ = create_publisher<Bool>("path_complete", 10);
    blocked_pub_ = create_publisher<Bool>("path_blocked", 10);
    pose_sub_ = create_subscription<PoseStamped>("estimated_pose", rclcpp::SensorDataQoS().keep_last(1),
        [this](PoseStamped::ConstSharedPtr m) { pose_callback(*m); });
    // Odometry is used only to discover the base frame, not as global pose feedback.
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("odom", rclcpp::SensorDataQoS().keep_last(1),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          if (base_frame_.empty()) base_frame_ = m->child_frame_id;
        });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) { scan_callback(*m); });
    state_sub_ = create_subscription<String>("mission_state", rclcpp::QoS(1).reliable().transient_local(),
        [this](String::ConstSharedPtr m) { state_callback(m->data); });
    path_sub_ = create_subscription<Path>("planned_path", rclcpp::QoS(1).reliable(),
        [this](Path::ConstSharedPtr m) { path_callback(*m); });
    timer_ = create_wall_timer(100ms, [this]() { control_loop(); });
    RCLCPP_INFO(get_logger(), "Controller ready: source stamp ordering + 500 ms local receipt watchdogs; no cross-clock age checks");
  }

private:
  double kp_, kv_, max_v_, max_w_, margin_, stop_distance_, slow_distance_, corridor_, rotation_clearance_;
  double turn_enter_, turn_exit_, prediction_;
  bool turning_ = false;
  double explore_v_, explore_w_, explore_release_;
  bool exploring_turn_ = false;
  int explore_direction_ = 1;
  int next_tie_direction_ = 1;
  Clock::time_point explore_turn_start_{};
  bool fixed_lidar_transform_ = false;
  int64_t pose_stamp_ = 0, scan_stamp_ = 0;
  std::vector<navigation_math::Point> obstacle_points_;
  std::string frame_, base_frame_, state_ = "IDLE";
  double x_ = 0, y_ = 0, yaw_ = 0;
  double front_ = 0, nearest_ = 0;
  bool pose_ok_ = false, scan_ok_ = false, active_ = false, complete_ = false;
  Clock::time_point last_pose_, last_scan_, last_state_;
  bool state_received_ = false;
  int64_t last_path_ns_ = 0;
  Path path_;
  // Length from each waypoint to the final waypoint along the supplied path.
  std::vector<double> suffix_length_;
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
    // Preserve the planner's high-water stamp across state transitions.
    // The planner must issue a new route after observing the new state.
    active_ = complete_ = false;
    index_ = 0; turning_ = false; exploring_turn_ = false; path_ = Path{}; suffix_length_.clear();
    stop();
    RCLCPP_INFO(get_logger(), "Mission state: %s (%s)", s.c_str(),
      s == "EXPLORATION" ? "reactive wandering" :
      s == "RETURN_HOME" ? "waiting for a fresh return path" : "stationary");
  }
  void pose_callback(const PoseStamped &m) {
    const auto received = Clock::now();
    const int64_t stamp = static_cast<int64_t>(m.header.stamp.sec)*1000000000LL + m.header.stamp.nanosec;
    if (!navigation_math::newer_stamp(stamp, pose_stamp_)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Pose stamp zero, duplicate or out of order; ignoring update");
      return;
    }
    pose_stamp_ = stamp;
    pose_ok_ = false;
    if (m.header.frame_id != frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "Pose frame mismatch: got %s expected %s", m.header.frame_id.c_str(), frame_.c_str());
      return;
    }
    const auto &p = m.pose.position; const auto &q = m.pose.orientation;
    double n = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(n) || n < 1e-6) return;
    x_ = p.x; y_ = p.y;
    double a=q.x/n, b=q.y/n, c=q.z/n, d=q.w/n;
    yaw_ = std::atan2(2*(d*c+a*b), 1-2*(b*b+c*c));
    last_pose_ = received; pose_ok_ = true;
    RCLCPP_INFO_ONCE(get_logger(), "Pose accepted (source order; local receipt watchdog)");
  }
  void path_callback(const Path &m) {
    // Source order only. A mission transition clears the active path; planner
    // must send a newly stamped path for the new state. Path lacks a mission ID.
    int64_t stamp = static_cast<int64_t>(m.header.stamp.sec)*1000000000LL + m.header.stamp.nanosec;
    if (!navigation_math::newer_stamp(stamp, last_path_ns_)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Path stamp zero, duplicate or out of order; planner should publish a newly stamped route");
      return;
    }
    last_path_ns_ = stamp;
    if (state_ != "RETURN_HOME") return;
    if (m.header.frame_id != frame_) { active_ = complete_ = false; stop(); return; }
    for (const auto &p : m.poses) {
      if ((!p.header.frame_id.empty() && p.header.frame_id != frame_) ||
          !std::isfinite(p.pose.position.x) || !std::isfinite(p.pose.position.y)) {
        active_ = complete_ = false; stop(); return;
      }
    }
    // Repeated identical active paths do not reset waypoint progress.
    if ((active_ || complete_) && m.poses.size() == path_.poses.size()) {
      bool same = true;
      for (size_t i=0; i<m.poses.size(); ++i) {
        const auto &a=m.poses[i].pose.position, &b=path_.poses[i].pose.position;
        if (std::hypot(a.x-b.x,a.y-b.y) > 1e-6) { same=false; break; }
      }
      if (same) return;
    }
    path_ = m; index_ = 0; turning_ = false; complete_ = false; active_ = !m.poses.empty();
    suffix_length_.assign(path_.poses.size(), 0.0);
    for (size_t i=path_.poses.size(); i>1; --i) {
      const auto &a=path_.poses[i-2].pose.position;
      const auto &b=path_.poses[i-1].pose.position;
      suffix_length_[i-2]=suffix_length_[i-1]+std::hypot(a.x-b.x,a.y-b.y);
    }
    stop();
    RCLCPP_INFO(get_logger(), "Accepted %zu waypoints (continuous cruise, final approach slowdown)", m.poses.size());
  }
  void scan_callback(const sensor_msgs::msg::LaserScan &m) {
    const auto received = Clock::now();
    const int64_t stamp = static_cast<int64_t>(m.header.stamp.sec)*1000000000LL + m.header.stamp.nanosec;
    if (!navigation_math::newer_stamp(stamp, scan_stamp_)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Scan stamp zero, duplicate or out of order; ignoring update");
      return;
    }
    scan_stamp_ = stamp;
    scan_ok_ = false;
    if (base_frame_.empty() || m.header.frame_id.empty() || m.ranges.empty() ||
        !std::isfinite(m.angle_min) || !std::isfinite(m.angle_increment) ||
        !std::isfinite(m.range_min) || !std::isfinite(m.range_max) || m.range_min < 0 ||
        m.range_max < slow_distance_ || std::abs(m.angle_increment)*m.ranges.size() < 5.5) return;
    tf2::Transform tf;
    if (fixed_lidar_transform_) {
      if (base_frame_ != "base_link" || m.header.frame_id != "rplidar_link") {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Fixed LiDAR frame mismatch: %s <- %s; scan rejected",
          base_frame_.c_str(), m.header.frame_id.c_str());
        return;
      }
      // Measured +90 degree yaw: (x,y) maps to (-y,x), then translate.
      constexpr double half_sqrt2 = 0.7071067811865475244;
      tf = tf2::Transform(tf2::Quaternion(0.0, 0.0, half_sqrt2, half_sqrt2),
                         tf2::Vector3(-0.040, 0.0, 0.193));
    } else {
      try {
        auto t = tf_buffer_->lookupTransform(base_frame_, m.header.frame_id, tf2::TimePointZero);
        const auto &q=t.transform.rotation; const auto &p=t.transform.translation;
        tf = tf2::Transform(tf2::Quaternion(q.x,q.y,q.z,q.w), tf2::Vector3(p.x,p.y,p.z));
      } catch (const tf2::TransformException &e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Scan TF unavailable: %s", e.what());
        return;
      }
    }
    double front=std::numeric_limits<double>::infinity(), nearest=front;
    size_t valid=0, front_rays=0, valid_front=0;
    size_t negative_inf=0, below_min=0, positive_inf=0, other_invalid=0;
    size_t closest_index=0;
    double closest_raw=std::numeric_limits<double>::quiet_NaN();
    double closest_x=closest_raw, closest_y=closest_raw;
    double closest_valid=std::numeric_limits<double>::infinity();
    std::vector<navigation_math::Point> points;
    points.reserve(m.ranges.size());
    for (size_t i=0; i<m.ranges.size(); ++i) {
      double r=m.ranges[i], a=m.angle_min+i*m.angle_increment;
      tf2::Vector3 ray(std::cos(a),std::sin(a),0);
      auto direction=tf.getBasis()*ray;
      bool forward=direction.x()>0 && std::abs(direction.y())<=direction.x();
      if (forward) ++front_rays;
      if (std::isinf(r)) {
        ++valid; if (forward) ++valid_front;
        if (r<0) { ++negative_inf; nearest=0; front=0; }
        else ++positive_inf;
        continue;
      }
      if (!std::isfinite(r) || r>m.range_max) { ++other_invalid; continue; }
      // LaserScan finite values outside the specified range are invalid.
      // Do not count them as observed free space or synthesize a zero-range hit.
      // Negative infinity above still triggers the conservative close-hit stop.
      if (r<m.range_min) { ++below_min; continue; }
      ++valid; if (forward) ++valid_front;
      auto p=tf*(ray*r);
      points.push_back({p.x(),p.y()});
      const double d=std::hypot(p.x(),p.y());
      if (d < closest_valid) {
        closest_valid=d; closest_index=i; closest_raw=r;
        closest_x=p.x(); closest_y=p.y();
      }
      nearest=std::min(nearest,d);
      if (p.x()>0 && std::abs(p.y())<=corridor_) front=std::min(front,p.x());
    }
    if (valid < 0.7*m.ranges.size() || front_rays==0 || valid_front < 0.7*front_rays) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "Scan rejected: valid=%zu/%zu front_valid=%zu/%zu", valid, m.ranges.size(), valid_front, front_rays);
      return;
    }
    if (below_min > 0 && nearest > rotation_clearance_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
          "LIDAR: discarded %zu below-min invalid rays; coverage=%zu/%zu front=%zu/%zu nearest_valid=%.3f m",
          below_min, valid, m.ranges.size(), valid_front, front_rays, nearest);
    }
    if (nearest <= rotation_clearance_) {
      const auto &origin=tf.getOrigin();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "LIDAR DIAG: nearest=%.3f m below_min=%zu neg_inf=%zu pos_inf=%zu other_invalid=%zu total=%zu range_min=%.3f",
        nearest, below_min, negative_inf, positive_inf, other_invalid, m.ranges.size(), m.range_min);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "LIDAR GEOMETRY: closest_valid=%.3f m ray=%zu raw=%.3f m point=(%.3f, %.3f) tf=(%.3f, %.3f, %.3f) %s <- %s",
        closest_valid, closest_index, closest_raw, closest_x, closest_y,
        origin.x(), origin.y(), origin.z(), base_frame_.c_str(), m.header.frame_id.c_str());
    }
    obstacle_points_=std::move(points);
    front_=front; nearest_=nearest;
    last_scan_=received; scan_ok_=true;
    RCLCPP_INFO_ONCE(get_logger(), "Scan accepted (source order; local receipt watchdog)");
  }
  void explore() {
    // No global route is needed. Still require fresh pose for mapping, and
    // a fresh scan. Never reverse into an unobserved area.
    if (nearest_ <= rotation_clearance_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "STOP: exploration footprint obstructed %.3f m", nearest_);
      stop(true); return;
    }
    const double v = std::min(explore_v_,max_v_) *
        std::clamp((front_-stop_distance_)/(slow_distance_-stop_distance_),0.0,1.0);
    const navigation_math::Command straight{v,0.0};
    const bool forward_clear = front_ > stop_distance_ &&
        navigation_math::swept_clear(obstacle_points_,straight,prediction_,rotation_clearance_);
    const auto now = Clock::now();
    if (exploring_turn_ && forward_clear && front_ >= explore_release_ &&
        now-explore_turn_start_ >= 600ms) {
      exploring_turn_ = false;
    }
    // Turn before reaching the hard stop threshold: proportional slowdown
    // alone could otherwise approach that threshold asymptotically.
    const double turn_distance = 0.5*(stop_distance_+explore_release_);
    if (!exploring_turn_ && (!forward_clear || front_ <= turn_distance)) {
      constexpr double pi = 3.14159265358979323846;
      const auto score = [this](int sign) {
        return navigation_math::heading_clearance(obstacle_points_,sign*pi/4,corridor_,slow_distance_) +
               navigation_math::heading_clearance(obstacle_points_,sign*pi/2,corridor_,slow_distance_);
      };
      const double left = score(1), right = score(-1);
      if (std::abs(left-right) < 0.05) {
        explore_direction_ = next_tie_direction_;
        next_tie_direction_ *= -1;
      } else explore_direction_ = left > right ? 1 : -1;
      exploring_turn_ = true;
      explore_turn_start_ = now;
    }
    navigation_math::Command c = exploring_turn_ ?
        navigation_math::Command{0.0,explore_direction_*std::min(explore_w_,max_w_)} : straight;
    if (!navigation_math::swept_clear(obstacle_points_,c,prediction_,rotation_clearance_)) {
      stop(true); return;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "WANDER: %s front=%.3f m nearest=%.3f m v=%.3f w=%.3f",
      exploring_turn_ ? "turning" : "forward", front_, nearest_, c.v,c.w);
    Twist cmd; cmd.linear.x=c.v; cmd.angular.z=c.w;
    cmd_pub_->publish(cmd); status(false);
  }
  void control_loop() {
    if (!state_received_ || Clock::now()-last_state_>1000ms) {
      if (moving_state()) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "STOP: mission heartbeat missing or older than 1 s");
      active_=complete_=false; turning_=false; exploring_turn_=false; stop(); return;
    }
    if (!moving_state() || (state_ == "RETURN_HOME" && !active_)) {
      if (state_ == "RETURN_HOME" && !complete_) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "STOP: no active path");
      stop(); return;
    }
    const auto current = Clock::now();
    if (!pose_ok_ || !scan_ok_ || current-last_pose_>500ms || current-last_scan_>500ms) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "STOP: sensor watchdog: pose_ok=%d scan_ok=%d pose_age=%.3f s scan_age=%.3f s",
          static_cast<int>(pose_ok_), static_cast<int>(scan_ok_),
          pose_ok_ ? std::chrono::duration<double>(current-last_pose_).count() : -1.0,
          scan_ok_ ? std::chrono::duration<double>(current-last_scan_).count() : -1.0);
      stop(); return;
    }
    if (state_ == "EXPLORATION") { explore(); return; }
    while (index_ < path_.poses.size()) {
      const auto &g=path_.poses[index_].pose.position;
      if (std::hypot(g.x-x_,g.y-y_)>=margin_) break;
      ++index_;
      turning_=false;
    }
    if (index_ == path_.poses.size()) {
      active_=false; complete_=true; stop(); RCLCPP_INFO(get_logger(), "Path complete"); return;
    }
    if (nearest_<=rotation_clearance_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "STOP: nearest obstacle %.3f m", nearest_);
      stop(true); return;
    }
    const auto &g=path_.poses[index_].pose.position;
    double dx=g.x-x_, dy=g.y-y_, distance=std::hypot(dx,dy);
    double e=std::atan2(dy,dx)-yaw_;
    e=std::atan2(std::sin(e),std::cos(e));
    // Keep heading feedback aimed at the current waypoint, but do not brake
    // for every waypoint. Brake only as the remaining route becomes short.
    // Along-path length also prevents early braking on loops near the finish.
    const double remaining_distance=distance+suffix_length_[index_];
    auto c=navigation_math::tracking(remaining_distance,e,kv_,kp_,max_v_,max_w_,
                                      turn_enter_,turn_exit_,turning_);
    // Keep rotation independent of forward-corridor obstruction, provided
    // the circular rotation footprint is clear and heading needs correction.
    if (front_<=stop_distance_) {
      if (turning_) { c.v=0; }
      else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "STOP: forward obstacle %.3f m", front_);
        stop(true); return;
      }
    } else {
      c.v*=std::clamp((front_-stop_distance_)/(slow_distance_-stop_distance_),0.0,1.0);
    }
    if (!navigation_math::swept_clear(obstacle_points_,c,prediction_,rotation_clearance_)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "STOP: predicted footprint collision");
      stop(true); return;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "TRACK: waypoint=%zu/%zu distance=%.3f m remaining=%.3f m heading_error=%.3f rad turning=%d v=%.3f w=%.3f front=%.3f m",
        index_+1, path_.poses.size(), distance, remaining_distance, e, static_cast<int>(turning_), c.v, c.w, front_);
    Twist cmd; cmd.linear.x=c.v; cmd.angular.z=c.w;
    cmd_pub_->publish(cmd); status(false);
  }
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<PathController>());
  rclcpp::shutdown();
  return 0;
}
