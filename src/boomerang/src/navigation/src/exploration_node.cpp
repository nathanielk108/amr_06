#include <algorithm>
#include <chrono>
#include <cmath>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;
using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::Twist;

struct Pt { double x, y; };

class ExplorationNode : public rclcpp::Node {
public:
  ExplorationNode() : Node("exploration_node") {
    declare_parameter("max_v", 0.15);
    declare_parameter("max_w", 0.6);
    declare_parameter("forward_only", true);
    declare_parameter("forward_min", 0.0);
    declare_parameter("cone_half_angle_deg", 80.0);
    max_v_ = get_parameter("max_v").as_double();
    max_w_ = get_parameter("max_w").as_double();
    forward_only_ = get_parameter("forward_only").as_bool();
    forward_min_ = get_parameter("forward_min").as_double();
    cone_half_angle_ = get_parameter("cone_half_angle_deg").as_double() * M_PI / 180.0;

    auto latched = rclcpp::QoS(1).reliable().transient_local();
    cmd_pub_ = create_publisher<Twist>("exploration_cmd_vel", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("planned_path", rclcpp::QoS(1).reliable());

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>("/map", latched,
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) { map_ = *m; has_map_ = true; });
    pose_sub_ = create_subscription<PoseStamped>("estimated_pose", rclcpp::SensorDataQoS(),
        [this](PoseStamped::ConstSharedPtr m) {
          const auto &q = m->pose.orientation;
          x_ = m->pose.position.x;
          y_ = m->pose.position.y;
          yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          has_pose_ = true;
        });
    home_sub_ = create_subscription<PoseStamped>("home_pose", latched,
        [this](PoseStamped::ConstSharedPtr m) {
          home_ = {m->pose.position.x, m->pose.position.y};
          const auto &q = m->pose.orientation;
          home_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) { scan_ = *m; });
    state_sub_ = create_subscription<std_msgs::msg::String>("mission_state", latched,
        [this](std_msgs::msg::String::ConstSharedPtr m) { state_ = m->data; });
    blocked_sub_ = create_subscription<std_msgs::msg::Bool>("path_blocked", 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) { path_blocked_ = m->data; });

    timer_ = create_wall_timer(100ms, [this]() { tick(); });
  }

private:
// params
  double max_v_ = 0.15;   // overridden by parameter max_v
  double max_w_ = 0.6;    // overridden by parameter max_w
  bool forward_only_ = true;
  double forward_min_ = 0.0;
  double cone_half_angle_ = 80.0 * M_PI / 180.0;
  static constexpr double kv_ = 0.5;
  static constexpr double kp_ = 1.5; 
  static constexpr double clearance_ = 0.35;
  static constexpr int occupied_ = 50; 
  static constexpr double lookahead_ = 0.35; 
  static constexpr double reach_radius_ = 0.30; 
  static constexpr double blacklist_radius_ = 0.50;
  static constexpr double avoid_range_ = 0.60;    
  static constexpr double k_avoid_ = 2.5;
  static constexpr double stop_distance_ = 0.30; 
  static constexpr int waypoint_step_ = 4; 
  static constexpr double lidar_yaw_ = 1.5707963; 
  static constexpr double lidar_x_ = -0.040;

  // ---- map helpers ----
  int w() const { return map_.info.width; }
  int h() const { return map_.info.height; }
  double res() const { return map_.info.resolution; }
  int cellX(double wx) const { return (int)std::floor((wx - map_.info.origin.position.x) / res()); }
  int cellY(double wy) const { return (int)std::floor((wy - map_.info.origin.position.y) / res()); }
  Pt toWorld(int i) const {
    return {map_.info.origin.position.x + (i % w() + 0.5) * res(),
            map_.info.origin.position.y + (i / w() + 0.5) * res()};
  }
  bool inside(int x, int y) const { return x >= 0 && x < w() && y >= 0 && y < h(); }
  int value(int x, int y) const { return map_.data[y * w() + x]; }
  bool isFree(int x, int y) const { return inside(x, y) && value(x, y) >= 0 && value(x, y) < occupied_; }

  bool isFrontier(int x, int y) const {
    if (!isFree(x, y)) return false;
    int unknown = 0;
    for (int dy = -1; dy <= 1; ++dy)
      for (int dx = -1; dx <= 1; ++dx)
        if (inside(x + dx, y + dy) && value(x + dx, y + dy) < 0) ++unknown;
    return unknown >= 3;
  }

  bool blacklisted(Pt p) const {
    for (const auto &b : blacklist_)
      if (std::hypot(b.x - p.x, b.y - p.y) < blacklist_radius_) return true;
    return false;
  }

  // True if p lies ahead of home (along home's heading) and inside the forward cone.
  bool inForwardZone(Pt p) const {
    if (!forward_only_) return true;
    double dx = p.x - home_.x, dy = p.y - home_.y;
    double f = dx * std::cos(home_yaw_) + dy * std::sin(home_yaw_);   // distance ahead of home
    double l = -dx * std::sin(home_yaw_) + dy * std::cos(home_yaw_);  // sideways offset
    if (f < forward_min_) return false;
    if (std::hypot(dx, dy) < 0.5) return true;  // angle is meaningless right next to home
    return std::atan2(std::fabs(l), f) <= cone_half_angle_;
  }

  double distTo(Pt p) const { return std::hypot(p.x - x_, p.y - y_); }

  std::vector<char> inflate(double radius, int sx, int sy, int gx, int gy) const {
    std::vector<char> blocked(w() * h(), 0);
    int r = (int)std::ceil(radius / res());
    for (int y = 0; y < h(); ++y)
      for (int x = 0; x < w(); ++x) {
        if (value(x, y) < occupied_) continue;
        for (int dy = -r; dy <= r; ++dy)
          for (int dx = -r; dx <= r; ++dx)
            if (dx * dx + dy * dy <= r * r && inside(x + dx, y + dy)) blocked[(y + dy) * w() + x + dx] = 1;
      }
    clearAround(blocked, sx, sy);  
    if (gx >= 0) clearAround(blocked, gx, gy); 
    return blocked;
  }

  void clearAround(std::vector<char> &blocked, int cx, int cy) const {
    int c = (int)(0.4 / res());
    for (int dy = -c; dy <= c; ++dy)
      for (int dx = -c; dx <= c; ++dx)
        if (isFree(cx + dx, cy + dy)) blocked[(cy + dy) * w() + cx + dx] = 0;
  }

  // A* to cell 
  bool search(const std::vector<char> &blocked, int sx, int sy, int gx, int gy, std::vector<Pt> &path) const {
    if (!inside(sx, sy)) return false;
    bool has_goal = gx >= 0;
    int n = w() * h();
    std::vector<double> cost(n, 1e18);
    std::vector<int> parent(n, -1);
    std::vector<char> closed(n, 0);
    typedef std::pair<double, int> Item; 
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;

    int start = sy * w() + sx;
    cost[start] = 0.0;
    open.push(Item(0.0, start));

    while (!open.empty()) {
      int cur = open.top().second;
      open.pop();
      if (closed[cur]) continue;
      closed[cur] = 1;
      int cx = cur % w(), cy = cur / w();

      bool done;
      if (has_goal) done = (cx == gx && cy == gy);
      else done = cost[cur] * res() > 0.3 && isFrontier(cx, cy) && !blacklisted(toWorld(cur)) &&
                       inForwardZone(toWorld(cur));
      if (done) {
        path.clear();
        for (int c = cur; c != -1; c = parent[c]) path.push_back(toWorld(c));
        std::reverse(path.begin(), path.end());
        return true;
      }

      for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx) {
          int nx = cx + dx, ny = cy + dy;
          if ((dx == 0 && dy == 0) || !inside(nx, ny)) continue;
          int ni = ny * w() + nx;
          bool is_goal = has_goal && nx == gx && ny == gy;
          if (!is_goal && (!isFree(nx, ny) || blocked[ni])) continue;
          double t = cost[cur] + ((dx != 0 && dy != 0) ? 1.41421356 : 1.0);
          if (t >= cost[ni]) continue;
          cost[ni] = t;
          parent[ni] = cur;
          double heuristic = has_goal ? std::hypot(double(gx - nx), double(gy - ny)) : 0.0;
          open.push(Item(t + heuristic, ni));
        }
    }
    return false;
  }

  void tick() {
    ++ticks_;
    if (state_ != "RETURN_HOME") {  // forget everything about the return trip
      have_route_ = false;
      return_ticks_ = 0;
      path_blocked_ = false;
    }
    if (state_ != "EXPLORATION") {  // forget everything about exploring
      has_target_ = false;
      waypoints_.clear();
      blacklist_.clear();
      last_plan_tick_ = -10;
    }
    if (!has_map_ || !has_pose_) return;

    if (state_ == "EXPLORATION") explore();
    else if (state_ == "RETURN_HOME") returnHome();
  }

  // ---- exploration ----
  void explore() {
    if (ticks_ - last_plan_tick_ >= 10) {  // replan once per second
      last_plan_tick_ = ticks_;
      chooseWaypoints();
    }
    if (waypoints_.empty()) { 
      publishCmd(0.0, 0.0);
      return;
    }
    drive();
  }

  void chooseWaypoints() {
    int sx = cellX(x_), sy = cellY(y_);
    auto blocked = inflate(clearance_, sx, sy, -1, -1);

    if (has_target_) {
      if (distTo(target_) < reach_radius_) { 
        blacklist_.push_back(target_);
        has_target_ = false;
      } else if (!isFrontier(cellX(target_.x), cellY(target_.y))) { 
        has_target_ = false;
      }
    }

    if (has_target_) {
      if (search(blocked, sx, sy, cellX(target_.x), cellY(target_.y), waypoints_)) return;
      blacklist_.push_back(target_);  
      has_target_ = false;
    }

    if (search(blocked, sx, sy, -1, -1, waypoints_)) {
      target_ = waypoints_.back();
      has_target_ = true;
    } else {
      waypoints_.clear();
    }
  }

  // Distance to the closest LiDAR 
  double closestPoint(double &px, double &py) const {
    double dmin = 1e9;
    for (size_t i = 0; i < scan_.ranges.size(); ++i) {
      double r = scan_.ranges[i];
      if (!std::isfinite(r) || r < scan_.range_min || r > scan_.range_max) continue;
      double a = scan_.angle_min + i * scan_.angle_increment + lidar_yaw_;
      double bx = lidar_x_ + r * std::cos(a);
      double by = r * std::sin(a);
      double d = std::hypot(bx, by);
      if (d < dmin) {
        dmin = d;
        px = bx;
        py = by;
      }
    }
    return dmin;
  }

  void drive() {
    Pt wp = waypoints_.back();
    for (const auto &p : waypoints_)
      if (distTo(p) >= lookahead_) { wp = p; break; }

    // direction to waypoint
    double len = std::max(distTo(wp), 1e-6);
    double hx = (wp.x - x_) / len;
    double hy = (wp.y - y_) / len;

    // push away from the closest wall point
    double px = 0.0, py = 0.0;
    double dmin = closestPoint(px, py);
    if (dmin < avoid_range_) {
      double weight = (avoid_range_ - dmin) / avoid_range_;
      double ax = -(std::cos(yaw_) * px - std::sin(yaw_) * py) / dmin;
      double ay = -(std::sin(yaw_) * px + std::cos(yaw_) * py) / dmin;
      hx += k_avoid_ * weight * ax;
      hy += k_avoid_ * weight * ay;
    }

    double error = std::atan2(hy, hx) - yaw_;
    error = std::atan2(std::sin(error), std::cos(error)); 

    double v = std::min(max_v_, kv_ * distTo(waypoints_.back())) * std::max(0.0, std::cos(error));
    if (dmin < stop_distance_) v = 0.0;  // too close
    publishCmd(v, kp_ * error);
  }

  void publishCmd(double v, double wz) {
    Twist cmd;
    cmd.linear.x = v;
    cmd.angular.z = std::clamp(wz, -max_w_, max_w_);
    cmd_pub_->publish(cmd);
  }

  // Plan to home, trying the widest wall margin
  bool planHome(std::vector<Pt> &path) const {
    int sx = cellX(x_), sy = cellY(y_), gx = cellX(home_.x), gy = cellY(home_.y);
    for (double margin : {0.40, clearance_, 0.32}) {
      if (search(inflate(margin, sx, sy, gx, gy), sx, sy, gx, gy, path)) {
        path.back() = home_;  // end exactly on home
        return true;
      }
    }
    return false;
  }

  void returnHome() {
    if (++return_ticks_ < 3) return;  // let path_controller see the state change first
    bool need_plan = !have_route_ || (path_blocked_ && ticks_ - last_replan_tick_ >= 20);
    if (need_plan) {
      last_replan_tick_ = ticks_;
      std::vector<Pt> path;
      if (planHome(path)) {
        route_ = path;
        have_route_ = true;
      }
      if (!have_route_) return;
    } else if (ticks_ % 10 != 0) {
      return; 
    }
    publishPath();
  }

  void publishPath() {
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    int64_t stamp = std::max<int64_t>(now().nanoseconds(), last_path_ns_ + 1);  
    last_path_ns_ = stamp;
    path.header.stamp = rclcpp::Time(stamp);

    for (size_t i = 0; i < route_.size(); ++i) {
      bool last = (i + 1 == route_.size());
      if (i % waypoint_step_ != 0 && !last) continue; 
      PoseStamped p;
      p.header = path.header;
      p.pose.position.x = route_[i].x;
      p.pose.position.y = route_[i].y;
      p.pose.orientation.w = 1.0;
      path.poses.push_back(p);
    }
    path_pub_->publish(path);
  }

  //data 
  nav_msgs::msg::OccupancyGrid map_;
  sensor_msgs::msg::LaserScan scan_;
  std::string state_ = "IDLE";
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
  Pt home_{0.0, 0.0}, target_{0.0, 0.0};
  double home_yaw_ = 0.0;
  std::vector<Pt> waypoints_, route_, blacklist_;
  bool has_map_ = false, has_pose_ = false, has_target_ = false;
  bool have_route_ = false, path_blocked_ = false;
  int ticks_ = 0, return_ticks_ = 0, last_plan_tick_ = -10, last_replan_tick_ = -100;
  int64_t last_path_ns_ = 0;

  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<PoseStamped>::SharedPtr pose_sub_, home_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr blocked_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ExplorationNode>());
  rclcpp::shutdown();
  return 0;
}
