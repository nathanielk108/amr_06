#include "fast_slam.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>

using namespace std::placeholders;
using namespace sensor_msgs::msg;
using nav_msgs::msg::Odometry;
using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::PoseArray;
using geometry_msgs::msg::TransformStamped;

class SlamNode : public rclcpp::Node {
public:
  SlamNode() : Node("boomerang_slam") {
    auto scan_topic = declare_parameter<std::string>("scan_topic", "scan");
    auto odom_topic = declare_parameter<std::string>("odom_topic", "odom");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    auto map_topic = declare_parameter<std::string>("map_topic", "/map");
    fixed_lidar_transform_ = declare_parameter<bool>("fixed_lidar_transform", false);
    if (fixed_lidar_transform_)
      RCLCPP_WARN(get_logger(), "Using fixed TTB06 LiDAR mount; verify yaw +90 deg and x=-0.040 m before motion");
    mapping_beams_ = declare_parameter<int>("mapping_beams", 180);
    max_range_ = declare_parameter<double>("max_range", 6.0);
    clear_no_return_ = declare_parameter<bool>("clear_no_return", false);
    double map_rate = declare_parameter<double>("map_publish_rate", 2.0);

    SlamConfig config;
    config.grid.width = declare_parameter<int>("map_width", config.grid.width);
    config.grid.height = declare_parameter<int>("map_height", config.grid.height);
    config.grid.resolution = declare_parameter<double>("resolution", config.grid.resolution);
    config.grid.origin_x = declare_parameter<double>("map_origin_x", config.grid.origin_x);
    config.grid.origin_y = declare_parameter<double>("map_origin_y", config.grid.origin_y);
    config.grid.occupied_log_odds = declare_parameter<double>("occupied_log_odds", config.grid.occupied_log_odds);
    config.grid.free_log_odds = declare_parameter<double>("free_log_odds", config.grid.free_log_odds);
    config.particle_count = declare_parameter<int>("particle_count", config.particle_count);
    config.weighting_beams = declare_parameter<int>("weighting_beams", config.weighting_beams);
    config.min_translation = declare_parameter<double>("min_translation", config.min_translation);
    config.min_rotation = declare_parameter<double>("min_rotation", config.min_rotation);
    config.translation_noise = declare_parameter<double>("translation_noise", config.translation_noise);
    config.rotation_noise = declare_parameter<double>("rotation_noise", config.rotation_noise);
    config.translation_from_rotation = declare_parameter<double>("translation_from_rotation", config.translation_from_rotation);
    config.rotation_from_translation = declare_parameter<double>("rotation_from_translation", config.rotation_from_translation);
    config.sigma_hit = declare_parameter<double>("sigma_hit", config.sigma_hit);
    config.likelihood_floor = declare_parameter<double>("likelihood_floor", config.likelihood_floor);
    config.likelihood_scale = declare_parameter<double>("likelihood_scale", config.likelihood_scale);
    config.resample_threshold = declare_parameter<double>("resample_threshold", config.resample_threshold);
    config.random_seed = declare_parameter<int>("random_seed", config.random_seed);

    if (mapping_beams_ < 1 || !std::isfinite(max_range_) || max_range_ <= 0.0 ||
        !std::isfinite(map_rate) || map_rate <= 0.0 || map_rate > 1000.0 || map_frame_.empty())
      throw std::invalid_argument("Invalid node parameters");
    slam_ = std::make_unique<FastSlam>(config);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    auto latched_qos = rclcpp::QoS(1).reliable().transient_local();
    pub_map_ = create_publisher<OccupancyGridMsg>(map_topic, latched_qos);
    pub_pose_ = create_publisher<PoseStamped>("estimated_pose", 10);
    pub_home_ = create_publisher<PoseStamped>("home_pose", latched_qos);
    pub_particles_ = create_publisher<PoseArray>("particles", 1);

    sub_odometry_ = create_subscription<Odometry>(odom_topic, rclcpp::SensorDataQoS(),
        std::bind(&SlamNode::odometry_callback, this, _1));
    sub_scan_ = create_subscription<LaserScan>(scan_topic, rclcpp::SensorDataQoS(),
        std::bind(&SlamNode::scan_callback, this, _1));

    auto period = std::chrono::duration<double>(1.0 / map_rate);
    map_timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&SlamNode::publish_map, this));
    RCLCPP_INFO(get_logger(), "Waiting for %s, %s and sensor TF", odom_topic.c_str(), scan_topic.c_str());
  }

private:
  using OccupancyGridMsg = nav_msgs::msg::OccupancyGrid;

  struct OdomSample {
    rclcpp::Time stamp;
    Pose pose;
  };

  static geometry_msgs::msg::Quaternion quaternion(double theta) {
    geometry_msgs::msg::Quaternion q;
    q.z = std::sin(theta / 2.0);
    q.w = std::cos(theta / 2.0);
    return q;
  }

  static geometry_msgs::msg::Pose pose_message(const Pose &pose) {
    geometry_msgs::msg::Pose msg;
    msg.position.x = pose.x;
    msg.position.y = pose.y;
    msg.orientation = quaternion(pose.theta);
    return msg;
  }

  void odometry_callback(const Odometry &msg) {
    const auto &q = msg.pose.pose.orientation;
    if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
        !std::isfinite(q.w) || q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w < 1e-12)
      return;
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
    Pose pose = {msg.pose.pose.position.x, msg.pose.pose.position.y, yaw};
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta)) return;
    rclcpp::Time stamp(msg.header.stamp);

    if (msg.header.frame_id.empty() || msg.child_frame_id.empty()) return;
    if (odom_history_.empty()) {
      odom_frame_ = msg.header.frame_id;
      base_frame_ = msg.child_frame_id;
      if (map_frame_ == odom_frame_ || map_frame_ == base_frame_)
        throw std::runtime_error("map_frame must differ from the odometry and robot frames");
    }
    if (msg.header.frame_id != odom_frame_ || msg.child_frame_id != base_frame_) return;
    if (!odom_history_.empty() && stamp <= odom_history_.back().stamp) return;

    odom_history_.push_back({stamp, pose});
    while (odom_history_.size() > 1 && (stamp - odom_history_.front().stamp).seconds() > 5.0)
      odom_history_.pop_front();

    process_scan();
    if (slam_->initialized()) publish_pose(odom_history_.back());
  }

  bool interpolate_odometry(const rclcpp::Time &stamp, Pose &pose) const {
    if (odom_history_.empty() || stamp < odom_history_.front().stamp ||
        stamp > odom_history_.back().stamp) return false;

    auto next = std::lower_bound(odom_history_.begin(), odom_history_.end(), stamp,
        [](const OdomSample &sample, const rclcpp::Time &time) { return sample.stamp < time; });
    if (next->stamp == stamp || next == odom_history_.begin()) {
      pose = next->pose;
      return true;
    }

    const auto &a = *(next - 1);
    const auto &b = *next;
    double fraction = (stamp - a.stamp).seconds() / (b.stamp - a.stamp).seconds();
    pose.x = a.pose.x + fraction * (b.pose.x - a.pose.x);
    pose.y = a.pose.y + fraction * (b.pose.y - a.pose.y);
    pose.theta = wrap(a.pose.theta + fraction * wrap(b.pose.theta - a.pose.theta));
    return true;
  }

  void scan_callback(LaserScan::ConstSharedPtr msg) {
    // Keep one pending scan until odometry brackets its acquisition time.
    if (pending_scan_ && rclcpp::Time(msg->header.stamp) <= rclcpp::Time(pending_scan_->header.stamp)) return;
    pending_scan_ = msg;
    process_scan();
  }

  void process_scan() {
    if (!pending_scan_ || odom_history_.empty()) return;
    rclcpp::Time stamp(pending_scan_->header.stamp);
    if ((have_scan_stamp_ && stamp <= last_scan_stamp_) || stamp < odom_history_.front().stamp) {
      pending_scan_.reset();
      return;
    }

    Pose odom;
    if (!interpolate_odometry(stamp, odom)) return;

    Scan scan;
    if (!convert_scan(*pending_scan_, scan)) return;
    pending_scan_.reset();
    if (scan.beams.empty()) return;

    bool first = !slam_->initialized();
    if (!slam_->update(odom, scan)) return;
    last_scan_stamp_ = stamp;
    have_scan_stamp_ = true;
    map_dirty_ = true;
    map_to_odom_ = slam_->map_to_odom();

    if (first) {
      PoseStamped home;
      home.header.frame_id = map_frame_;
      home.header.stamp = stamp;
      map_load_time_ = stamp;
      home.pose = pose_message({});
      pub_home_->publish(home);
      publish_map();
      RCLCPP_INFO(get_logger(), "SLAM initialized; home is (0, 0, 0) in %s", map_frame_.c_str());
    }
    publish_particles(stamp);
  }

  bool convert_scan(const LaserScan &msg, Scan &scan) {
    tf2::Transform transform;
    transform.setIdentity();
    if (fixed_lidar_transform_) {
      if (base_frame_ != "base_link" || msg.header.frame_id != "rplidar_link") {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Fixed LiDAR frame mismatch: %s <- %s",
            base_frame_.c_str(), msg.header.frame_id.c_str());
        return false;
      }
      constexpr double half_sqrt2 = 0.7071067811865475244;
      transform.setRotation(tf2::Quaternion(0.0, 0.0, half_sqrt2, half_sqrt2));
      transform.setOrigin(tf2::Vector3(-0.040, 0.0, 0.193));
    } else if (msg.header.frame_id != base_frame_) {
      try {
        auto tf = tf_buffer_->lookupTransform(base_frame_, msg.header.frame_id,
            rclcpp::Time(msg.header.stamp), rclcpp::Duration::from_seconds(0.0));
        const auto &q = tf.transform.rotation;
        const auto &t = tf.transform.translation;
        transform.setRotation(tf2::Quaternion(q.x, q.y, q.z, q.w));
        transform.setOrigin(tf2::Vector3(t.x, t.y, t.z));
      } catch (const tf2::TransformException &e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Waiting for LiDAR TF: %s", e.what());
        return false;
      }
    }

    scan.origin_x = transform.getOrigin().x();
    scan.origin_y = transform.getOrigin().y();
    double limit = std::min(max_range_, static_cast<double>(msg.range_max));
    if (!std::isfinite(limit) || !std::isfinite(msg.range_min) ||
        msg.range_min < 0.0 || limit <= msg.range_min) return true;
    if (!std::isfinite(msg.angle_min) || !std::isfinite(msg.angle_increment) ||
        msg.angle_increment == 0.0) return true;

    size_t count = std::min(msg.ranges.size(), static_cast<size_t>(mapping_beams_));
    scan.beams.reserve(count);
    for (size_t j = 0; j < count; ++j) {
      size_t i = j * msg.ranges.size() / count;
      double range = msg.ranges[i];
      if (std::isnan(range) || range < msg.range_min) continue;
      if (std::isinf(range) && !clear_no_return_) continue;
      if (range > msg.range_max && std::isfinite(range)) continue;

      bool hit = std::isfinite(range) && range < msg.range_max && range <= limit;
      range = std::min(range, limit);
      double angle = msg.angle_min + i * msg.angle_increment;
      auto endpoint = transform * tf2::Vector3(range * std::cos(angle), range * std::sin(angle), 0.0);
      scan.beams.push_back({endpoint.x(), endpoint.y(), hit});
    }
    return true;
  }

  void publish_pose(const OdomSample &odom) {
    Pose pose = compose(map_to_odom_, odom.pose);
    PoseStamped msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = odom.stamp;
    msg.pose = pose_message(pose);
    pub_pose_->publish(msg);

    TransformStamped tf;
    tf.header = msg.header;
    tf.child_frame_id = odom_frame_;
    tf.transform.translation.x = map_to_odom_.x;
    tf.transform.translation.y = map_to_odom_.y;
    tf.transform.rotation = quaternion(map_to_odom_.theta);
    tf_broadcaster_->sendTransform(tf);
  }

  void publish_map() {
    if (!map_dirty_) return;
    const auto &map = slam_->best_particle().map;
    const auto &config = map.config();

    OccupancyGridMsg msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = last_scan_stamp_;
    msg.info.map_load_time = map_load_time_;
    msg.info.resolution = config.resolution;
    msg.info.width = config.width;
    msg.info.height = config.height;
    msg.info.origin = pose_message({config.origin_x, config.origin_y, 0.0});
    msg.data = map.occupancy();
    pub_map_->publish(msg);
    map_dirty_ = false;
  }

  void publish_particles(const rclcpp::Time &stamp) {
    PoseArray msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = stamp;
    for (const auto &particle : slam_->particles())
      msg.poses.push_back(pose_message(particle.pose));
    pub_particles_->publish(msg);
  }

  std::unique_ptr<FastSlam> slam_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<Odometry>::SharedPtr sub_odometry_;
  rclcpp::Subscription<LaserScan>::SharedPtr sub_scan_;
  rclcpp::Publisher<OccupancyGridMsg>::SharedPtr pub_map_;
  rclcpp::Publisher<PoseStamped>::SharedPtr pub_pose_;
  rclcpp::Publisher<PoseStamped>::SharedPtr pub_home_;
  rclcpp::Publisher<PoseArray>::SharedPtr pub_particles_;
  rclcpp::TimerBase::SharedPtr map_timer_;

  std::string map_frame_, odom_frame_, base_frame_;
  std::deque<OdomSample> odom_history_;
  LaserScan::ConstSharedPtr pending_scan_;
  Pose map_to_odom_;
  rclcpp::Time last_scan_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time map_load_time_{0, 0, RCL_ROS_TIME};
  bool have_scan_stamp_ = false;
  bool map_dirty_ = false;
  int mapping_beams_;
  double max_range_;
  bool clear_no_return_;
  bool fixed_lidar_transform_;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SlamNode>());
  rclcpp::shutdown();
  return 0;
}

