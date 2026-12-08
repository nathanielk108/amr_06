#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <stdexcept>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using geometry_msgs::msg::PoseStamped;
using std_msgs::msg::String;
using std_msgs::msg::Bool;
using std_srvs::srv::Trigger;

class MissionFSM : public rclcpp::Node {
public:
  MissionFSM() : Node("mission_fsm") {
    duration_=declare_parameter("exploration_seconds", 120.0);
    tolerance_=declare_parameter("home_tolerance", 0.15);
    return_on_detection_=declare_parameter("return_on_detection", false);
    frame_=declare_parameter<std::string>("global_frame", "map");
    if (!(duration_>0 && tolerance_>0)) throw std::invalid_argument("Invalid mission parameters");
    state_pub_=create_publisher<String>("mission_state",rclcpp::QoS(1).reliable().transient_local());
    found_pub_=create_publisher<Bool>("target_found",rclcpp::QoS(1).reliable().transient_local());
    pose_sub_=create_subscription<PoseStamped>("estimated_pose",rclcpp::SensorDataQoS(),
      [this](PoseStamped::ConstSharedPtr m) {
        pose_ok_=valid(*m); if(pose_ok_) { pose_=*m; last_pose_=Clock::now(); }
      });
    home_sub_=create_subscription<PoseStamped>("home_pose",rclcpp::QoS(1).reliable().transient_local(),
      [this](PoseStamped::ConstSharedPtr m) {
        // Freeze home at start of mission. A later home update cannot move our goal.
        if(state_=="IDLE" && valid(*m)) { home_=*m; home_ok_=true; }
      });
    target_sub_=create_subscription<Bool>("target_detected",10,
      [this](Bool::ConstSharedPtr m) {
        if(state_=="EXPLORATION" && m->data && !found_) {
          found_=true; publish_found();
          RCLCPP_INFO(get_logger(),"Pink rag confirmed");
        }
      });
    start_srv_=create_service<Trigger>("start_mission",[this](const std::shared_ptr<Trigger::Request>,std::shared_ptr<Trigger::Response> res) {
      if(state_!="IDLE" && state_!="COMPLETE") { res->message="Mission already running"; return; }
      if(!home_ok_ || !fresh_pose()) { res->message="Need valid home and fresh map pose"; return; }
      found_=false; publish_found(); start_=Clock::now(); at_home_since_=Clock::time_point{};
      transition("EXPLORATION"); res->success=true; res->message="Exploration started";
    });
    return_srv_=create_service<Trigger>("return_home",[this](const std::shared_ptr<Trigger::Request>,std::shared_ptr<Trigger::Response> res) {
      if(state_!="EXPLORATION") { res->message="Not exploring"; return; }
      transition("RETURN_HOME"); res->success=true; res->message="Return requested";
    });
    stop_srv_=create_service<Trigger>("stop_mission",[this](const std::shared_ptr<Trigger::Request>,std::shared_ptr<Trigger::Response> res) {
      transition("IDLE"); res->success=true; res->message="Mission stopped";
    });
    timer_=create_wall_timer(100ms,[this]() { tick(); });
    publish_state(); publish_found();
  }
private:
  std::string state_="IDLE", frame_;
  double duration_, tolerance_;
  bool return_on_detection_, pose_ok_=false, home_ok_=false, found_=false;
  PoseStamped pose_,home_;
  Clock::time_point last_pose_,start_,at_home_since_{};
  rclcpp::Publisher<String>::SharedPtr state_pub_;
  rclcpp::Publisher<Bool>::SharedPtr found_pub_;
  rclcpp::Subscription<PoseStamped>::SharedPtr pose_sub_,home_sub_;
  rclcpp::Subscription<Bool>::SharedPtr target_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_srv_,return_srv_,stop_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool valid(const PoseStamped &p) const {
    return p.header.frame_id==frame_ && std::isfinite(p.pose.position.x) && std::isfinite(p.pose.position.y);
  }
  bool fresh_pose() const { return pose_ok_ && Clock::now()-last_pose_<500ms; }
  void publish_state() { String m; m.data=state_; state_pub_->publish(m); }
  void publish_found() { Bool m; m.data=found_; found_pub_->publish(m); }
  void transition(const std::string &s) {
    state_=s; at_home_since_=Clock::time_point{}; publish_state();
    RCLCPP_INFO(get_logger(),"Mission state: %s",s.c_str());
  }
  void tick() {
    // State heartbeat lets the controller stop if this node disappears.
    publish_state();
    if(state_=="EXPLORATION") {
      double elapsed=std::chrono::duration<double>(Clock::now()-start_).count();
      if(elapsed>=duration_ || (return_on_detection_ && found_)) transition("RETURN_HOME");
    } else if(state_=="RETURN_HOME") {
      if(!fresh_pose() || !home_ok_) { at_home_since_=Clock::time_point{}; return; }
      double d=std::hypot(pose_.pose.position.x-home_.pose.position.x,pose_.pose.position.y-home_.pose.position.y);
      // Require a sustained home-position observation, not merely completion of an arbitrary path.
      if(d<=tolerance_) {
        if(at_home_since_==Clock::time_point{}) at_home_since_=Clock::now();
        if(Clock::now()-at_home_since_>=500ms) transition("COMPLETE");
      } else at_home_since_=Clock::time_point{};
    }
  }
};
int main(int argc,char **argv) {
  rclcpp::init(argc,argv); rclcpp::spin(std::make_shared<MissionFSM>()); rclcpp::shutdown(); return 0;
}
