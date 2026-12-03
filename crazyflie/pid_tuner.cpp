#include <rclcpp/rclcpp.hpp>
#include <rmw/qos_profiles.h>

#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rcl_interfaces/msg/parameter.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <crazyflie_interfaces/msg/log_data_generic.hpp>

#include <chrono>
#include <algorithm>
#include <deque>

using namespace std::chrono_literals;

struct Accel {
	double x;
	double y;
	double z;
};

struct Gyro {
	double yaw;
	double roll;
	double pitch;
};

class PidTunerNode : public rclcpp::Node
{
public:
  ~PidTunerNode(void) = default;

  PidTunerNode(const std::string &cf_name="cf6") 
    : Node("pid_tuner"),
    _cf_name(cf_name),
    _vel_cmd_active(false)
  {
    auto qos_profile = rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_sensor_data), rmw_qos_profile_sensor_data);

    _vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(
      "/" + cf_name + "/cmd_vel_legacy", qos_profile,
      [this](const geometry_msgs::msg::Twist &msg) { this->vel_callback(msg); });

    _gyro_sub = this->create_subscription<crazyflie_interfaces::msg::LogDataGeneric>(
      "/" + cf_name + "/gyro_data", qos_profile,
      [this](const crazyflie_interfaces::msg::LogDataGeneric &msg) { this->gyro_callback(msg); });

    _accel_sub = this->create_subscription<crazyflie_interfaces::msg::LogDataGeneric>(
      "/" + cf_name + "/accel_data", qos_profile,
      [this](const crazyflie_interfaces::msg::LogDataGeneric &msg) { this->accel_callback(msg); });

    _setup_timer = this->create_wall_timer(500ms, [this](void) { this->setup(); });

    _set_param_client = this->create_client<rcl_interfaces::srv::SetParameters>("/crazyflie_server/set_parameters");
  }

private:

  void setup(void) 
  {
    if(_set_param_client->service_is_ready()) {
      RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Set Parameter Service is ready.");

      _pitch_Kp = kStartKp;
      _pitch_Kd = kStartKd;

      rcl_interfaces::msg::Parameter kp;
      kp.name               = _cf_name + ".params.pid_rate.pitch_kp";
      kp.value.type         = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
      kp.value.double_value = _pitch_Kp;

      rcl_interfaces::msg::Parameter kd;
      kd.name               = _cf_name + ".params.pid_rate.pitch_kd";
      kd.value.type         = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
      kd.value.double_value = _pitch_Kd;

      rcl_interfaces::msg::Parameter ki;
      ki.name               = _cf_name + ".params.pid_rate.pitch_ki";
      ki.value.type         = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
      ki.value.double_value = 0.0;

      _set_param_req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
      _set_param_req->parameters = std::vector<rcl_interfaces::msg::Parameter>({kp, kd, ki});
      _set_param_result = _set_param_client->async_send_request(_set_param_req).share();

      _cmd_timer = this->create_wall_timer(1000ms, [this](void) { this->control_func(); });
      _setup_timer->cancel();

      // --------------------------- //
      // Optional setup actions here //
      _accel_buffer.clear();
      _gyro_buffer.clear();

      // --------------------------- //
    } else {
      RCLCPP_WARN(rclcpp::get_logger("pid_tuner"), "Set Parameter Service is NOT ready.");
    }
  }

  void control_func(void)
  {
    if(_set_param_result.valid()) {
      if(_set_param_result.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        _set_param_resp = _set_param_result.get();
        std::vector<rcl_interfaces::msg::SetParametersResult> results =  _set_param_resp->results;

        // Reset the future so that valid will return false
        _set_param_result = rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture();
      }
    }

    // If call has finished, update gains and set parameters again
    if(!_set_param_result.valid() && _vel_cmd_active) {
      // --------------------------- //
      //    Your logic goes here     //
      for(const auto &result : _set_param_resp->results) {
        if(!result.successful) {
          RCLCPP_ERROR(rclcpp::get_logger("pid_tuner"), "Parameter update failed: %s", result.reason.c_str());
          _cmd_timer->cancel();
          return;
        }
      }

      if(_accel_buffer.size() < 15 || _gyro_buffer.size() < 15) {
        return;
      }

      // Mean acceleration error relative to level hover (0, 0, 1 g)
      _accel_error = 0.0;
      for(const auto &accel : _accel_buffer) {
        double dz = accel.z - 1.0;
        _accel_error += __builtin_sqrt(accel.x*accel.x + accel.y*accel.y + dz*dz);
      }
      _accel_error /= _accel_buffer.size();

      // Pitch-rate variance using Welford's method
      _var_running_count = 0.0;
      _var_mean = 0.0;
      _var_sum_squared_diff = 0.0;
      for(const auto &gyro : _gyro_buffer) {
        _var_running_count++;
        double delta = gyro.pitch - _var_mean;
        _var_mean += delta / _var_running_count;
        _var_sum_squared_diff += delta * (gyro.pitch - _var_mean);
      }
      _gyro_variance = _var_sum_squared_diff / (_var_running_count - 1.0);

      bool stable = _accel_error <= kAccelThreshold && _gyro_variance <= kStableVariance;
      if(stable) {
        _best_variance = std::min(_best_variance, _gyro_variance);
      }

      bool oscillating = _gyro_variance >= std::max(kOscillationVariance, 4.0*_best_variance);
      double error = _accel_error/kAccelThreshold + _gyro_variance/kStableVariance;
      double step = std::max(1.0, std::min(2.0, error));

      RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Kp: %.2f Kd: %.3f Accel error: %.3f Variance: %.2f Best: %.2f",
        _pitch_Kp, _pitch_Kd, _accel_error, _gyro_variance, _best_variance);

      if(_pitch_Kp == 0.0) {
        _pitch_Kp = kInitialKp;
      } else {
        if(!_tune_kd && oscillating) {
          _tune_kd = true;
          RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Oscillation detected. Holding Kp and increasing Kd.");
        }

        if(_tune_kd) {
          if(stable) {
            RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Tuning complete: Kp = %.2f, Kd = %.3f", _pitch_Kp, _pitch_Kd);
            _cmd_timer->cancel();
            return;
          }
          if(_pitch_Kd >= kMaxKd) {
            RCLCPP_WARN(rclcpp::get_logger("pid_tuner"), "Kd limit reached without stabilization. Stop the flight test.");
            _cmd_timer->cancel();
            return;
          }
          _pitch_Kd = std::min(kMaxKd, _pitch_Kd + kKdStep*step);
        } else {
          if(_pitch_Kp >= kMaxKp) {
            RCLCPP_WARN(rclcpp::get_logger("pid_tuner"), "Kp limit reached without detecting oscillations. Stop the flight test.");
            _cmd_timer->cancel();
            return;
          }
          _pitch_Kp = std::min(kMaxKp, _pitch_Kp + kKpStep*step);
        }
      }

      _accel_buffer.clear();
      _gyro_buffer.clear();

      // ---------------------------  //

      // Call to set parameters service
      _set_param_req->parameters[0].value.double_value = _pitch_Kp;
      _set_param_req->parameters[1].value.double_value = _pitch_Kd;

      _set_param_result = _set_param_client->async_send_request(_set_param_req).share();
    }
  }

  void gyro_callback(const crazyflie_interfaces::msg::LogDataGeneric &msg)
  {
    RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Ang Velocity X: %.2f deg/s", msg.values[0]);
    RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Ang Velocity Y: %.2f deg/s", msg.values[1]);
    RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Ang Velocity Z: %.2f deg/s", msg.values[2]);


    // ------------------------------------------ //
    //    Store angular velocity data [deg/s]     //

    if(!_vel_cmd_active || _set_param_result.valid()) {
      _gyro_buffer.clear();
      return;
    }
    if(!__builtin_isfinite(msg.values[1])) {
      return;
    }

    if(_gyro_buffer.size() >= 20) {
      _gyro_buffer.pop_front();
    }
    _gyro_buffer.push_back({msg.values[2], msg.values[0], msg.values[1]});

    // ------------------------------------------ //
  }

  void accel_callback(const crazyflie_interfaces::msg::LogDataGeneric &msg)
  {
    RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Accel X: %.2f g", msg.values[0]);
    RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Accel Y: %.2f g", msg.values[1]);
    RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Accel Z: %.2f g", msg.values[2]);

    // ------------------------------------------ //
    //          Store accleration data [g]        //
    
    if(!_vel_cmd_active || _set_param_result.valid()) {
      _accel_buffer.clear();
      return;
    }
    if(!__builtin_isfinite(msg.values[0]) || !__builtin_isfinite(msg.values[1]) || !__builtin_isfinite(msg.values[2])) {
      return;
    }

    if(_accel_buffer.size() >= 20) {
      _accel_buffer.pop_front();
    }
    _accel_buffer.push_back({msg.values[0], msg.values[1], msg.values[2]});

    // ------------------------------------------ //
  }

  void vel_callback(const geometry_msgs::msg::Twist &msg) 
  {
    _vel_cmd_active = msg.linear.z > 0.0;
  }

  void welford(const Gyro &ang_vel) {
	
  }


  // Variables used by the Node Object //

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr _vel_sub;
  rclcpp::Subscription<crazyflie_interfaces::msg::LogDataGeneric>::SharedPtr _gyro_sub;
  rclcpp::Subscription<crazyflie_interfaces::msg::LogDataGeneric>::SharedPtr _accel_sub;
  rclcpp::TimerBase::SharedPtr _cmd_timer;
  rclcpp::TimerBase::SharedPtr _setup_timer;

  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr    _set_param_client;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture _set_param_result;
  std::shared_ptr<rcl_interfaces::srv::SetParameters::Request>     _set_param_req;
  std::shared_ptr<rcl_interfaces::srv::SetParameters::Response>    _set_param_resp;

  std::string _cf_name;

  bool _vel_cmd_active;

  double _pitch_Kp;
  double _pitch_Kd;

  static constexpr double kStartKp = 0.0;
  static constexpr double kStartKd = 0.0;

  // ------------------------------------- //
  // Optional: Add variables you want here //

  std::deque<Accel> _accel_buffer;
  std::deque<Gyro> _gyro_buffer;

  double _var_running_count;
  double _var_mean;
  double _var_sum_squared_diff;

  double _accel_error;
  double _gyro_variance;

  static constexpr double kAccelThreshold = 0.25;       // g
  static constexpr double kStableVariance = 25.0;       // (deg/s)^2
  static constexpr double kOscillationVariance = 50.0;
  static constexpr double kInitialKp = 5.0;
  static constexpr double kKpStep = 10.0;
  static constexpr double kKdStep = 0.10;
  static constexpr double kMaxKp = 250.0;
  static constexpr double kMaxKd = 2.5;

  double _best_variance = kStableVariance;
  bool _tune_kd = false;

  // ------------------------------------- //
};


int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PidTunerNode>());
  rclcpp::shutdown();

  return 0;
}

