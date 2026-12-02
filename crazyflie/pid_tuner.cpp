#include <rclcpp/rclcpp.hpp>
#include <rmw/qos_profiles.h>

#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rcl_interfaces/msg/parameter.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <crazyflie_interfaces/msg/log_data_generic.hpp>

#include <chrono>
#include <algorithm>

using namespace std::chrono_literals;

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

            if (!_vel_cmd_active || state == COMPLETE) {
                clear_samples();
                return;
            }

            if (gyro_samples.size() < 10 || accel_samples.size() < 10) {
                RCLCPP_WARN(this->get_logger(), "Insufficient IMU data");
                clear_samples();
                return;
            }

            tracking_error = calculate_tracking_error();
            gyro_variance = calculate_gyro_variance();
            total_error = calculate_tracking_error();

            bool gains_changed = update_gains();

            clear_samples();

            // ---------------------------  //

            // Call to set parameters service
            _set_param_req->parameters[0].value.double_value = _pitch_Kp;
            _set_param_req->parameters[1].value.double_value = _pitch_Kd;

            _set_param_result = _set_param_client->async_send_request(_set_param_req).share();
        }
    }

    void gyro_callback(const crazyflie_interfaces::msg::LogDataGeneric &msg)
    {
        // RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Ang Velocity X: %.2f deg/s", msg.values[0]);
        // RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Ang Velocity Y: %.2f deg/s", msg.values[1]);
        // RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Ang Velocity Z: %.2f deg/s", msg.values[2]);

        // ------------------------------------------ //
        //    Store angular velocity data [deg/s]     //

        if (msg.values.size() < 3) {
            return;
        }

        double gx = msg.values[0];
        double gy = msg.values[1];
        double gz = msg.values[2];

        gyro_samples.push_back(gy);

        // ------------------------------------------ //
    }

    void accel_callback(const crazyflie_interfaces::msg::LogDataGeneric &msg)
    {
        // RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Accel X: %.2f g", msg.values[0]);
        // RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Accel Y: %.2f g", msg.values[1]);
        // RCLCPP_INFO(rclcpp::get_logger("pid_tuner"), "Accel Z: %.2f g", msg.values[2]);

        // ------------------------------------------ //
        //          Store accleration data [g]        //

        if (msg.values.size() < 3) {
            return;
        }

        double ax = msg.values[0];
        double ay = msg.values[1];
        double az = msg.values[2];

        accel_samples.push_back({ax, ay, az});

        // ------------------------------------------ //
    }

    void vel_callback(const geometry_msgs::msg::Twist &msg) 
    {
        _vel_cmd_active = msg.linear.z > 0.0;
    }

    double calculate_gyro_variance() {
        double sum = 0.0;
        double mean = 0.0;
        double variance = 0.0;
        double varsum = 0.0;

        for (const auto &sample : gyro_samples) {
            sum += sample;
        }

        mean = sum / gyro_samples.size();
        for (const auto &sample : gyro_samples) {
            double diff = sample - mean;
            varsum += diff*diff;
        }
        variance = varsum/gyro_samples.size();

        return variance;
    }

    double calculate_tracking_error() {
        double sum = 0.0;
        double dist;

        for (const auto &sample : accel_samples) {
            double dx = sample[0] - target_accel[0];
            double dy = sample[1] - target_accel[1];
            double dz = sample[2] - target_accel[2];

            dist = std::sqrt(dx*dx + dy*dy + dz*dz);

            sum += dist;
        }

        return sum / accel_samples.size();
    }

    double calculate_total_error() {
        double Jsum = 0.0;

        Jsum = tracking_error/accel_ref + gyro_variance/variance_ref;

        return Jsum;
    }

    bool is_stable() {
        if ((tracking_error < accel_threshold) && (gyro_variance < variance_threshold)) {
            return true;
        }
        return false;
    }

    bool is_oscillating() {
        if (!previously_stable) {
            return false;
        }

        double threshold = std::max(best_variance * oscillation_multiplier, variance_floor);

        return gyro_variance > threshold;
    }

    double calculate_gradient(double current_gain, double previous_gain) {
        double delta_gain = current_gain - previous_gain;
        double delta_error = total_error - previous_error;

        if (std::abs(delta_gain) < 0.00001) {
            return 0.0;
        }

        return delta_error / delta_gain;
    }

    double calculate_step(double gradient, double learning_rate, double min_step, double max_step) {
        double step = -learning_rate * gradient;

        return std::clamp(step, min_step, max_step);
    }

    void save_previous_measurements() {
        previous_error = total_error;
        previous_kp = _pitch_Kp;
        previous_kd = _pitch_Kd;

        gradient_ready = true;
    }

    bool update_gains() {
        switch (state) {
            case TUNE_KP:
                if (is_stable()) {
                    previously_stable = true;
                    if (gyro_variance < best_variance) {
                        best_variance = gyro_variance;
                    }
                }
                if (previously_stable && is_oscillating()) {
                    state = TUNE_KD;
                    gradient_ready = false;
                    return false;
                }

                if (!gradient_ready) {
                    kp_step = min_kp_step;
                }
                else {
                    double gradient = calculate_gradient(_pitch_Kp, previous_kp);
                    kp_step = calculate_step(gradient, learning_rate_kp, min_kp_step, max_kp_step);
                }

                if (kp_step <= 0.0) {
                    return false;
                }

                if (_pitch_Kp + kp_step > max_kp) {
                    RCLCPP_WARN(this->get_logger(), "Max Kp reached");
                    return false;
                }

                save_previous_measurements();
                _pitch_Kp += kp_step;
                return true;
            case TUNE_KD:
                if (is_stable() && !is_oscillating()) {
                    state = COMPLETE;
                    RCLCPP_INFO(this->get_logger(), "Tuning complete: Kp = %.4f, Kd = %.4f", _pitch_Kp, _pitch_Kd);
                    return false;
                }

                if (!gradient_reay) {
                    kd_step = min_kd_step;
                }
                else {
                    double gradient = calculate_gradient(_pitch_Kd, previous_kd);
                    kd_step = calculate_step(gradient, learning_rate_kd, min_kd_step, max_kd_step);
                }

                if (kd_step <= 0.0) {
                    return false;
                }

                if (_pitch_Kd + kd_step > max_kd) {
                    RCLCPP_WARN(this->get_logger(), "Max kd reached");
                    return false;
                }

                save_previous_measurements();
                _pitch_Kd += kd_step;
                return true;

            case COMPLETE:
                return false;
        }
        return false;
    }

    void clear_samples() {
        gyro_samples.clear();
        accel_samples.clear();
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

    enum TuningState {
        TUNE_KP,
        TUNE_KD,
        COMPLETE
    };

    double tracking_error = 0.0;
    double gyro_variance = 0.0;
    double total_error = 0.0;

    bool previously_stable = false;

    double kp_step = 0.0;
    double kd_step = 0.0;

    double previous_error = 0.0;
    double previous_kp = 0.0;
    double previous_kd = 0.0;

    double learning_rate_kp = 0.1;
    double learning_rate_kd = 0.1;

    double min_kp_step = 0.1;
    double max_kp_step = 0.2;

    double min_kd_step = 0.1;
    double max_kd_step = 0.2;

    double max_kp = 1.0;
    double max_kd = 1.0;

    bool gradient_ready = false;

    double accel_ref = 0.1;
    double variance_ref = 10.0;

    double accel_threshold = 0.1;
    double variance_threshold = 10.0;

    double oscillation_multiplier = 3.0;
    double variance_floor = 0.1;

    double best_variance = std::numeric_limits<double>::infinity();

    std::array<double, 3> target_accel = {
        0.0, 0.0, 0.0
    };

    TuningState state = TUNE_KP;

    std::vector<double> gyro_samples;

    std::vector<std::array<double, 3>> accel_samples;

    // ------------------------------------- //
};


int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PidTunerNode>());
    rclcpp::shutdown();

    return 0;
}

