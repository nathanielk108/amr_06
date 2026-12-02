#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <crazyflie_interfaces/msg/log_data_generic.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <vector>
#include <array>
#include <cmath>
#include <chrono>
#include <algorithm>
#include <limits>

using namespace std::chrono_literals;

class PIDTuner : public rclcpp::Node
{
public:
    PIDTuner() : Node("pid_tuner")
    {
        // TODO: Replace with your Crazyflie ID
        cf_name = "cfXX";

        // Gyroscope subscriber
        gyro_sub = this->create_subscription<
            crazyflie_interfaces::msg::LogDataGeneric>(
            "/" + cf_name + "/gyro_data", 10,
            [this](const auto &msg) {
                gyro_callback(msg);
            });

        // Accelerometer subscriber
        accel_sub = this->create_subscription<
            crazyflie_interfaces::msg::LogDataGeneric>(
            "/" + cf_name + "/accel_data", 10,
            [this](const auto &msg) {
                accel_callback(msg);
            });

        // Flight command subscriber
        vel_sub = this->create_subscription<
            geometry_msgs::msg::Twist>(
            "/" + cf_name + "/cmd_vel_legacy", 10,
            [this](const auto &msg) {
                vel_cmd_active = msg.linear.z > 0;
            });

        // Parameter service client
        set_param_client = this->create_client<
            rcl_interfaces::srv::SetParameters>(
            "/crazyflie_server/set_parameters");

        // Evaluate data every 2 seconds
        control_timer = this->create_wall_timer(
            2000ms, [this]() {
                control_func();
            });
    }

private:
    // ==============================
    // TUNING VARIABLES
    // ==============================
    
    std::string cf_name;

    double pitch_kp = 0.0;
    double pitch_ki = 0.0;
    double pitch_kd = 0.0;

    double tracking_error = 0.0;
    double gyro_variance = 0.0;
    double total_error = 0.0;

    bool previously_stable = false;

    double kp_step = 0.0;
    double kd_step = 0.0;

    double previous_error = 0.0;
    double previous_kp = 0.0;
    double previous_kd = 0.0;

    double learning_rate_kp = 0.0;
    double learning_rate_kd = 0.0;

    double min_kp_step = 0.0;
    double max_kp_step = 0.0;

    double min_kd_step = 0.0;
    double max_kd_step = 0.0;

    double max_kp = 0.0;
    double max_kd = 0.0;

    bool gradient_ready = false;  
    
    // Provisional values - calibrate experimentally (IMPORTANT)
    double accel_ref = 0.1;
    double variance_ref = 10.0;

    double accel_threshold = 0.1;
    double variance_threshold = 10.0;

    double oscillation_multiplier = 3.0;
    double variance_floor = 0.1;
    //end of provisionals

    double best_variance =
        std::numeric_limits<double>::infinity();

    // TODO: Verify target acceleration experimentally
    std::array<double, 3> target_accel = {
        0.0, 0.0, 1.0
    };

    bool vel_cmd_active = false;
    bool request_pending = false;
    bool initialized = false;
    bool service_failed = false;

    enum TuningState
    {
        TUNE_KP,
        TUNE_KD,
        COMPLETE
    };

    TuningState state = TUNE_KP;

    // ==============================
    // SENSOR SAMPLE STORAGE
    // ==============================

    std::vector<double> gyro_samples;

    std::vector<std::array<double, 3>> accel_samples;

    // ==============================
    // ROS2 OBJECTS
    // ==============================

    rclcpp::Subscription<
        crazyflie_interfaces::msg::LogDataGeneric
    >::SharedPtr gyro_sub;

    rclcpp::Subscription<
        crazyflie_interfaces::msg::LogDataGeneric
    >::SharedPtr accel_sub;

    rclcpp::Subscription<
        geometry_msgs::msg::Twist
    >::SharedPtr vel_sub;

    rclcpp::Client<
        rcl_interfaces::srv::SetParameters
    >::SharedPtr set_param_client;

    rclcpp::TimerBase::SharedPtr control_timer;

    // ==============================
    // SENSOR CALLBACKS
    // ==============================

    void gyro_callback(
        const crazyflie_interfaces::msg::LogDataGeneric &msg)
    {
        if (msg.values.size() < 3)
            return;

        if (!initialized || !vel_cmd_active || request_pending)
            return;

        double gx = msg.values[0];
        double gy = msg.values[1];
        double gz = msg.values[2];

        // Assuming pitch rotation is about Y.
        // TODO: Verify axis experimentally.
        gyro_samples.push_back(gy);
    }

    void accel_callback(
        const crazyflie_interfaces::msg::LogDataGeneric &msg)
    {
        if (msg.values.size() < 3)
            return;

        if (!initialized || !vel_cmd_active || request_pending)
            return;

        double ax = msg.values[0];
        double ay = msg.values[1];
        double az = msg.values[2];

        accel_samples.push_back({ax, ay, az});
    }

    // ==============================
    // ERROR CALCULATIONS
    // ==============================

    double calculate_total_error()
    {
        double Jsum = 0.0;

        Jsum = tracking_error/accel_ref + gyro_variance/variance_ref;
    

        return Jsum;
    }

    double calculate_gyro_variance()
    {
        double sum = 0.0;
        double mean = 0.0;
        double variance = 0.0;
        double varsum = 0.0;

        for (const auto &sample : gyro_samples)
        {
            sum += sample;
        }

        mean = sum / gyro_samples.size();
        for (const auto &sample : gyro_samples)
        {
        double diff = sample - mean;
        varsum += diff*diff;
        }
        variance = varsum/gyro_samples.size();

        return variance;
    }


    double calculate_tracking_error()
        {
            double sum = 0.0;
            double dist;

            for (const auto &sample : accel_samples)
        {
            double dx = sample[0] - target_accel[0];
            double dy = sample[1] - target_accel[1];
            double dz = sample[2] - target_accel[2];

            dist = std::sqrt(dx*dx + dy*dy + dz*dz);

            sum += dist;

    }

    return sum / accel_samples.size();  

    }

    // ==============================
    // STATE DETECTION
    // ==============================

    bool is_stable()
    {

        if ((tracking_error < accel_threshold) && (gyro_variance < variance_threshold))
        {
            return true;
        }

        return false;
    }

    bool is_oscillating()
    {

        if (!previously_stable)
        {
            return false;
        }

        double threshold = std::max(best_variance * oscillation_multiplier, variance_floor);

        return gyro_variance > threshold;

    }

    // ==============================
    // GAIN UPDATE ALGORITHM
    // ==============================

    double calculate_gradient(double current_gain, double previous_gain)
    {
        double delta_gain = current_gain - previous_gain;
        double delta_error = total_error - previous_error;

        if (std::abs(delta_gain) < 0.000001)
        {
            return 0.0;
        }

        return delta_error / delta_gain;
    }

    double calculate_step(double gradient, double learning_rate, double min_step, double max_step)
{
    double step = -learning_rate * gradient;

    if (step < min_step)
    {
        step = min_step;
    }

    if (step > max_step)
    {
        step = max_step;
    }

    return step;
}

    void save_previous_measurements()
    {
        previous_error = total_error;
        previous_kp = pitch_kp;
        previous_kd = pitch_kd;

        gradient_ready = true;
    }

    bool update_gains()
{
    switch (state)
    {
        case TUNE_KP:

            if (is_stable())
            {
                previously_stable = true;

                if (gyro_variance < best_variance)
                {
                    best_variance = gyro_variance;
                }
            }

            if (previously_stable && is_oscillating())
            {
                state = TUNE_KD;
                gradient_ready = false;
                return false;
            }

            if (!gradient_ready)
            {
                kp_step = min_kp_step;
            }
            else
            {
                double gradient = calculate_gradient(pitch_kp, previous_kp);

                kp_step = calculate_step(gradient, learning_rate_kp, min_kp_step, max_kp_step);
            }   

            if (kp_step <= 0.0)
            {
                return false;
            }

            if (pitch_kp + kp_step > max_kp)
            {
                RCLCPP_WARN(this->get_logger(), "Maximum Kp reached");

                return false;
            }

            save_previous_measurements();
            pitch_kp += kp_step;
            return true;

        case TUNE_KD:

            if (is_stable() && !is_oscillating())
            {
                state = COMPLETE;

                RCLCPP_INFO(
                    this->get_logger(),
                    "Tuning complete! Kp = %.4f, Kd = %.4f",
                    pitch_kp, pitch_kd);

                return false;
            }

            if (!gradient_ready)
            {
                kd_step = min_kd_step;
            }
            else
            {
                double gradient = calculate_gradient(pitch_kd, previous_kd);

                kd_step = calculate_step(gradient,learning_rate_kd,min_kd_step,max_kd_step);
            }

            if (kd_step <= 0.0)
            {
                return false;
            }

            if (pitch_kd + kd_step > max_kd)
            {
                RCLCPP_WARN(this->get_logger(), "Maximum Kd reached");

                return false;
            }

            save_previous_measurements();
            pitch_kd += kd_step;
            return true;

        case COMPLETE:

            return false;
    }

    return false;
}

    // ==============================
    // ROS2 PARAMETER SERVICE
    // ==============================

    void send_gains()
    {
        if (request_pending ||
            !set_param_client->service_is_ready())
            return;

        auto request = std::make_shared<
            rcl_interfaces::srv::SetParameters::Request>();

        request->parameters = {
            rclcpp::Parameter(
                cf_name + ".params.pid_rate.pitch_kp",
                pitch_kp).to_parameter_msg(),

            rclcpp::Parameter(
                cf_name + ".params.pid_rate.pitch_ki",
                pitch_ki).to_parameter_msg(),

            rclcpp::Parameter(
                cf_name + ".params.pid_rate.pitch_kd",
                pitch_kd).to_parameter_msg()
        };

        request_pending = true;

        set_param_client->async_send_request(
            request,
            [this](
                rclcpp::Client<
                    rcl_interfaces::srv::SetParameters
                >::SharedFuture future)
            {
                auto response = future.get();

                bool success =
                    response->results.size() == 3;

                for (const auto &result : response->results)
                {
                    if (!result.successful)
                    {
                        success = false;

                        RCLCPP_ERROR(
                            this->get_logger(),
                            "Parameter update failed: %s",
                            result.reason.c_str());
                    }
                }

                initialized = success;
                service_failed = !success;
                clear_samples();
                request_pending = false;
            });
    }

    // ==============================
    // CLEAR SENSOR BUFFERS
    // ==============================

    void clear_samples()
    {
        gyro_samples.clear();
        accel_samples.clear();
    }

    // ==============================
    // MAIN CONTROL LOOP
    // ==============================

    void control_func()
    {
        if (request_pending || service_failed)
            return;

        // Initialize gains to zero.
        // Use only with approved tethered setup.
        if (!initialized)
        {
            send_gains();
            return;
        }

        if (!vel_cmd_active || state == COMPLETE)
        {
            clear_samples();
            return;
        }

        // Require sufficient sensor samples
        if (gyro_samples.size() < 10 ||
            accel_samples.size() < 10)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Insufficient IMU data");

            clear_samples();
            return;
        }

        tracking_error = calculate_tracking_error();
        gyro_variance = calculate_gyro_variance();
        total_error = calculate_total_error();

        RCLCPP_INFO(
            this->get_logger(),
            "Kp: %.4f | Kd: %.4f | Track: %.4f | "
            "Var: %.4f | Error: %.4f",
            pitch_kp, pitch_kd,
            tracking_error, gyro_variance,
            total_error);

        bool gains_changed = update_gains();

        clear_samples();

        if (gains_changed)
            send_gains();
    }
};

// ==============================
// MAIN
// ==============================

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<PIDTuner>();

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}

