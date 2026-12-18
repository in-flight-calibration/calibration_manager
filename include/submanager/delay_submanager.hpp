#pragma once

#include <filter/delay_kalman_filter.hpp>
#include <submanager/submanager.hpp>

#include <ifc_msgs/msg/calibration_results.hpp>
#include <ifc_msgs/msg/delay.hpp>
#include <ifc_msgs/msg/status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace calibration_manager
{

struct DelayParameters
{
    DelayKalmanFilterParameters filter;
    double valid_sd_ms = 5.0;
    double invalid_sd_ms = 7.0;
};

class DelaySubmanager : public Submanager
{
public:
    explicit DelaySubmanager(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Submanager("calibration_manager_delay", options),
          _params(declare_delay_parameters()),
          _filter(_params.filter)
    {
        _flow_subscription = create_subscription<ifc_msgs::msg::Delay>(
            declare_parameter<std::string>("delay_estimator.flow_topic", "/delay_estimator/flow"),
            rclcpp::ServicesQoS(),
            [this](const ifc_msgs::msg::Delay& message) { receive(message, &DelayKalmanFilter::update_flow); });
        _horizon_subscription = create_subscription<ifc_msgs::msg::Delay>(
            declare_parameter<std::string>("delay_estimator.horizon_topic", "/delay_estimator/horizon"),
            rclcpp::ServicesQoS(),
            [this](const ifc_msgs::msg::Delay& message) { receive(message, &DelayKalmanFilter::update_horizon); });
    }

    void update(const rclcpp::Time& now) override
    {
        std::scoped_lock<std::mutex> lock(_mutex);

        if (!_filter.initialized())
        {
            return;
        }

        predict(now);

        const double sd = _filter.delay_sd();

        if (sd < _params.valid_sd_ms)
        {
            _valid = true;
        }
        else if (sd > _params.invalid_sd_ms)
        {
            _valid = false;
        }
    }

    void fill(ifc_msgs::msg::CalibrationResults& results) const override
    {
        std::scoped_lock<std::mutex> lock(_mutex);

        results.delay.header.stamp = _last_time.value_or(rclcpp::Time(0, 0, RCL_ROS_TIME));
        results.delay.status.value = _valid ? ifc_msgs::msg::Status::VALID : ifc_msgs::msg::Status::INVALID;

        if (_last_time && _valid)
        {
            results.delay.delay = _filter.delay() * NS_PER_MS;
            results.delay.delay_sd = _filter.delay_sd() * NS_PER_MS;
        } else {
            results.delay.delay = std::numeric_limits<double>::quiet_NaN();
            results.delay.delay_sd = std::numeric_limits<double>::quiet_NaN();
        }
    }

    void debug() const override
    {
        std::scoped_lock<std::mutex> lock(_mutex);

        if (!_filter.initialized())
        {
            RCLCPP_WARN(get_logger(), "delay: filter not initialized");
            return;
        }

        RCLCPP_INFO(get_logger(), "delay: status: %s val:%.1f sd: %.2f ms, flow error: %.1f ms, horizon error: %.1f ms",
            _valid ? "valid" : "invalid", _filter.delay(), _filter.delay_sd(),
            _filter.flow_error(), _filter.horizon_error());
    }

private:
    static constexpr double NS_PER_MS = 1e6;
    static constexpr double NS_PER_S = 1e9;

    const DelayParameters _params;
    DelayKalmanFilter _filter;
    rclcpp::Subscription<ifc_msgs::msg::Delay>::SharedPtr _flow_subscription;
    rclcpp::Subscription<ifc_msgs::msg::Delay>::SharedPtr _horizon_subscription;

    mutable std::mutex _mutex;
    bool _valid = false;
    std::optional<rclcpp::Time> _last_time;

    DelayParameters declare_delay_parameters()
    {
        DelayParameters params;
        DelayKalmanFilterParameters& filter = params.filter;
        filter.innovation_gate = declare_parameter<double>("calibration_manager.delay.innov_gate_sd", filter.innovation_gate);
        filter.max_rejections = static_cast<size_t>(declare_parameter<int>("calibration_manager.delay.max_rejections", static_cast<int>(filter.max_rejections)));
        filter.slew_rate_ms_s = declare_parameter<double>("calibration_manager.delay.slew_rate", filter.slew_rate_ms_s);

        if (!(filter.slew_rate_ms_s > 0.0))
        {
            throw std::invalid_argument("calibration_manager.delay.slew_rate must be positive");
        }

        declare_error_model(filter.flow, "flow");
        declare_error_model(filter.horizon, "horizon");

        const std::vector<double> hysteresis = declare_parameter<std::vector<double>>(
            "calibration_manager.delay.validity_hysteresis",
            {params.valid_sd_ms, params.invalid_sd_ms});

        if (hysteresis.size() != 2 || hysteresis[0] > hysteresis[1])
        {
            throw std::invalid_argument("calibration_manager.delay.validity_hysteresis must be [valid_sd_ms, invalid_sd_ms] with valid <= invalid");
        }

        params.valid_sd_ms = hysteresis[0];
        params.invalid_sd_ms = hysteresis[1];
        return params;
    }

    void declare_error_model(DelayErrorModel& error, const std::string& name)
    {
        const std::string prefix = "calibration_manager.delay." + name;
        error.sd_ms = declare_parameter<double>(prefix + ".error_sd", error.sd_ms);
        error.time_constant_s = declare_parameter<double>(prefix + ".error_time_constant", error.time_constant_s);

        if (!(error.sd_ms > 0.0) || !(error.time_constant_s > 0.0))
        {
            throw std::invalid_argument(prefix + ".error_sd and .error_time_constant must be positive");
        }
    }

    void receive(const ifc_msgs::msg::Delay& message, DelayUpdate (DelayKalmanFilter::*update)(double, double, double))
    {
        if (message.status.value != ifc_msgs::msg::Status::VALID || (message.overlap >= 1.0) || !(message.window > 0.0))
        {
            return;
        }

        const rclcpp::Time timestamp = message.header.stamp;
        const double z = message.delay / NS_PER_MS;
        const double sd = message.delay_sd / NS_PER_MS;
        const double R = sd * sd / (1.0 - message.overlap);
        const double window = message.window / NS_PER_S;

        std::scoped_lock<std::mutex> lock(_mutex);

        if (!_last_time)
        {
            _last_time = timestamp;
        }

        predict(timestamp);
        const bool first = !_filter.initialized();

        if ((_filter.*update)(z, R, window) == DelayUpdate::RESET || first)
        {
            RCLCPP_INFO(get_logger(), "delay: reset val:%.1f sd: %.2f ms", _filter.delay(), _filter.delay_sd());
            _last_time = timestamp;
            _valid = false;
        }
    }

    void predict(const rclcpp::Time& now)
    {
        if (_filter.initialized() && now > *_last_time)
        {
            _filter.predict((now - *_last_time).seconds());
            _last_time = now;
        }
    }
};

}
