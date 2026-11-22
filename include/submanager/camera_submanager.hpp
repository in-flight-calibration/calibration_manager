#pragma once

#include <submanager/submanager.hpp>

#include <ifc_msgs/msg/calibration_results.hpp>
#include <ifc_msgs/msg/camera_info.hpp>
#include <ifc_msgs/msg/status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <mutex>
#include <optional>
#include <string>

namespace calibration_manager
{

class CameraSubmanager : public Submanager
{
public:
    explicit CameraSubmanager(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Submanager("calibration_manager_camera", options)
    {
        _subscription = create_subscription<ifc_msgs::msg::CameraInfo>(
            declare_parameter<std::string>("camera_estimator.topic", "/camera_estimator/camera_info"),
            rclcpp::ServicesQoS(),
            [this](const ifc_msgs::msg::CameraInfo& message) { receive(message); });
    }

    void update(const rclcpp::Time&) override
    {
    }

    void fill(ifc_msgs::msg::CalibrationResults& results) const override
    {
        std::scoped_lock<std::mutex> lock(_mutex);

        if (_camera_info)
        {
            results.camera_info = *_camera_info;
        }
        else
        {
            results.camera_info.stage = ifc_msgs::msg::CameraInfo::STAGE_INITIAL_INVALID;
            results.camera_info.status.value = ifc_msgs::msg::Status::INVALID;
        }
    }

    void debug() const override
    {
        std::scoped_lock<std::mutex> lock(_mutex);

        RCLCPP_INFO(get_logger(), "camera: %s", _camera_info ? "fine estimation" : "waiting for fine estimation");
    }

private:
    rclcpp::Subscription<ifc_msgs::msg::CameraInfo>::SharedPtr _subscription;

    mutable std::mutex _mutex;
    std::optional<ifc_msgs::msg::CameraInfo> _camera_info;

    void receive(const ifc_msgs::msg::CameraInfo& message)
    {
        std::scoped_lock<std::mutex> lock(_mutex);

        if (message.stage == ifc_msgs::msg::CameraInfo::STAGE_FINE_ESTIMATION)
        {
            _camera_info = message;
        }
        else
        {
            _camera_info.reset();
        }
    }
};

}
