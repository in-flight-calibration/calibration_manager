#pragma once

#include <submanager/submanager.hpp>

#include <ifc_msgs/msg/calibration_results.hpp>
#include <ifc_msgs/msg/camera_info.hpp>
#include <ifc_msgs/msg/status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <array>
#include <cstdio>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace calibration_manager
{

struct CameraParameters
{
    double rotation_deg = 0.5;
    double focal_length = 0.01;
    double principal_point = 0.025;
    double distortion = 0.01;
};

class CameraSubmanager : public Submanager
{
public:
    explicit CameraSubmanager(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Submanager("calibration_manager_camera", options),
          _params(declare_camera_parameters())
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
        }

        results.camera_info.status.value = _valid ? ifc_msgs::msg::Status::VALID : ifc_msgs::msg::Status::INVALID;
    }

    void debug() const override
    {
        std::scoped_lock<std::mutex> lock(_mutex);

        if (!_camera_info)
        {
            RCLCPP_WARN(get_logger(), "camera: no camera info");
            return;
        }

        const ifc_msgs::msg::CameraInfo& info = *_camera_info;
        const double deg = 180.0 / std::numbers::pi;
        std::array<char, 256> line;
        std::snprintf(line.data(), line.size(), "camera: status: %s stage %u sd rot %.3f/%.3f/%.3f deg f %.4f/%.4f c %.4f/%.4f lambda %.4f",
            _valid ? "valid" : "invalid", info.stage,
            info.rotation_sd[0] * deg, info.rotation_sd[1] * deg, info.rotation_sd[2] * deg,
            info.focal_length_sd[0], info.focal_length_sd[1], info.principal_point_sd[0], info.principal_point_sd[1], info.distortion_sd);

        if (_valid)
        {
            RCLCPP_INFO(get_logger(), "%s", line.data());
        }
        else
        {
            RCLCPP_WARN(get_logger(), "%s", line.data());
        }
    }

private:
    const CameraParameters _params;
    rclcpp::Subscription<ifc_msgs::msg::CameraInfo>::SharedPtr _subscription;

    mutable std::mutex _mutex;
    bool _valid = false;
    std::optional<ifc_msgs::msg::CameraInfo> _camera_info;

    CameraParameters declare_camera_parameters()
    {
        CameraParameters params;
        params.rotation_deg = declare_parameter<double>("calibration_manager.camera.valid_sd.rotation_deg", params.rotation_deg);
        params.focal_length = declare_parameter<double>("calibration_manager.camera.valid_sd.focal_length", params.focal_length);
        params.principal_point = declare_parameter<double>("calibration_manager.camera.valid_sd.principal_point", params.principal_point);
        params.distortion = declare_parameter<double>("calibration_manager.camera.valid_sd.distortion", params.distortion);
        return params;
    }

    // NaN sds fail the comparison, so a message without an estimate is invalid.
    bool valid(const ifc_msgs::msg::CameraInfo& message) const
    {
        std::vector<std::pair<double, double>> sds;

        for (const float sd : message.rotation_sd)
        {
            sds.emplace_back(sd * 180.0 / std::numbers::pi, _params.rotation_deg);
        }

        for (const float sd : message.focal_length_sd)
        {
            sds.emplace_back(sd, _params.focal_length);
        }

        for (const float sd : message.principal_point_sd)
        {
            sds.emplace_back(sd, _params.principal_point);
        }

        sds.emplace_back(message.distortion_sd, _params.distortion);

        return message.status.value == ifc_msgs::msg::Status::VALID
            && std::ranges::all_of(sds, [](const auto& sd) { return sd.first < sd.second; });
    }

    void receive(const ifc_msgs::msg::CameraInfo& message)
    {
        const bool is_valid = valid(message);

        std::scoped_lock<std::mutex> lock(_mutex);
        _camera_info = message;
        _valid = is_valid;
    }
};

}
