#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include "px4_imu_bridge/odom_conversion.hpp"

namespace px4_imu_bridge
{

class OdomToPx4 : public rclcpp::Node
{
public:
  OdomToPx4()
  : Node("px4_odom_to_px4")
  {
    const bool vins_fusion_input = declare_parameter<bool>("vins_fusion_input", false);
    const auto input_topic = declare_parameter<std::string>(
      "input_topic",
      vins_fusion_input ? "/vins_estimator/imu_propagate" : "/ov_msckf/odomimu");
    const auto output_topic = declare_parameter<std::string>(
      "output_topic", "/fmu/in/vehicle_visual_odometry");
    const bool imu_is_flu = declare_parameter<bool>("imu_is_flu", false);
    const double max_publish_rate_hz = declare_parameter<double>("max_publish_rate_hz", 30.0);
    const double max_position_jump_m = declare_parameter<double>("max_position_jump_m", 1.0);
    const double period = declare_parameter<double>("diagnostics_period_sec", 5.0);

    if (!std::isfinite(period) || period < 0.1 || period > 3600.0) {
      throw std::invalid_argument("diagnostics_period_sec must be in [0.1, 3600]");
    }

    converter_ = std::make_unique<OdomConverter>(
      imu_is_flu, max_publish_rate_hz, max_position_jump_m, vins_fusion_input);

    // OpenVINS and VINS-Fusion publish odometry with default (reliable) or sensor QoS;
    // keep_last(50) with best_effort subscribes compatibly to both Reliable and BestEffort publishers.
    auto sub_qos = rclcpp::SensorDataQoS().keep_last(50);
    auto pub_qos = rclcpp::SensorDataQoS().keep_last(20);

    publisher_ = create_publisher<px4_msgs::msg::VehicleOdometry>(output_topic, pub_qos);
    subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      input_topic, sub_qos,
      std::bind(&OdomToPx4::on_odom, this, std::placeholders::_1));

    // VINS-Fusion may be launched via euroc.launch.py (/vins_estimator/imu_propagate)
    // or directly with -r __ns:=/vins (/vins/imu_propagate). Subscribe to the alternate
    // namespace automatically when one of the two standard VINS topics is configured.
    if (vins_fusion_input) {
      std::string alt_topic;
      if (input_topic == "/vins_estimator/imu_propagate") {
        alt_topic = "/vins/imu_propagate";
      } else if (input_topic == "/vins/imu_propagate") {
        alt_topic = "/vins_estimator/imu_propagate";
      }
      if (!alt_topic.empty()) {
        alt_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
          alt_topic, sub_qos,
          std::bind(&OdomToPx4::on_odom, this, std::placeholders::_1));
      }
    }

    last_report_ = std::chrono::steady_clock::now();
    diagnostics_timer_ = create_wall_timer(
      std::chrono::duration<double>(period), std::bind(&OdomToPx4::report, this));

    RCLCPP_INFO(
      get_logger(),
      "%s -> %s; source=%s, world_frame=G_FLU->W_FRD (POSE_FRAME_FRD), "
      "vel_frame=%s, body_frame=%s->BODY_FRD, max_rate=%.1f Hz, jump_thresh=%.2f m",
      subscription_->get_topic_name(), publisher_->get_topic_name(),
      vins_fusion_input ? "VINS-Fusion" : "OpenVINS",
      vins_fusion_input ?
      "G_FLU->BODY_FRD (VELOCITY_FRAME_BODY_FRD)" :
      "BODY (VELOCITY_FRAME_BODY_FRD)",
      imu_is_flu ? "FLU" : "FRD", max_publish_rate_hz, max_position_jump_m);
  }

  void report()
  {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - last_report_).count();
    const uint64_t published = converter_->published_count();
    const double pub_hz = elapsed > 0.0 ? (published - last_published_) / elapsed : 0.0;
    const double in_hz = elapsed > 0.0 ? (received_ - last_received_) / elapsed : 0.0;
    last_report_ = now;
    last_published_ = published;

    std::ostringstream rejected;
    for (size_t i = 1; i < static_cast<size_t>(OdomStatus::kCount); ++i) {
      const auto s = static_cast<OdomStatus>(i);
      if (s == OdomStatus::kThrottled) {
        continue;
      }
      const uint64_t count = converter_->reject_count(s);
      if (count > 0) {
        rejected << " reject_" << odom_status_name(s) << '=' << count;
      }
    }

    if (published > 0) {
      const auto & pos = converter_->last_position_frd();
      const auto & vel = converter_->last_velocity_frd();
      const auto & q = converter_->last_published_q();
      double roll_deg = 0.0;
      double pitch_deg = 0.0;
      double yaw_deg = 0.0;
      quat_to_euler_deg(q, roll_deg, pitch_deg, yaw_deg);

      RCLCPP_INFO(
        get_logger(),
        "in=%.1fHz pub=%.1fHz (total=%llu) pos_FRD=(%+.2f,%+.2f,%+.2f)m "
        "vel_FRD=(%+.2f,%+.2f,%+.2f)m/s rpy_FRD=(%+.1f,%+.1f,%+.1f)deg resets=%u%s",
        in_hz, pub_hz,
        static_cast<unsigned long long>(published),
        pos[0], pos[1], pos[2],
        static_cast<double>(vel[0]), static_cast<double>(vel[1]), static_cast<double>(vel[2]),
        roll_deg, pitch_deg, yaw_deg,
        static_cast<unsigned>(converter_->reset_counter()),
        rejected.str().c_str());
    } else {
      RCLCPP_WARN(
        get_logger(),
        "Waiting for %s odometry on %s (received=%llu%s)...",
        converter_->vins_fusion_input() ? "VINS-Fusion" : "OpenVINS",
        subscription_->get_topic_name(),
        static_cast<unsigned long long>(received_),
        rejected.str().c_str());
    }

    last_received_ = received_;
  }

private:
  static void quat_to_euler_deg(
    const std::array<float, 4> & q,
    double & roll_deg,
    double & pitch_deg,
    double & yaw_deg) noexcept
  {
    const double w = static_cast<double>(q[0]);
    const double x = static_cast<double>(q[1]);
    const double y = static_cast<double>(q[2]);
    const double z = static_cast<double>(q[3]);
    constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

    roll_deg = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)) * kRadToDeg;
    const double sinp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
    pitch_deg = std::asin(sinp) * kRadToDeg;
    yaw_deg = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)) * kRadToDeg;
  }

  void on_odom(const nav_msgs::msg::Odometry::ConstSharedPtr input)
  {
    ++received_;
    px4_msgs::msg::VehicleOdometry output;
    const auto status = converter_->convert(*input, output);
    if (status == OdomStatus::kThrottled) {
      return;
    }
    if (status != OdomStatus::kOk) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Rejected odometry sample: %s (sec=%d, nanosec=%u)",
        odom_status_name(status), input->header.stamp.sec, input->header.stamp.nanosec);
      return;
    }

    if (converter_->last_jump_detected()) {
      RCLCPP_WARN(
        get_logger(),
        "Position jump of %.2f m detected; incremented reset_counter to %u",
        converter_->last_jump_m(),
        static_cast<unsigned>(converter_->reset_counter()));
    }

    publisher_->publish(output);
  }

  std::unique_ptr<OdomConverter> converter_;
  rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr alt_subscription_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  uint64_t received_{0};
  uint64_t last_published_{0};
  uint64_t last_received_{0};
  std::chrono::steady_clock::time_point last_report_;
};

}  // namespace px4_imu_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<px4_imu_bridge::OdomToPx4>();
    rclcpp::spin(node);
    node->report();
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("px4_odom_to_px4"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}

