#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include "px4_imu_bridge/conversion.hpp"

namespace px4_imu_bridge
{

class SensorCombinedToImu : public rclcpp::Node
{
public:
  SensorCombinedToImu()
  : Node("px4_sensor_combined_to_imu")
  {
    const auto input_topic = declare_parameter<std::string>(
      "input_topic", "/fmu/out/sensor_combined");
    const auto timesync_topic = declare_parameter<std::string>(
      "timesync_topic", "/fmu/out/timesync_status");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/imu");
    const bool use_flu_frame = declare_parameter<bool>("use_flu_frame", false);
    frame_id_ = declare_parameter<std::string>(
      "frame_id", use_flu_frame ? "px4_imu_flu" : "px4_imu_frd");
    if (use_flu_frame && frame_id_ == "px4_imu_frd") {
      frame_id_ = "px4_imu_flu";
    }
    require_timesync_gate_ = declare_parameter<bool>("require_timesync_gate", false);
    const bool reject_on_clipping = declare_parameter<bool>("reject_on_clipping", false);
    const auto max_skew_us = declare_parameter<int64_t>("max_accel_gyro_skew_us", 5000);
    const auto max_jitter_us = declare_parameter<int64_t>("max_dt_jitter_us", 500);
    const auto period = declare_parameter<double>("diagnostics_period_sec", 5.0);

    if (frame_id_.find_first_not_of(" \t\r\n") == std::string::npos) {
      throw std::invalid_argument("frame_id must not be empty");
    }
    if (!std::isfinite(period) || period < 0.1 || period > 3600.0) {
      throw std::invalid_argument("diagnostics_period_sec must be in [0.1, 3600]");
    }

    converter_ = std::make_unique<Converter>(
      use_flu_frame, static_cast<int32_t>(max_skew_us), max_jitter_us);
    converter_->set_reject_on_clipping(reject_on_clipping);

    auto input_qos = rclcpp::SensorDataQoS();
    input_qos.keep_last(100);

    publisher_ = create_publisher<sensor_msgs::msg::Imu>(
      output_topic, rclcpp::QoS(200).reliable().durability_volatile());
    subscription_ = create_subscription<px4_msgs::msg::SensorCombined>(
      input_topic, input_qos,
      std::bind(&SensorCombinedToImu::on_sample, this, std::placeholders::_1));
    timesync_sub_ = create_subscription<px4_msgs::msg::TimesyncStatus>(
      timesync_topic, rclcpp::SensorDataQoS().keep_last(20),
      std::bind(&SensorCombinedToImu::on_timesync, this, std::placeholders::_1));

    last_report_ = std::chrono::steady_clock::now();
    diagnostics_timer_ = create_wall_timer(
      std::chrono::duration<double>(period), std::bind(&SensorCombinedToImu::report, this));

    RCLCPP_INFO(
      get_logger(),
      "%s -> %s; frame=%s (%s), rad/s, m/s^2; preserving hardware timestamp; "
      "timesync_gate=%s, max_skew_us=%lld, max_jitter_us=%lld",
      subscription_->get_topic_name(), publisher_->get_topic_name(), frame_id_.c_str(),
      use_flu_frame ? "FLU" : "FRD", require_timesync_gate_ ? "true" : "false",
      static_cast<long long>(max_skew_us), static_cast<long long>(max_jitter_us));
  }

  void report()
  {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - last_report_).count();
    const uint64_t published = converter_->accepted_count();
    const double hz = elapsed > 0.0 ? (published - last_published_) / elapsed : 0.0;
    last_report_ = now;
    last_published_ = published;

    std::ostringstream rejected;
    for (size_t i = 1; i < static_cast<size_t>(Status::kCount); ++i) {
      const auto s = static_cast<Status>(i);
      const uint64_t count = converter_->reject_count(s);
      if (count > 0) {
        rejected << " reject_" << status_name(s) << '=' << count;
      }
    }

    RCLCPP_INFO(
      get_logger(),
      "received=%llu published=%llu published_hz=%.1f dropped_samples=%llu "
      "sample_gaps_over_20ms=%llu max_published_gap_us=%llu timesync_jitter=%llu "
      "clipping_events=%llu%s",
      static_cast<unsigned long long>(received_),
      static_cast<unsigned long long>(published),
      hz,
      static_cast<unsigned long long>(converter_->dropped_samples()),
      static_cast<unsigned long long>(converter_->gaps_over_20ms()),
      static_cast<unsigned long long>(converter_->max_gap_us()),
      static_cast<unsigned long long>(converter_->timesync_jitter_count()),
      static_cast<unsigned long long>(converter_->clipping_count()),
      rejected.str().c_str());

    if (received_ == last_received_) {
      RCLCPP_WARN(get_logger(), "No input since last report; check Agent, PX4, domain and topic");
    }
    last_received_ = received_;
  }

  void print_calibration_summary()
  {
    report();
    const uint64_t published = converter_->accepted_count();
    const double eff_hz = converter_->effective_hz();
    const double max_gap_ms = static_cast<double>(converter_->max_gap_us()) * 1e-3;
    const uint64_t clipping = converter_->clipping_count();
    const uint64_t reversed = converter_->reject_count(Status::kTimestampReversed);
    const uint64_t cal_changes = converter_->calibration_changes();
    const uint64_t sync_unstable = converter_->timesync_unstable_events();

    RCLCPP_INFO(
      get_logger(),
      "=== Calibration Recording Summary ===\n"
      "  Frame: %s (%s)\n"
      "  Published samples: %llu (interpolated accel: %llu)\n"
      "  Effective rate (Kalibr update_rate): %.2f Hz\n"
      "  Estimated dropped samples: %llu (max gap: %.2f ms)\n"
      "  Timesync jitter events: %llu | Timesync unstable resets: %llu\n"
      "  Clipping: %llu | Time reversals: %llu | Calibration changes: %llu\n"
      "  Mean initial gravity norm: %.3f m/s^2",
      frame_id_.c_str(), converter_->use_flu_frame() ? "FLU" : "FRD",
      static_cast<unsigned long long>(published),
      static_cast<unsigned long long>(converter_->interpolated_accel_count()),
      eff_hz,
      static_cast<unsigned long long>(converter_->dropped_samples()),
      max_gap_ms,
      static_cast<unsigned long long>(converter_->timesync_jitter_count()),
      static_cast<unsigned long long>(sync_unstable),
      static_cast<unsigned long long>(clipping),
      static_cast<unsigned long long>(reversed),
      static_cast<unsigned long long>(cal_changes),
      converter_->mean_gravity_norm());

    if (converter_->is_calibration_valid()) {
      RCLCPP_INFO(
        get_logger(),
        "=== [PASS] CALIBRATION DATA VALID (recommended Kalibr update_rate: %.1f Hz) ===",
        eff_hz);
    } else {
      RCLCPP_ERROR(
        get_logger(),
        "=== [FAIL] CALIBRATION DATA INVALID: clipping=%llu, reversed=%llu, "
        "cal_changes=%llu, sync_unstable=%llu, max_gap=%.2f ms. Please re-record! ===",
        static_cast<unsigned long long>(clipping),
        static_cast<unsigned long long>(reversed),
        static_cast<unsigned long long>(cal_changes),
        static_cast<unsigned long long>(sync_unstable),
        max_gap_ms);
    }
  }

private:
  void on_timesync(const px4_msgs::msg::TimesyncStatus::ConstSharedPtr msg)
  {
    const bool was_ready = converter_->timesync_ready();
    const uint64_t prev_unstable = converter_->timesync_unstable_events();
    converter_->update_timesync(*msg);

    if (!was_ready && converter_->timesync_ready()) {
      RCLCPP_INFO(
        get_logger(),
        "[READY] Timesync stable (rtt=%u us, offset_jump=%lld us), safe to record calibration bag!",
        converter_->last_rtt_us(),
        static_cast<long long>(converter_->last_timesync_jump_us()));
    } else if (!converter_->timesync_ready()) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "[WAIT] Timesync stabilizing (rtt=%u us, estimated_offset=%lld)...",
        msg->round_trip_time, static_cast<long long>(msg->estimated_offset));
    }

    if (converter_->timesync_unstable_events() > prev_unstable) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Timesync instability detected (estimated_offset=%lld, jump_us=%lld, rtt_us=%u)",
        static_cast<long long>(msg->estimated_offset),
        static_cast<long long>(converter_->last_timesync_jump_us()),
        msg->round_trip_time);
    }
  }

  void on_sample(const px4_msgs::msg::SensorCombined::ConstSharedPtr input)
  {
    ++received_;
    sensor_msgs::msg::Imu imu;
    const auto previous_timestamp_us = converter_->last_timestamp_us();
    const auto status = converter_->convert(*input, frame_id_, imu, require_timesync_gate_);
    if (status != Status::kOk) {
      if (status == Status::kTimestampReversed) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Dropped reversed sample: %s (previous_us=%llu, timestamp_us=%llu, delta_us=%lld)",
          status_name(status),
          static_cast<unsigned long long>(previous_timestamp_us),
          static_cast<unsigned long long>(input->timestamp),
          static_cast<long long>(input->timestamp) -
          static_cast<long long>(previous_timestamp_us));
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Rejected sample: %s (timestamp_us=%llu, accel_relative_us=%d)",
          status_name(status),
          static_cast<unsigned long long>(input->timestamp),
          input->accelerometer_timestamp_relative);
      }
      return;
    }

    if (converter_->last_clipped()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Sensor clipping detected (passed through to preserve VIO IMU continuity): "
        "accel_clip=%u, gyro_clip=%u, timestamp_us=%llu",
        input->accelerometer_clipping,
        input->gyro_clipping,
        static_cast<unsigned long long>(input->timestamp));
    }

    if (converter_->last_calibration_changed()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "In-flight IMU calibration counter changed; restart recording for clean calibration data!");
    }

    if (converter_->last_jitter_exceeded()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Timestamp step deviates from gyro_integral_dt (jitter_us=%lld, gyro_dt_us=%u); "
        "check DDS timesync stability!",
        static_cast<long long>(converter_->last_jitter_us()),
        input->gyro_integral_dt);
    }

    if (converter_->gravity_check_ready() && !gravity_reported_) {
      gravity_reported_ = true;
      if (converter_->gravity_norm_valid()) {
        RCLCPP_INFO(
          get_logger(),
          "[GRAVITY OK] Initial gravity norm = %.3f m/s^2 (frame=%s)",
          converter_->mean_gravity_norm(),
          converter_->use_flu_frame() ? "FLU" : "FRD");
      } else {
        RCLCPP_WARN(
          get_logger(),
          "[GRAVITY WARN] Initial gravity norm = %.3f m/s^2 deviates from 9.81 m/s^2; "
          "keep IMU still at startup or verify accelerometer scale!",
          converter_->mean_gravity_norm());
      }
    }

    publisher_->publish(imu);
  }

  std::string frame_id_;
  bool require_timesync_gate_{false};
  bool gravity_reported_{false};
  std::unique_ptr<Converter> converter_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
  rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr subscription_;
  rclcpp::Subscription<px4_msgs::msg::TimesyncStatus>::SharedPtr timesync_sub_;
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
    auto node = std::make_shared<px4_imu_bridge::SensorCombinedToImu>();
    rclcpp::spin(node);
    node->print_calibration_summary();
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("px4_sensor_combined_to_imu"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
