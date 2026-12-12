#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/timesync_status.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace px4_imu_bridge
{

enum class Status : uint8_t
{
  kOk = 0,
  kInvalidTimestamp,
  kTimestampReversed,
  kDuplicateTimestamp,
  kInvalidAccelerometer,
  kAsynchronousAccelerometer,
  kInvalidIntegrationPeriod,
  kSensorClipping,
  kNonfiniteMeasurement,
  kTimesyncNotReady,
  kCount
};

constexpr const char * status_name(Status status) noexcept
{
  switch (status) {
    case Status::kOk:
      return "ok";
    case Status::kInvalidTimestamp:
      return "invalid_timestamp";
    case Status::kTimestampReversed:
      return "timestamp_reversed";
    case Status::kDuplicateTimestamp:
      return "duplicate_timestamp";
    case Status::kInvalidAccelerometer:
      return "invalid_accelerometer";
    case Status::kAsynchronousAccelerometer:
      return "asynchronous_accelerometer";
    case Status::kInvalidIntegrationPeriod:
      return "invalid_integration_period";
    case Status::kSensorClipping:
      return "sensor_clipping";
    case Status::kNonfiniteMeasurement:
      return "nonfinite_measurement";
    case Status::kTimesyncNotReady:
      return "timesync_not_ready";
    case Status::kCount:
      break;
  }
  return "unknown";
}

// DDS maps the PX4 sample timestamp into the host Unix clock domain.
// This converter preserves hardware sample timestamps, supports optional FRD->FLU
// rotation, interpolates bounded accelerometer phase offsets, and audits timing
// against hardware integration periods for Allan variance and Kalibr calibration.
class Converter
{
public:
  // Minimum valid Unix epoch timestamp: 2020-01-01 00:00:00 UTC (rejects PX4 boot time).
  static constexpr uint64_t kMinUnixEpochSec = 1577836800ULL;
  static constexpr double kStandardGravityMps2 = 9.80665;
  static constexpr double kGravityToleranceMps2 = 0.5;

  explicit Converter(
    bool use_flu_frame = false,
    int32_t max_accel_gyro_skew_us = 5000,
    int64_t max_dt_jitter_us = 500,
    size_t gravity_check_samples = 200,
    uint32_t max_timesync_rtt_us = 10000,
    int64_t max_timesync_offset_jump_us = 500,
    size_t required_timesync_streak = 3,
    bool reject_on_clipping = false)
  : use_flu_frame_(use_flu_frame),
    max_accel_gyro_skew_us_(max_accel_gyro_skew_us),
    max_dt_jitter_us_(max_dt_jitter_us),
    gravity_check_samples_(gravity_check_samples),
    max_timesync_rtt_us_(max_timesync_rtt_us),
    max_timesync_offset_jump_us_(max_timesync_offset_jump_us),
    required_timesync_streak_(required_timesync_streak),
    reject_on_clipping_(reject_on_clipping)
  {
    if (max_accel_gyro_skew_us_ < 0 || max_accel_gyro_skew_us_ > 100000) {
      throw std::invalid_argument("max_accel_gyro_skew_us must be in [0, 100000]");
    }
    if (max_dt_jitter_us_ <= 0 || max_dt_jitter_us_ > 50000) {
      throw std::invalid_argument("max_dt_jitter_us must be in (0, 50000]");
    }
    if (gravity_check_samples_ == 0) {
      throw std::invalid_argument("gravity_check_samples must be > 0");
    }
  }

  void update_timesync(const px4_msgs::msg::TimesyncStatus & status) noexcept
  {
    if (status.source_protocol != px4_msgs::msg::TimesyncStatus::SOURCE_PROTOCOL_DDS) {
      return;
    }
    ++timesync_messages_;
    last_rtt_us_ = status.round_trip_time;

    if (status.estimated_offset == 0) {
      if (timesync_ready_) {
        ++timesync_unstable_events_;
      }
      timesync_ready_ = false;
      timesync_stable_streak_ = 0;
      has_prev_timesync_ = false;
      return;
    }

    if (has_prev_timesync_) {
      const int64_t jump_us = std::abs(status.estimated_offset - prev_estimated_offset_);
      last_timesync_jump_us_ = jump_us;
      if (status.round_trip_time <= max_timesync_rtt_us_ &&
        jump_us <= max_timesync_offset_jump_us_)
      {
        ++timesync_stable_streak_;
        if (timesync_stable_streak_ >= required_timesync_streak_) {
          timesync_ready_ = true;
        }
      } else {
        if (timesync_ready_ && jump_us > max_timesync_offset_jump_us_) {
          ++timesync_unstable_events_;
        }
        timesync_stable_streak_ = 0;
      }
    } else if (status.round_trip_time <= max_timesync_rtt_us_) {
      timesync_stable_streak_ = 1;
      if (required_timesync_streak_ <= 1) {
        timesync_ready_ = true;
      }
    }

    prev_estimated_offset_ = status.estimated_offset;
    has_prev_timesync_ = true;
  }

  Status convert(
    const px4_msgs::msg::SensorCombined & input,
    const std::string & frame_id,
    sensor_msgs::msg::Imu & output,
    bool enforce_timesync_gate = false)
  {
    if (enforce_timesync_gate && !timesync_ready_) {
      return reject(Status::kTimesyncNotReady);
    }

    const uint64_t seconds = input.timestamp / 1000000ULL;
    if (input.timestamp == 0 || seconds < kMinUnixEpochSec ||
      seconds > static_cast<uint64_t>(std::numeric_limits<int32_t>::max()))
    {
      return reject(Status::kInvalidTimestamp);
    }

    if (initialized_) {
      if (input.timestamp < last_timestamp_us_) {
        // Keep the high-water mark and drop reversed sample; automatically resume
        // once incoming timestamps advance past last_timestamp_us_.
        return reject(Status::kTimestampReversed);
      }
      if (input.timestamp == last_timestamp_us_) {
        return reject(Status::kDuplicateTimestamp);
      }
    }

    if (input.accelerometer_timestamp_relative ==
      px4_msgs::msg::SensorCombined::RELATIVE_TIMESTAMP_INVALID)
    {
      return reject(Status::kInvalidAccelerometer);
    }
    if (std::abs(static_cast<int64_t>(input.accelerometer_timestamp_relative)) >
      static_cast<int64_t>(max_accel_gyro_skew_us_))
    {
      return reject(Status::kAsynchronousAccelerometer);
    }

    if (input.gyro_integral_dt == 0 || input.accelerometer_integral_dt == 0) {
      return reject(Status::kInvalidIntegrationPeriod);
    }
    for (size_t i = 0; i < 3; ++i) {
      if (!std::isfinite(input.gyro_rad[i]) || !std::isfinite(input.accelerometer_m_s2[i])) {
        return reject(Status::kNonfiniteMeasurement);
      }
    }
    last_clipped_ = (input.accelerometer_clipping != 0 || input.gyro_clipping != 0);
    if (last_clipped_) {
      ++clipping_count_;
      if (reject_on_clipping_) {
        return reject(Status::kSensorClipping);
      }
    }

    uint64_t dropped = 0;
    last_jitter_exceeded_ = false;
    last_calibration_changed_ = false;

    if (initialized_) {
      if (input.accel_calibration_count != accel_calibration_count_ ||
        input.gyro_calibration_count != gyro_calibration_count_)
      {
        ++calibration_changes_;
        last_calibration_changed_ = true;
        accel_calibration_count_ = input.accel_calibration_count;
        gyro_calibration_count_ = input.gyro_calibration_count;
      }

      const uint64_t dt_us = input.timestamp - last_timestamp_us_;
      const uint64_t expected_dt_us = input.gyro_integral_dt;
      const uint64_t nearest_multiple =
        std::max<uint64_t>(1ULL, (dt_us + expected_dt_us / 2ULL) / expected_dt_us);
      dropped = nearest_multiple - 1ULL;
      dropped_samples_ += dropped;

      const int64_t jitter_us = std::abs(
        static_cast<int64_t>(dt_us) - static_cast<int64_t>(nearest_multiple * expected_dt_us));
      last_jitter_us_ = jitter_us;
      if (jitter_us > max_dt_jitter_us_) {
        ++timesync_jitter_count_;
        last_jitter_exceeded_ = true;
      }

      if (dt_us > max_gap_us_) {
        max_gap_us_ = dt_us;
      }
      if (dt_us > 20000ULL) {
        ++gaps_over_20ms_;
      }
    } else {
      first_timestamp_us_ = input.timestamp;
      accel_calibration_count_ = input.accel_calibration_count;
      gyro_calibration_count_ = input.gyro_calibration_count;
    }

    // Align accelerometer to gyro timestamp via first-order linear interpolation
    // when accelerometer_timestamp_relative is non-zero and samples are contiguous.
    const int64_t curr_accel_time_us =
      static_cast<int64_t>(input.timestamp) +
      static_cast<int64_t>(input.accelerometer_timestamp_relative);
    std::array<double, 3> raw_accel = {
      static_cast<double>(input.accelerometer_m_s2[0]),
      static_cast<double>(input.accelerometer_m_s2[1]),
      static_cast<double>(input.accelerometer_m_s2[2])};
    std::array<double, 3> aligned_accel = raw_accel;

    if (initialized_ && input.accelerometer_timestamp_relative != 0 &&
      dropped == 0 && curr_accel_time_us > last_accel_timestamp_us_)
    {
      const double span_us = static_cast<double>(curr_accel_time_us - last_accel_timestamp_us_);
      const double alpha =
        static_cast<double>(static_cast<int64_t>(input.timestamp) - last_accel_timestamp_us_) /
        span_us;
      if (alpha >= 0.0 && alpha <= 1.5) {
        for (size_t i = 0; i < 3; ++i) {
          aligned_accel[i] = last_accel_m_s2_[i] + alpha * (raw_accel[i] - last_accel_m_s2_[i]);
        }
        ++interpolated_accel_count_;
      }
    }

    last_accel_timestamp_us_ = curr_accel_time_us;
    last_accel_m_s2_ = raw_accel;

    const double axis_sign = use_flu_frame_ ? -1.0 : 1.0;
    output = sensor_msgs::msg::Imu{};
    output.header.stamp.sec = static_cast<int32_t>(seconds);
    output.header.stamp.nanosec = static_cast<uint32_t>(input.timestamp % 1000000ULL) * 1000U;
    output.header.frame_id = frame_id;
    output.angular_velocity.x = static_cast<double>(input.gyro_rad[0]);
    output.angular_velocity.y = axis_sign * static_cast<double>(input.gyro_rad[1]);
    output.angular_velocity.z = axis_sign * static_cast<double>(input.gyro_rad[2]);
    output.linear_acceleration.x = aligned_accel[0];
    output.linear_acceleration.y = axis_sign * aligned_accel[1];
    output.linear_acceleration.z = axis_sign * aligned_accel[2];
    output.orientation.w = 1.0;
    output.orientation_covariance[0] = -1.0;  // Orientation is not measured.

    if (gravity_samples_ < gravity_check_samples_) {
      const double norm = std::sqrt(
        aligned_accel[0] * aligned_accel[0] +
        aligned_accel[1] * aligned_accel[1] +
        aligned_accel[2] * aligned_accel[2]);
      gravity_norm_sum_ += norm;
      ++gravity_samples_;
    }

    last_timestamp_us_ = input.timestamp;
    initialized_ = true;
    ++accepted_count_;
    return Status::kOk;
  }

  void set_reject_on_clipping(bool reject_on_clipping) noexcept
  {
    reject_on_clipping_ = reject_on_clipping;
  }
  bool reject_on_clipping() const noexcept {return reject_on_clipping_;}
  uint64_t clipping_count() const noexcept {return clipping_count_;}
  bool last_clipped() const noexcept {return last_clipped_;}

  bool use_flu_frame() const noexcept {return use_flu_frame_;}
  uint64_t first_timestamp_us() const noexcept {return first_timestamp_us_;}
  uint64_t last_timestamp_us() const noexcept {return last_timestamp_us_;}
  uint64_t accepted_count() const noexcept {return accepted_count_;}
  uint64_t reject_count(Status s) const noexcept
  {
    return reject_counts_[static_cast<size_t>(s)];
  }
  uint64_t dropped_samples() const noexcept {return dropped_samples_;}
  uint64_t max_gap_us() const noexcept {return max_gap_us_;}
  uint64_t gaps_over_20ms() const noexcept {return gaps_over_20ms_;}
  uint64_t timesync_jitter_count() const noexcept {return timesync_jitter_count_;}
  int64_t last_jitter_us() const noexcept {return last_jitter_us_;}
  bool last_jitter_exceeded() const noexcept {return last_jitter_exceeded_;}
  uint64_t calibration_changes() const noexcept {return calibration_changes_;}
  bool last_calibration_changed() const noexcept {return last_calibration_changed_;}
  uint64_t interpolated_accel_count() const noexcept {return interpolated_accel_count_;}

  bool timesync_ready() const noexcept {return timesync_ready_;}
  uint64_t timesync_messages() const noexcept {return timesync_messages_;}
  uint64_t timesync_unstable_events() const noexcept {return timesync_unstable_events_;}
  uint32_t last_rtt_us() const noexcept {return last_rtt_us_;}
  int64_t last_timesync_jump_us() const noexcept {return last_timesync_jump_us_;}

  bool gravity_check_ready() const noexcept {return gravity_samples_ >= gravity_check_samples_;}
  double mean_gravity_norm() const noexcept
  {
    return gravity_samples_ > 0 ? gravity_norm_sum_ / static_cast<double>(gravity_samples_) : 0.0;
  }
  bool gravity_norm_valid() const noexcept
  {
    return gravity_samples_ > 0 &&
           std::abs(mean_gravity_norm() - kStandardGravityMps2) <= kGravityToleranceMps2;
  }

  double effective_hz() const noexcept
  {
    if (accepted_count_ < 2 || last_timestamp_us_ <= first_timestamp_us_) {
      return 0.0;
    }
    const double span_sec = static_cast<double>(last_timestamp_us_ - first_timestamp_us_) * 1e-6;
    return static_cast<double>(accepted_count_ - 1) / span_sec;
  }

  bool is_calibration_valid(uint64_t max_allowed_gap_us = 50000ULL) const noexcept
  {
    return accepted_count_ >= 2 &&
           clipping_count_ == 0 &&
           reject_count(Status::kSensorClipping) == 0 &&
           reject_count(Status::kTimestampReversed) == 0 &&
           calibration_changes_ == 0 &&
           timesync_unstable_events_ == 0 &&
           max_gap_us_ <= max_allowed_gap_us;
  }

private:
  Status reject(Status s) noexcept
  {
    ++reject_counts_[static_cast<size_t>(s)];
    return s;
  }

  bool use_flu_frame_{false};
  int32_t max_accel_gyro_skew_us_{5000};
  int64_t max_dt_jitter_us_{500};
  size_t gravity_check_samples_{200};
  uint32_t max_timesync_rtt_us_{10000};
  int64_t max_timesync_offset_jump_us_{500};
  size_t required_timesync_streak_{3};
  bool reject_on_clipping_{false};

  bool initialized_{false};
  bool last_clipped_{false};
  uint64_t clipping_count_{0};
  uint64_t first_timestamp_us_{0};
  uint64_t last_timestamp_us_{0};
  int64_t last_accel_timestamp_us_{0};
  std::array<double, 3> last_accel_m_s2_{0.0, 0.0, 0.0};
  uint8_t accel_calibration_count_{0};
  uint8_t gyro_calibration_count_{0};

  uint64_t accepted_count_{0};
  std::array<uint64_t, static_cast<size_t>(Status::kCount)> reject_counts_{};
  uint64_t dropped_samples_{0};
  uint64_t max_gap_us_{0};
  uint64_t gaps_over_20ms_{0};
  uint64_t timesync_jitter_count_{0};
  int64_t last_jitter_us_{0};
  bool last_jitter_exceeded_{false};
  uint64_t calibration_changes_{0};
  bool last_calibration_changed_{false};
  uint64_t interpolated_accel_count_{0};

  size_t gravity_samples_{0};
  double gravity_norm_sum_{0.0};

  bool timesync_ready_{false};
  bool has_prev_timesync_{false};
  int64_t prev_estimated_offset_{0};
  size_t timesync_stable_streak_{0};
  uint64_t timesync_messages_{0};
  uint64_t timesync_unstable_events_{0};
  uint32_t last_rtt_us_{0};
  int64_t last_timesync_jump_us_{0};
};

}  // namespace px4_imu_bridge
