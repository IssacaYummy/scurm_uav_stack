#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>

namespace px4_imu_bridge
{

enum class OdomStatus : uint8_t
{
  kOk = 0,
  kInvalidTimestamp,
  kTimestampReversed,
  kDuplicateTimestamp,
  kNonfinitePose,
  kInvalidQuaternion,
  kNonfiniteTwist,
  kThrottled,
  kCount
};

constexpr const char * odom_status_name(OdomStatus status) noexcept
{
  switch (status) {
    case OdomStatus::kOk:
      return "ok";
    case OdomStatus::kInvalidTimestamp:
      return "invalid_timestamp";
    case OdomStatus::kTimestampReversed:
      return "timestamp_reversed";
    case OdomStatus::kDuplicateTimestamp:
      return "duplicate_timestamp";
    case OdomStatus::kNonfinitePose:
      return "nonfinite_pose";
    case OdomStatus::kInvalidQuaternion:
      return "invalid_quaternion";
    case OdomStatus::kNonfiniteTwist:
      return "nonfinite_twist";
    case OdomStatus::kThrottled:
      return "throttled";
    case OdomStatus::kCount:
      break;
  }
  return "unknown";
}

// Converts OpenVINS (/ov_msckf/odomimu) or VINS-Fusion (/vins_estimator/imu_propagate)
// nav_msgs::msg::Odometry into PX4 px4_msgs::msg::VehicleOdometry
// (/fmu/in/vehicle_visual_odometry).
//
// Coordinate frames:
// - Both OpenVINS ("global") and VINS-Fusion ("vins_world") use a gravity-aligned
//   world frame G with gravity along -Z_G (FLU / Z-up world).
// - When px4_imu_bridge runs with use_flu_frame=false (default), the IMU body frame I
//   is FRD (Forward-Right-Down).
// - PX4 EKF2 External Vision expects POSE_FRAME_FRD (Z-down world frame W) and
//   q = [w, x, y, z] representing R_{I_FRD -> W_FRD}.
// - With S = diag(1, -1, -1) (180 deg rotation about X-axis, q_S = [0, 1, 0, 0]):
//     p_W = S * p_G = [x, -y, -z]
//     q_{I_FRD -> W_FRD} = q_S * q_{I_FRD -> G_FLU} = [-qx, qw, -qz, qy]
//   (If imu_is_flu=true, q_{I_FRD -> W_FRD} = q_S * q_{I_FLU -> G_FLU} * q_S^{-1} = [qw, qx, -qy, -qz]).
// - Velocity & covariance differences:
//   * OpenVINS (vins_fusion_input=false): twist.linear and twist.angular are expressed in the
//     IMU body frame I (VELOCITY_FRAME_BODY_FRD), and pose/twist covariances are populated.
//   * VINS-Fusion (vins_fusion_input=true): twist.linear is expressed in the FLU world frame G.
//     We transform v_G -> v_W = S * v_G = [vx, -vy, -vz] and rotate into the IMU body frame
//     v_{I_FRD} = R_{I_FRD -> W_FRD}^T * v_W with VELOCITY_FRAME_BODY_FRD (which also avoids
//     PX4 EKF2's ExternalVisionVel::fuseVelocity bug where local-frame EV velocity passes
//     aid_src.timestamp=0 instead of _sample.time_us and suppresses estimator_aid_src_ev_vel logging);
//     twist.angular and covariances are unpopulated (all zeros) and must be set to NaN so PX4 EKF2
//     uses parameter noise.
class OdomConverter
{
public:
  static constexpr uint64_t kMinUnixEpochSec = 1577836800ULL;
  static constexpr float kMinVariance = 1e-6F;
  static constexpr float kMaxVariance = 1e4F;

  explicit OdomConverter(
    bool imu_is_flu = false,
    double max_publish_rate_hz = 30.0,
    double max_position_jump_m = 1.0,
    bool vins_fusion_input = false)
  : imu_is_flu_(imu_is_flu),
    vins_fusion_input_(vins_fusion_input),
    max_publish_rate_hz_(max_publish_rate_hz),
    max_position_jump_m_(max_position_jump_m)
  {
    if (!std::isfinite(max_publish_rate_hz_) || max_publish_rate_hz_ < 0.0 ||
      max_publish_rate_hz_ > 1000.0)
    {
      throw std::invalid_argument("max_publish_rate_hz must be in [0, 1000]");
    }
    if (!std::isfinite(max_position_jump_m_) || max_position_jump_m_ <= 0.0) {
      throw std::invalid_argument("max_position_jump_m must be > 0");
    }
    if (max_publish_rate_hz_ > 0.0) {
      // Allow a 2% margin so nominal period jitter does not skip every other sample.
      min_publish_period_us_ = static_cast<uint64_t>(0.98 * 1e6 / max_publish_rate_hz_);
    }
  }

  OdomStatus convert(
    const nav_msgs::msg::Odometry & input,
    px4_msgs::msg::VehicleOdometry & output)
  {
    if (input.header.stamp.sec < 0 ||
      static_cast<uint64_t>(input.header.stamp.sec) < kMinUnixEpochSec ||
      input.header.stamp.nanosec >= 1000000000U)
    {
      return reject(OdomStatus::kInvalidTimestamp);
    }

    const uint64_t ts_us =
      static_cast<uint64_t>(input.header.stamp.sec) * 1000000ULL +
      static_cast<uint64_t>(input.header.stamp.nanosec) / 1000ULL;

    if (initialized_) {
      if (ts_us < last_input_timestamp_us_) {
        return reject(OdomStatus::kTimestampReversed);
      }
      if (ts_us == last_input_timestamp_us_) {
        return reject(OdomStatus::kDuplicateTimestamp);
      }
    }

    const auto & pos = input.pose.pose.position;
    const auto & ori = input.pose.pose.orientation;
    if (!std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(pos.z) ||
      !std::isfinite(ori.x) || !std::isfinite(ori.y) || !std::isfinite(ori.z) ||
      !std::isfinite(ori.w))
    {
      return reject(OdomStatus::kNonfinitePose);
    }

    const double q_norm = std::sqrt(
      ori.x * ori.x + ori.y * ori.y + ori.z * ori.z + ori.w * ori.w);
    if (!std::isfinite(q_norm) || std::abs(q_norm - 1.0) > 0.05) {
      return reject(OdomStatus::kInvalidQuaternion);
    }

    const auto & lin = input.twist.twist.linear;
    const auto & ang = input.twist.twist.angular;
    if (!std::isfinite(lin.x) || !std::isfinite(lin.y) || !std::isfinite(lin.z) ||
      !std::isfinite(ang.x) || !std::isfinite(ang.y) || !std::isfinite(ang.z))
    {
      return reject(OdomStatus::kNonfiniteTwist);
    }

    last_input_timestamp_us_ = ts_us;

    if (initialized_ && min_publish_period_us_ > 0 &&
      (ts_us - last_published_timestamp_us_) < min_publish_period_us_)
    {
      return reject(OdomStatus::kThrottled);
    }

    // Transform FLU world position G to FRD world position W: p_W = S * p_G = (x, -y, -z).
    const std::array<double, 3> pos_frd = {pos.x, -pos.y, -pos.z};

    last_jump_detected_ = false;
    if (initialized_) {
      const double dx = pos_frd[0] - last_position_frd_[0];
      const double dy = pos_frd[1] - last_position_frd_[1];
      const double dz = pos_frd[2] - last_position_frd_[2];
      const double step_m = std::sqrt(dx * dx + dy * dy + dz * dz);
      if (step_m > max_position_jump_m_) {
        ++reset_counter_;
        ++position_jumps_;
        last_jump_detected_ = true;
        last_jump_m_ = step_m;
      }
      const uint64_t dt_us = ts_us - last_published_timestamp_us_;
      if (dt_us > max_publish_gap_us_) {
        max_publish_gap_us_ = dt_us;
      }
    } else {
      first_timestamp_us_ = ts_us;
    }

    // Normalize input quaternion and transform to R_{I_FRD -> W_FRD}.
    const double qx = ori.x / q_norm;
    const double qy = ori.y / q_norm;
    const double qz = ori.z / q_norm;
    const double qw = ori.w / q_norm;

    double pw = 0.0;
    double px = 0.0;
    double py = 0.0;
    double pz = 0.0;
    if (!imu_is_flu_) {
      // I is already FRD; left-multiply by q_S = (w=0, x=1, y=0, z=0):
      // (0, 1, 0, 0) * (qw, qx, qy, qz) = (-qx, qw, -qz, qy)
      pw = -qx;
      px = qw;
      py = -qz;
      pz = qy;
    } else {
      // Both I and G are FLU; similarity transform S * R * S^T negates y and z components:
      pw = qw;
      px = qx;
      py = -qy;
      pz = -qz;
    }

    // Canonicalize scalar part >= 0 and re-normalize in float32 to satisfy PX4 EKF2 1e-5 norm check.
    if (pw < 0.0) {
      pw = -pw;
      px = -px;
      py = -py;
      pz = -pz;
    }
    float fw = static_cast<float>(pw);
    float fx = static_cast<float>(px);
    float fy = static_cast<float>(py);
    float fz = static_cast<float>(pz);
    const float fnorm = std::sqrt(fw * fw + fx * fx + fy * fy + fz * fz);
    if (fnorm > 0.0F) {
      fw /= fnorm;
      fx /= fnorm;
      fy /= fnorm;
      fz /= fnorm;
    }

    const double body_sign = imu_is_flu_ ? -1.0 : 1.0;

    output = px4_msgs::msg::VehicleOdometry{};
    output.timestamp = ts_us;
    output.timestamp_sample = ts_us;
    output.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_FRD;
    output.position = {
      static_cast<float>(pos_frd[0]),
      static_cast<float>(pos_frd[1]),
      static_cast<float>(pos_frd[2])};
    output.q = {fw, fx, fy, fz};

    if (vins_fusion_input_) {
      // VINS-Fusion publishes twist.linear in the Z-up world frame G_FLU (visualization.cpp:
      // odometry.twist.twist.linear = Vs / latest_V) and leaves twist.angular and pose/twist
      // covariances unpopulated (all zeros). Transform world velocity G_FLU -> W_FRD via
      // S = diag(1, -1, -1) and rotate into BODY_FRD via R_{I_FRD -> W_FRD}^T so PX4 EKF2 uses
      // EvVelBodyFrameFrd (avoiding PX4's ExternalVisionVel::fuseVelocity timestamp=0 bug that
      // prevents estimator_aid_src_ev_vel from being published/logged). Set unpopulated angular
      // velocity and variances to NaN so PX4 EKF2 falls back to EKF2_EVP/EVV/EVA_NOISE.
      constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
      const double v_wx = lin.x;
      const double v_wy = -lin.y;
      const double v_wz = -lin.z;
      const double qw_d = static_cast<double>(fw);
      const double qx_d = static_cast<double>(fx);
      const double qy_d = static_cast<double>(fy);
      const double qz_d = static_cast<double>(fz);
      const double v_bx =
        (1.0 - 2.0 * (qy_d * qy_d + qz_d * qz_d)) * v_wx +
        2.0 * (qx_d * qy_d + qw_d * qz_d) * v_wy +
        2.0 * (qx_d * qz_d - qw_d * qy_d) * v_wz;
      const double v_by =
        2.0 * (qx_d * qy_d - qw_d * qz_d) * v_wx +
        (1.0 - 2.0 * (qx_d * qx_d + qz_d * qz_d)) * v_wy +
        2.0 * (qy_d * qz_d + qw_d * qx_d) * v_wz;
      const double v_bz =
        2.0 * (qx_d * qz_d + qw_d * qy_d) * v_wx +
        2.0 * (qy_d * qz_d - qw_d * qx_d) * v_wy +
        (1.0 - 2.0 * (qx_d * qx_d + qy_d * qy_d)) * v_wz;

      output.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_BODY_FRD;
      output.velocity = {
        static_cast<float>(v_bx),
        static_cast<float>(v_by),
        static_cast<float>(v_bz)};
      output.angular_velocity = {kNaN, kNaN, kNaN};
      output.position_variance = {kNaN, kNaN, kNaN};
      output.orientation_variance = {kNaN, kNaN, kNaN};
      output.velocity_variance = {kNaN, kNaN, kNaN};
    } else {
      output.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_BODY_FRD;
      output.velocity = {
        static_cast<float>(lin.x),
        static_cast<float>(body_sign * lin.y),
        static_cast<float>(body_sign * lin.z)};
      output.angular_velocity = {
        static_cast<float>(ang.x),
        static_cast<float>(body_sign * ang.y),
        static_cast<float>(body_sign * ang.z)};

      output.position_variance = {
        sanitize_variance(input.pose.covariance[0]),
        sanitize_variance(input.pose.covariance[7]),
        sanitize_variance(input.pose.covariance[14])};
      output.orientation_variance = {
        sanitize_variance(input.pose.covariance[21]),
        sanitize_variance(input.pose.covariance[28]),
        sanitize_variance(input.pose.covariance[35])};
      output.velocity_variance = {
        sanitize_variance(input.twist.covariance[0]),
        sanitize_variance(input.twist.covariance[7]),
        sanitize_variance(input.twist.covariance[14])};
    }

    output.reset_counter = reset_counter_;
    output.quality = 100;

    last_position_frd_ = pos_frd;
    last_velocity_frd_ = output.velocity;
    last_published_q_ = output.q;
    last_published_timestamp_us_ = ts_us;
    initialized_ = true;
    ++published_count_;
    return OdomStatus::kOk;
  }

  bool imu_is_flu() const noexcept {return imu_is_flu_;}
  bool vins_fusion_input() const noexcept {return vins_fusion_input_;}
  double max_publish_rate_hz() const noexcept {return max_publish_rate_hz_;}
  uint64_t first_timestamp_us() const noexcept {return first_timestamp_us_;}
  uint64_t last_published_timestamp_us() const noexcept {return last_published_timestamp_us_;}
  uint64_t published_count() const noexcept {return published_count_;}
  uint64_t reject_count(OdomStatus s) const noexcept
  {
    return reject_counts_[static_cast<size_t>(s)];
  }
  uint8_t reset_counter() const noexcept {return reset_counter_;}
  uint64_t position_jumps() const noexcept {return position_jumps_;}
  bool last_jump_detected() const noexcept {return last_jump_detected_;}
  double last_jump_m() const noexcept {return last_jump_m_;}
  uint64_t max_publish_gap_us() const noexcept {return max_publish_gap_us_;}
  const std::array<double, 3> & last_position_frd() const noexcept {return last_position_frd_;}
  const std::array<float, 3> & last_velocity_frd() const noexcept {return last_velocity_frd_;}
  const std::array<float, 4> & last_published_q() const noexcept {return last_published_q_;}

private:
  static float sanitize_variance(double v) noexcept
  {
    if (!std::isfinite(v) || v <= static_cast<double>(kMinVariance)) {
      return kMinVariance;
    }
    if (v > static_cast<double>(kMaxVariance)) {
      return kMaxVariance;
    }
    return static_cast<float>(v);
  }

  OdomStatus reject(OdomStatus s) noexcept
  {
    ++reject_counts_[static_cast<size_t>(s)];
    return s;
  }

  bool imu_is_flu_{false};
  bool vins_fusion_input_{false};
  double max_publish_rate_hz_{30.0};
  double max_position_jump_m_{1.0};
  uint64_t min_publish_period_us_{0};

  bool initialized_{false};
  uint64_t first_timestamp_us_{0};
  uint64_t last_input_timestamp_us_{0};
  uint64_t last_published_timestamp_us_{0};
  std::array<double, 3> last_position_frd_{0.0, 0.0, 0.0};
  std::array<float, 3> last_velocity_frd_{0.0F, 0.0F, 0.0F};
  std::array<float, 4> last_published_q_{1.0F, 0.0F, 0.0F, 0.0F};

  uint8_t reset_counter_{0};
  uint64_t position_jumps_{0};
  bool last_jump_detected_{false};
  double last_jump_m_{0.0};
  uint64_t max_publish_gap_us_{0};

  uint64_t published_count_{0};
  std::array<uint64_t, static_cast<size_t>(OdomStatus::kCount)> reject_counts_{};
};

}  // namespace px4_imu_bridge

