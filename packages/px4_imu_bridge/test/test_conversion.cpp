#include <limits>
#include <gtest/gtest.h>
#include "px4_imu_bridge/conversion.hpp"
#include "px4_imu_bridge/odom_conversion.hpp"

namespace
{
using px4_imu_bridge::Converter;
using px4_imu_bridge::OdomConverter;
using px4_imu_bridge::OdomStatus;
using px4_imu_bridge::Status;
constexpr uint64_t kSampleTimeUs = 1700000000123456ULL;

px4_msgs::msg::SensorCombined sample()
{
  px4_msgs::msg::SensorCombined msg{};
  msg.timestamp = kSampleTimeUs;
  msg.gyro_rad = {0.1F, -0.2F, 0.3F};
  msg.accelerometer_m_s2 = {0.0F, 0.0F, -9.80665F};
  msg.gyro_integral_dt = 5000;
  msg.accelerometer_integral_dt = 5000;
  return msg;
}

TEST(Conversion, PreservesSampleTimeAxesUnitsAndUnknownOrientation)
{
  Converter converter;
  sensor_msgs::msg::Imu output;
  auto input = sample();
  ASSERT_EQ(converter.convert(input, "px4_imu_frd", output), Status::kOk);
  EXPECT_EQ(output.header.stamp.sec, 1700000000);
  EXPECT_EQ(output.header.stamp.nanosec, 123456000U);
  EXPECT_EQ(output.header.frame_id, "px4_imu_frd");
  EXPECT_DOUBLE_EQ(output.angular_velocity.x, static_cast<double>(input.gyro_rad[0]));
  EXPECT_DOUBLE_EQ(output.angular_velocity.y, static_cast<double>(input.gyro_rad[1]));
  EXPECT_DOUBLE_EQ(output.angular_velocity.z, static_cast<double>(input.gyro_rad[2]));
  EXPECT_DOUBLE_EQ(output.linear_acceleration.x, 0.0);
  EXPECT_DOUBLE_EQ(output.linear_acceleration.y, 0.0);
  EXPECT_DOUBLE_EQ(
    output.linear_acceleration.z, static_cast<double>(input.accelerometer_m_s2[2]));
  EXPECT_EQ(output.orientation_covariance[0], -1.0);
  EXPECT_EQ(output.angular_velocity_covariance[0], 0.0);
  EXPECT_EQ(output.linear_acceleration_covariance[0], 0.0);
}

TEST(Conversion, ConvertsFrdToFluFrameWhenEnabled)
{
  Converter converter(true);
  sensor_msgs::msg::Imu output;
  auto input = sample();
  input.accelerometer_m_s2 = {1.0F, -2.0F, -9.81F};
  ASSERT_EQ(converter.convert(input, "px4_imu_flu", output), Status::kOk);
  EXPECT_EQ(output.header.frame_id, "px4_imu_flu");
  EXPECT_DOUBLE_EQ(output.angular_velocity.x, static_cast<double>(input.gyro_rad[0]));
  EXPECT_DOUBLE_EQ(output.angular_velocity.y, -static_cast<double>(input.gyro_rad[1]));
  EXPECT_DOUBLE_EQ(output.angular_velocity.z, -static_cast<double>(input.gyro_rad[2]));
  EXPECT_DOUBLE_EQ(output.linear_acceleration.x, 1.0);
  EXPECT_DOUBLE_EQ(output.linear_acceleration.y, 2.0);
  EXPECT_DOUBLE_EQ(
    output.linear_acceleration.z, -static_cast<double>(input.accelerometer_m_s2[2]));
}

TEST(Conversion, RejectsBootOrInvalidUnixTimestamps)
{
  Converter converter;
  sensor_msgs::msg::Imu output;
  auto input = sample();
  input.timestamp = 1234;  // Boot time must not be accepted as Unix epoch time.
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kInvalidTimestamp);
  input.timestamp = 0;
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kInvalidTimestamp);
  input.timestamp = std::numeric_limits<uint64_t>::max();
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kInvalidTimestamp);
  EXPECT_EQ(converter.reject_count(Status::kInvalidTimestamp), 3U);
}

TEST(Conversion, InterpolatesBoundedAsyncAccelerometerAndRejectsInvalidOrLargeSkew)
{
  Converter converter(false, 5000);
  sensor_msgs::msg::Imu output;
  auto input = sample();
  input.accelerometer_timestamp_relative =
    px4_msgs::msg::SensorCombined::RELATIVE_TIMESTAMP_INVALID;
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kInvalidAccelerometer);

  input.accelerometer_timestamp_relative = 6000;
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kAsynchronousAccelerometer);
  input.accelerometer_timestamp_relative = -6000;
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kAsynchronousAccelerometer);

  // First valid sample at t0 with accel = 0.0 on X axis.
  input = sample();
  input.accelerometer_m_s2 = {0.0F, 0.0F, -9.8F};
  ASSERT_EQ(converter.convert(input, "imu", output), Status::kOk);

  // Second sample 5000 us later, with accel timestamp 5000 us ahead (so gyro timestamp is midpoint).
  input.timestamp += 5000;
  input.accelerometer_timestamp_relative = 5000;
  input.accelerometer_m_s2 = {2.0F, 0.0F, -9.8F};
  ASSERT_EQ(converter.convert(input, "imu", output), Status::kOk);
  EXPECT_NEAR(output.linear_acceleration.x, 1.0, 1e-6);
  EXPECT_EQ(converter.interpolated_accel_count(), 1U);
}

TEST(Conversion, RejectsClippingNonfiniteAndInvalidIntegrationWithoutPoisoningNextSample)
{
  Converter converter;
  sensor_msgs::msg::Imu output;
  auto input = sample();
  // By default (reject_on_clipping = false), clipped samples are passed through
  // so VIO preintegration does not suffer 20-30ms timestamp gaps, while still counting clipping.
  input.gyro_clipping = 1;
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kOk);
  EXPECT_TRUE(converter.last_clipped());
  EXPECT_EQ(converter.clipping_count(), 1U);

  // When reject_on_clipping = true (strict calibration mode), clipped samples are rejected.
  converter.set_reject_on_clipping(true);
  input.timestamp += 5000;
  input.gyro_clipping = 1;
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kSensorClipping);
  input.timestamp += 5000;
  input.gyro_clipping = 0;
  input.accelerometer_clipping = 4;
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kSensorClipping);
  input.timestamp += 5000;
  input.accelerometer_clipping = 0;
  input.gyro_rad[1] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kNonfiniteMeasurement);
  input.timestamp += 5000;
  input.gyro_rad[1] = -0.2F;
  input.accelerometer_m_s2[0] = std::numeric_limits<float>::infinity();
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kNonfiniteMeasurement);
  input.timestamp += 5000;
  input.accelerometer_m_s2[0] = 0.0F;
  input.gyro_integral_dt = 0;
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kInvalidIntegrationPeriod);
  input.timestamp += 5000;
  input.gyro_integral_dt = 5000;
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kOk);
  EXPECT_FALSE(converter.last_clipped());
}

TEST(Conversion, DropsDuplicatesAndReversedTimestampsAndAutoResumes)
{
  Converter converter;
  sensor_msgs::msg::Imu output;
  auto input = sample();
  ASSERT_EQ(converter.convert(input, "imu", output), Status::kOk);
  const auto original = converter.last_timestamp_us();

  EXPECT_EQ(converter.convert(input, "imu", output), Status::kDuplicateTimestamp);

  input.timestamp -= 10000;
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kTimestampReversed);
  EXPECT_EQ(converter.last_timestamp_us(), original);

  input.timestamp += 5000;
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kTimestampReversed);

  input.timestamp += 5000;
  EXPECT_EQ(converter.convert(input, "imu", output), Status::kDuplicateTimestamp);

  input.timestamp += 5000;
  ASSERT_EQ(converter.convert(input, "imu", output), Status::kOk);
  EXPECT_EQ(converter.last_timestamp_us(), input.timestamp);
}

TEST(Conversion, DetectsDroppedSamplesAndTimesyncJitterAgainstGyroIntegralDt)
{
  Converter converter(false, 5000, 500);
  sensor_msgs::msg::Imu output;
  auto input = sample();
  ASSERT_EQ(converter.convert(input, "imu", output), Status::kOk);

  // Normal step: 5000 us -> 0 drops, 0 jitter.
  input.timestamp += 5000;
  ASSERT_EQ(converter.convert(input, "imu", output), Status::kOk);
  EXPECT_EQ(converter.dropped_samples(), 0U);
  EXPECT_EQ(converter.timesync_jitter_count(), 0U);

  // 2 samples dropped: dt = 15000 us (3 * 5000 us) -> 2 drops, 0 jitter.
  input.timestamp += 15000;
  ASSERT_EQ(converter.convert(input, "imu", output), Status::kOk);
  EXPECT_EQ(converter.dropped_samples(), 2U);
  EXPECT_EQ(converter.timesync_jitter_count(), 0U);

  // Non-integer step caused by timesync jump: dt = 6200 us -> jitter = 1200 us > 500 us.
  input.timestamp += 6200;
  ASSERT_EQ(converter.convert(input, "imu", output), Status::kOk);
  EXPECT_EQ(converter.timesync_jitter_count(), 1U);
  EXPECT_TRUE(converter.last_jitter_exceeded());
}

TEST(Conversion, TimesyncGateStabilizesAndDetectsMidRunReset)
{
  Converter converter(false, 5000, 500, 200, 10000, 500, 3);
  sensor_msgs::msg::Imu output;
  auto input = sample();

  // Gate enforced before timesync ready.
  EXPECT_EQ(converter.convert(input, "imu", output, true), Status::kTimesyncNotReady);

  px4_msgs::msg::TimesyncStatus sync{};
  sync.source_protocol = px4_msgs::msg::TimesyncStatus::SOURCE_PROTOCOL_DDS;
  sync.round_trip_time = 2000;
  sync.estimated_offset = 1000000;

  converter.update_timesync(sync);
  EXPECT_FALSE(converter.timesync_ready());
  sync.estimated_offset += 100;
  converter.update_timesync(sync);
  EXPECT_FALSE(converter.timesync_ready());
  sync.estimated_offset += 100;
  converter.update_timesync(sync);
  EXPECT_TRUE(converter.timesync_ready());

  ASSERT_EQ(converter.convert(input, "imu", output, true), Status::kOk);

  // Mid-run filter reset (estimated_offset == 0) marks timesync unstable.
  sync.estimated_offset = 0;
  converter.update_timesync(sync);
  EXPECT_FALSE(converter.timesync_ready());
  EXPECT_EQ(converter.timesync_unstable_events(), 1U);
}

TEST(Conversion, TracksStaticGravityNormAndCalibrationValiditySummary)
{
  Converter converter(false, 5000, 500, 3);
  sensor_msgs::msg::Imu output;
  auto input = sample();

  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(converter.convert(input, "imu", output), Status::kOk);
    input.timestamp += 5000;
  }
  EXPECT_TRUE(converter.gravity_check_ready());
  EXPECT_TRUE(converter.gravity_norm_valid());
  EXPECT_NEAR(converter.mean_gravity_norm(), 9.80665, 1e-4);
  EXPECT_NEAR(converter.effective_hz(), 200.0, 1e-3);
  EXPECT_TRUE(converter.is_calibration_valid());

  // In-flight calibration counter change does not lock stream, but invalidates calibration summary.
  ++input.gyro_calibration_count;
  ASSERT_EQ(converter.convert(input, "imu", output), Status::kOk);
  EXPECT_TRUE(converter.last_calibration_changed());
  EXPECT_EQ(converter.calibration_changes(), 1U);
  EXPECT_FALSE(converter.is_calibration_valid());
}

nav_msgs::msg::Odometry odom_sample()
{
  nav_msgs::msg::Odometry msg{};
  msg.header.stamp.sec = 1700000000;
  msg.header.stamp.nanosec = 123456000U;
  msg.header.frame_id = "global";
  msg.child_frame_id = "imu";
  // Real OpenVINS level initialization sample from vio_test01:
  // FRD body in FLU world has R_ItoG ≈ diag(1, -1, -1) -> q_ItoG ≈ (x=-1, y=0, z=0, w=0).
  msg.pose.pose.position.x = 0.25;
  msg.pose.pose.position.y = -0.40;
  msg.pose.pose.position.z = 0.50;
  msg.pose.pose.orientation.x = -0.998515;
  msg.pose.pose.orientation.y = -0.041335;
  msg.pose.pose.orientation.z = 0.001269;
  msg.pose.pose.orientation.w = 0.035443;
  msg.twist.twist.linear.x = 0.15;
  msg.twist.twist.linear.y = -0.05;
  msg.twist.twist.linear.z = 0.02;
  msg.twist.twist.angular.x = 0.01;
  msg.twist.twist.angular.y = -0.02;
  msg.twist.twist.angular.z = 0.03;
  msg.pose.covariance[0] = 1e-4;
  msg.pose.covariance[7] = 2e-4;
  msg.pose.covariance[14] = 3e-4;
  msg.pose.covariance[21] = 4e-5;
  msg.pose.covariance[28] = 5e-5;
  msg.pose.covariance[35] = 6e-5;
  msg.twist.covariance[0] = 1e-3;
  msg.twist.covariance[7] = 2e-3;
  msg.twist.covariance[14] = 3e-3;
  return msg;
}

TEST(OdomConversion, TransformsOpenVinsFluWorldToPx4FrdWorldAndPreservesBodyFrdVelocity)
{
  OdomConverter converter(false, 0.0, 1.0);
  px4_msgs::msg::VehicleOdometry out{};
  auto in = odom_sample();
  ASSERT_EQ(converter.convert(in, out), OdomStatus::kOk);

  EXPECT_EQ(out.timestamp, kSampleTimeUs);
  EXPECT_EQ(out.timestamp_sample, kSampleTimeUs);
  EXPECT_EQ(out.pose_frame, px4_msgs::msg::VehicleOdometry::POSE_FRAME_FRD);
  EXPECT_EQ(out.velocity_frame, px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_BODY_FRD);

  // Position: (x, -y, -z) -> +0.50m Z in FLU becomes -0.50m Z (up) in FRD.
  EXPECT_FLOAT_EQ(out.position[0], 0.25F);
  EXPECT_FLOAT_EQ(out.position[1], 0.40F);
  EXPECT_FLOAT_EQ(out.position[2], -0.50F);

  // Quaternion q = [-qx, qw, -qz, qy], normalized with w > 0 and |1 - norm| <= 1e-5.
  const float q_norm = std::sqrt(
    out.q[0] * out.q[0] + out.q[1] * out.q[1] + out.q[2] * out.q[2] + out.q[3] * out.q[3]);
  EXPECT_NEAR(q_norm, 1.0F, 1e-6F);
  EXPECT_NEAR(out.q[0], 0.998515F, 1e-4F);
  EXPECT_NEAR(out.q[1], 0.035443F, 1e-4F);
  EXPECT_NEAR(out.q[2], -0.001269F, 1e-4F);
  EXPECT_NEAR(out.q[3], -0.041335F, 1e-4F);

  // Body FRD velocities preserved directly.
  EXPECT_FLOAT_EQ(out.velocity[0], 0.15F);
  EXPECT_FLOAT_EQ(out.velocity[1], -0.05F);
  EXPECT_FLOAT_EQ(out.velocity[2], 0.02F);
  EXPECT_FLOAT_EQ(out.angular_velocity[0], 0.01F);
  EXPECT_FLOAT_EQ(out.angular_velocity[1], -0.02F);
  EXPECT_FLOAT_EQ(out.angular_velocity[2], 0.03F);

  // Variances extracted from diagonal.
  EXPECT_FLOAT_EQ(out.position_variance[0], 1e-4F);
  EXPECT_FLOAT_EQ(out.position_variance[1], 2e-4F);
  EXPECT_FLOAT_EQ(out.position_variance[2], 3e-4F);
  EXPECT_FLOAT_EQ(out.orientation_variance[0], 4e-5F);
  EXPECT_FLOAT_EQ(out.orientation_variance[1], 5e-5F);
  EXPECT_FLOAT_EQ(out.orientation_variance[2], 6e-5F);
  EXPECT_FLOAT_EQ(out.velocity_variance[0], 1e-3F);
  EXPECT_FLOAT_EQ(out.velocity_variance[1], 2e-3F);
  EXPECT_FLOAT_EQ(out.velocity_variance[2], 3e-3F);
}

TEST(OdomConversion, ThrottlesRateAndDetectsPositionJumpResetCounter)
{
  OdomConverter converter(false, 50.0, 0.5);
  px4_msgs::msg::VehicleOdometry out{};
  auto in = odom_sample();
  ASSERT_EQ(converter.convert(in, out), OdomStatus::kOk);
  EXPECT_EQ(out.reset_counter, 0U);

  // 5 ms later (< 20 ms period at 50 Hz): throttled.
  in.header.stamp.nanosec += 5000000U;
  EXPECT_EQ(converter.convert(in, out), OdomStatus::kThrottled);

  // 25 ms after first sample with a 0.8 m jump (> 0.5 m threshold): published with reset_counter=1.
  in.header.stamp.nanosec += 20000000U;
  in.pose.pose.position.x += 0.80;
  ASSERT_EQ(converter.convert(in, out), OdomStatus::kOk);
  EXPECT_TRUE(converter.last_jump_detected());
  EXPECT_EQ(out.reset_counter, 1U);
}

TEST(OdomConversion, ConvertsVinsFusionWorldVelocityAndSetsUnpopulatedFieldsToNaN)
{
  OdomConverter converter(false, 0.0, 1.0, true);
  EXPECT_TRUE(converter.vins_fusion_input());

  px4_msgs::msg::VehicleOdometry out{};
  nav_msgs::msg::Odometry in{};
  in.header.stamp.sec = 1700000000;
  in.header.stamp.nanosec = 123456000U;
  in.header.frame_id = "vins_world";
  in.child_frame_id = "vins_body";
  // Real VINS-Fusion sample in Z-up world frame G_FLU:
  in.pose.pose.position.x = 0.0684;
  in.pose.pose.position.y = -0.0258;
  in.pose.pose.position.z = 0.0369;
  in.pose.pose.orientation.x = 0.996390;
  in.pose.pose.orientation.y = -0.059624;
  in.pose.pose.orientation.z = 0.060242;
  in.pose.pose.orientation.w = -0.004789;
  // VINS-Fusion publishes twist.linear in the FLU world frame G_FLU and leaves
  // twist.angular and pose/twist covariances at zero.
  in.twist.twist.linear.x = 0.30;
  in.twist.twist.linear.y = -0.20;
  in.twist.twist.linear.z = 0.10;

  ASSERT_EQ(converter.convert(in, out), OdomStatus::kOk);

  EXPECT_EQ(out.timestamp, kSampleTimeUs);
  EXPECT_EQ(out.timestamp_sample, kSampleTimeUs);
  EXPECT_EQ(out.pose_frame, px4_msgs::msg::VehicleOdometry::POSE_FRAME_FRD);
  EXPECT_EQ(out.velocity_frame, px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_BODY_FRD);

  // Position in W_FRD: [x, -y, -z]
  EXPECT_FLOAT_EQ(out.position[0], 0.0684F);
  EXPECT_FLOAT_EQ(out.position[1], 0.0258F);
  EXPECT_FLOAT_EQ(out.position[2], -0.0369F);

  // Quaternion q = [-qx, qw, -qz, qy] canonicalized with w >= 0 -> [qx, -qw, qz, -qy]
  const float q_norm = std::sqrt(
    out.q[0] * out.q[0] + out.q[1] * out.q[1] + out.q[2] * out.q[2] + out.q[3] * out.q[3]);
  EXPECT_NEAR(q_norm, 1.0F, 1e-6F);
  EXPECT_NEAR(out.q[0], 0.996390F, 1e-4F);
  EXPECT_NEAR(out.q[1], 0.004789F, 1e-4F);
  EXPECT_NEAR(out.q[2], 0.060242F, 1e-4F);
  EXPECT_NEAR(out.q[3], 0.059624F, 1e-4F);

  // Velocity rotated from G_FLU -> W_FRD [0.30, 0.20, -0.10] into BODY_FRD via R(q)^T:
  // v_norm must be preserved under orthogonal rotation.
  const float v_norm = std::sqrt(
    out.velocity[0] * out.velocity[0] +
    out.velocity[1] * out.velocity[1] +
    out.velocity[2] * out.velocity[2]);
  EXPECT_NEAR(v_norm, std::sqrt(0.30F * 0.30F + 0.20F * 0.20F + 0.10F * 0.10F), 1e-5F);
  EXPECT_NEAR(out.velocity[0], 0.331516F, 1e-4F);
  EXPECT_NEAR(out.velocity[1], 0.161424F, 1e-4F);
  EXPECT_NEAR(out.velocity[2], -0.063555F, 1e-4F);

  // Unpopulated VINS-Fusion angular velocity and variances must be NaN so PX4 EKF2 uses parameter noise.
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_TRUE(std::isnan(out.angular_velocity[i]));
    EXPECT_TRUE(std::isnan(out.position_variance[i]));
    EXPECT_TRUE(std::isnan(out.orientation_variance[i]));
    EXPECT_TRUE(std::isnan(out.velocity_variance[i]));
  }
}

}  // namespace
