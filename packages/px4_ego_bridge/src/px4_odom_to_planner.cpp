#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace px4_ego_bridge
{

using VehicleOdometry = px4_msgs::msg::VehicleOdometry;

class Px4OdomToPlanner : public rclcpp::Node
{
public:
  Px4OdomToPlanner()
  : Node("px4_odom_to_planner")
  {
    world_frame_id_ = declare_parameter<std::string>("world_frame_id", "world");
    body_frame_id_ = declare_parameter<std::string>("body_frame_id", "base_link");
    camera_frame_id_ = declare_parameter<std::string>("camera_frame_id", "camera_optical_frame");
    const auto input_topic = declare_parameter<std::string>(
      "input_topic", "/fmu/out/vehicle_odometry");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/planner/odom");
    const auto camera_pose_topic = declare_parameter<std::string>(
      "camera_pose_topic", "/planner/camera_pose");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);

    // Default T_{C0 <- I_FRD} from kalibr_imucam_chain.yaml (camimu04),
    // which includes the 180-degree upside-down D430 mounting rotation.
    const std::vector<double> default_t_cam_imu = {
      -0.004119705967446902, -0.9999910193464359,  0.0009946100839093863,  0.020909308411215095,
      -0.001650351254148974, -0.0009878181534981045, -0.9999981502763066, -0.034368423161639114,
       0.9999901521332502,   -0.004121339803128454, -0.0016462669125743845, -0.015618585577887006,
       0.0, 0.0, 0.0, 1.0
    };
    const auto t_cam_imu_vec = declare_parameter<std::vector<double>>("t_cam_imu", default_t_cam_imu);
    if (t_cam_imu_vec.size() != 16) {
      throw std::invalid_argument("t_cam_imu must have 16 row-major elements");
    }
    for (double v : t_cam_imu_vec) {
      if (!std::isfinite(v)) {
        throw std::invalid_argument("t_cam_imu contains non-finite element");
      }
    }

    Eigen::Matrix4d T_cam_imu = Eigen::Matrix4d::Identity();
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        T_cam_imu(r, c) = t_cam_imu_vec[static_cast<size_t>(r * 4 + c)];
      }
    }

    // Orthonormalize rotation block via SVD to guarantee a proper SO(3) transform.
    Eigen::Matrix3d R_cam_imu = T_cam_imu.block<3, 3>(0, 0);
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(R_cam_imu, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d U = svd.matrixU();
    const Eigen::Matrix3d Vt = svd.matrixV().transpose();
    if ((U * Vt).determinant() < 0.0) {
      U.col(2) *= -1.0;
    }
    T_cam_imu.block<3, 3>(0, 0) = U * Vt;
    T_cam_imu.row(3) << 0.0, 0.0, 0.0, 1.0;

    T_frd_cam_ = T_cam_imu.inverse();

    R_enu_ned_ << 0.0, 1.0,  0.0,
                  1.0, 0.0,  0.0,
                  0.0, 0.0, -1.0;
    R_frd_flu_ = Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();

    const auto sub_qos = rclcpp::SensorDataQoS().keep_last(20);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic, 50);
    camera_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(camera_pose_topic, 50);
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    sub_ = create_subscription<VehicleOdometry>(
      input_topic, sub_qos,
      std::bind(&Px4OdomToPlanner::on_odometry, this, std::placeholders::_1));

    last_diag_time_ = std::chrono::steady_clock::now();

    const Eigen::Vector3d p_cam_frd = T_frd_cam_.block<3, 1>(0, 3);
    RCLCPP_INFO(
      get_logger(),
      "%s -> odom=%s, camera_pose=%s (frames: %s/%s/%s, publish_tf=%s, cam_in_FRD=[%.4f, %.4f, %.4f] m)",
      sub_->get_topic_name(), odom_pub_->get_topic_name(), camera_pose_pub_->get_topic_name(),
      world_frame_id_.c_str(), body_frame_id_.c_str(), camera_frame_id_.c_str(),
      publish_tf_ ? "true" : "false",
      p_cam_frd.x(), p_cam_frd.y(), p_cam_frd.z());
  }

private:
  static constexpr uint64_t kMinUnixEpochUs = 1577836800000000ULL;  // 2020-01-01 UTC in us
  static constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

  rclcpp::Time resolve_stamp(const VehicleOdometry & msg)
  {
    if (msg.timestamp_sample >= kMinUnixEpochUs) {
      return rclcpp::Time(static_cast<int64_t>(msg.timestamp_sample) * 1000LL, RCL_ROS_TIME);
    }
    if (msg.timestamp >= kMinUnixEpochUs) {
      return rclcpp::Time(static_cast<int64_t>(msg.timestamp) * 1000LL, RCL_ROS_TIME);
    }
    return get_clock()->now();
  }

  static bool all_finite(const std::array<float, 3> & a)
  {
    return std::isfinite(a[0]) && std::isfinite(a[1]) && std::isfinite(a[2]);
  }

  void on_odometry(const VehicleOdometry::ConstSharedPtr msg)
  {
    if (!all_finite(msg->position) ||
      !std::isfinite(msg->q[0]) || !std::isfinite(msg->q[1]) ||
      !std::isfinite(msg->q[2]) || !std::isfinite(msg->q[3]))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Rejected non-finite vehicle_odometry pose");
      return;
    }

    if (msg->pose_frame != VehicleOdometry::POSE_FRAME_NED &&
      msg->pose_frame != VehicleOdometry::POSE_FRAME_FRD)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Rejected vehicle_odometry with pose_frame=%u", static_cast<unsigned>(msg->pose_frame));
      return;
    }

    Eigen::Quaterniond q_ned_frd(msg->q[0], msg->q[1], msg->q[2], msg->q[3]);
    const double q_norm = q_ned_frd.norm();
    if (!std::isfinite(q_norm) || q_norm < 0.5) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Rejected invalid vehicle_odometry quaternion");
      return;
    }
    q_ned_frd.normalize();
    const Eigen::Matrix3d R_ned_frd = q_ned_frd.toRotationMatrix();

    const Eigen::Vector3d p_ned(msg->position[0], msg->position[1], msg->position[2]);
    const Eigen::Vector3d p_enu = R_enu_ned_ * p_ned;

    // Body FLU orientation in ENU world frame
    const Eigen::Matrix3d R_enu_flu = R_enu_ned_ * R_ned_frd * R_frd_flu_;
    Eigen::Quaterniond q_enu_flu(R_enu_flu);
    q_enu_flu.normalize();

    Eigen::Vector3d v_enu = Eigen::Vector3d::Zero();
    if (all_finite(msg->velocity)) {
      const Eigen::Vector3d v_raw(msg->velocity[0], msg->velocity[1], msg->velocity[2]);
      if (msg->velocity_frame == VehicleOdometry::VELOCITY_FRAME_NED ||
        msg->velocity_frame == VehicleOdometry::VELOCITY_FRAME_FRD)
      {
        v_enu = R_enu_ned_ * v_raw;
      } else if (msg->velocity_frame == VehicleOdometry::VELOCITY_FRAME_BODY_FRD) {
        v_enu = R_enu_ned_ * R_ned_frd * v_raw;
      }
    }

    Eigen::Vector3d w_flu = Eigen::Vector3d::Zero();
    if (all_finite(msg->angular_velocity)) {
      w_flu = Eigen::Vector3d(
        msg->angular_velocity[0], -msg->angular_velocity[1], -msg->angular_velocity[2]);
    }

    // Camera optical pose in ENU: T_{W_ENU <- C0} = T_{W_ENU <- W_NED} * T_{W_NED <- I_FRD} * T_{I_FRD <- C0}
    const Eigen::Matrix3d R_enu_cam = R_enu_ned_ * R_ned_frd * T_frd_cam_.block<3, 3>(0, 0);
    const Eigen::Vector3d p_cam_enu = p_enu + R_enu_ned_ * R_ned_frd * T_frd_cam_.block<3, 1>(0, 3);
    Eigen::Quaterniond q_enu_cam(R_enu_cam);
    q_enu_cam.normalize();

    const rclcpp::Time stamp = resolve_stamp(*msg);

    nav_msgs::msg::Odometry odom{};
    odom.header.stamp = stamp;
    odom.header.frame_id = world_frame_id_;
    odom.child_frame_id = body_frame_id_;
    odom.pose.pose.position.x = p_enu.x();
    odom.pose.pose.position.y = p_enu.y();
    odom.pose.pose.position.z = p_enu.z();
    odom.pose.pose.orientation.w = q_enu_flu.w();
    odom.pose.pose.orientation.x = q_enu_flu.x();
    odom.pose.pose.orientation.y = q_enu_flu.y();
    odom.pose.pose.orientation.z = q_enu_flu.z();
    odom.twist.twist.linear.x = v_enu.x();
    odom.twist.twist.linear.y = v_enu.y();
    odom.twist.twist.linear.z = v_enu.z();
    odom.twist.twist.angular.x = w_flu.x();
    odom.twist.twist.angular.y = w_flu.y();
    odom.twist.twist.angular.z = w_flu.z();
    odom_pub_->publish(odom);

    geometry_msgs::msg::PoseStamped cam_pose{};
    cam_pose.header.stamp = stamp;
    cam_pose.header.frame_id = world_frame_id_;
    cam_pose.pose.position.x = p_cam_enu.x();
    cam_pose.pose.position.y = p_cam_enu.y();
    cam_pose.pose.position.z = p_cam_enu.z();
    cam_pose.pose.orientation.w = q_enu_cam.w();
    cam_pose.pose.orientation.x = q_enu_cam.x();
    cam_pose.pose.orientation.y = q_enu_cam.y();
    cam_pose.pose.orientation.z = q_enu_cam.z();
    camera_pose_pub_->publish(cam_pose);

    if (tf_broadcaster_) {
      std::vector<geometry_msgs::msg::TransformStamped> tfs(2);
      tfs[0].header.stamp = stamp;
      tfs[0].header.frame_id = world_frame_id_;
      tfs[0].child_frame_id = body_frame_id_;
      tfs[0].transform.translation.x = p_enu.x();
      tfs[0].transform.translation.y = p_enu.y();
      tfs[0].transform.translation.z = p_enu.z();
      tfs[0].transform.rotation = odom.pose.pose.orientation;

      tfs[1].header.stamp = stamp;
      tfs[1].header.frame_id = world_frame_id_;
      tfs[1].child_frame_id = camera_frame_id_;
      tfs[1].transform.translation.x = p_cam_enu.x();
      tfs[1].transform.translation.y = p_cam_enu.y();
      tfs[1].transform.translation.z = p_cam_enu.z();
      tfs[1].transform.rotation = cam_pose.pose.orientation;
      tf_broadcaster_->sendTransform(tfs);
    }

    ++pub_count_;
    const auto now_steady = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now_steady - last_diag_time_).count();
    if (dt >= 5.0) {
      const double rate_hz = static_cast<double>(pub_count_ - last_pub_count_) / dt;
      const double yaw_enu_deg =
        std::atan2(R_enu_flu(1, 0), R_enu_flu(0, 0)) * kRadToDeg;
      RCLCPP_INFO(
        get_logger(),
        "rate=%.1fHz pos_ENU=(%+.2f,%+.2f,%+.2f)m yaw_ENU=%+.1fdeg cam_z_ENU=%+.2fm",
        rate_hz, p_enu.x(), p_enu.y(), p_enu.z(), yaw_enu_deg, p_cam_enu.z());
      last_diag_time_ = now_steady;
      last_pub_count_ = pub_count_;
    }
  }

  std::string world_frame_id_, body_frame_id_, camera_frame_id_;
  bool publish_tf_{true};
  Eigen::Matrix4d T_frd_cam_{Eigen::Matrix4d::Identity()};
  Eigen::Matrix3d R_enu_ned_{Eigen::Matrix3d::Identity()};
  Eigen::Matrix3d R_frd_flu_{Eigen::Matrix3d::Identity()};

  rclcpp::Subscription<VehicleOdometry>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr camera_pose_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::chrono::steady_clock::time_point last_diag_time_;
  uint64_t pub_count_{0};
  uint64_t last_pub_count_{0};
};

}  // namespace px4_ego_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<px4_ego_bridge::Px4OdomToPlanner>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("px4_odom_to_planner"), "%s", e.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
