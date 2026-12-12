#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>

namespace px4_ego_bridge
{
using Status = px4_msgs::msg::VehicleStatus;
using Command = px4_msgs::msg::VehicleCommand;
using Ack = px4_msgs::msg::VehicleCommandAck;
using LocalPosition = px4_msgs::msg::VehicleLocalPosition;
using LandDetected = px4_msgs::msg::VehicleLandDetected;
using FailsafeFlags = px4_msgs::msg::FailsafeFlags;
using PositionCommand = quadrotor_msgs::msg::PositionCommand;
using Trigger = std_srvs::srv::Trigger;
using Point = std::array<double, 3>;
using Clock = std::chrono::steady_clock;

class EgoOffboardTracker : public rclcpp::Node
{
public:
  EgoOffboardTracker()
  : Node("ego_offboard_tracker")
  {
    auto_start_ = declare_parameter<bool>("auto_start", false);
    require_vio_ = declare_parameter<bool>("require_vio", true);
    offboard_land_ = declare_parameter<bool>("offboard_land", true);
    use_planner_yaw_ = declare_parameter<bool>("use_planner_yaw", false);
    height_ = positive("takeoff_height_m", 1.0);
    min_height_ = finite("min_height_m", 0.4);
    vertical_speed_ = positive("vertical_speed_m_s", 0.25);
    liftoff_target_height_ = positive("liftoff_target_height_m", 0.4);
    liftoff_speed_ = positive("liftoff_speed_m_s", 0.3);
    liftoff_altitude_ = positive("liftoff_altitude_m", 0.08);
    liftoff_timeout_ = positive("liftoff_timeout_s", 12.0);
    land_speed_ = positive("land_speed_m_s", 0.45);
    hover_time_ = positive("hover_time_s", 2.0);
    max_vel_xy_ = positive("max_vel_xy_m_s", 0.8);
    max_vel_z_ = positive("max_vel_z_m_s", 0.5);
    tolerance_ = positive("position_tolerance_m", 0.15);
    velocity_tolerance_ = positive("velocity_tolerance_m_s", 0.15);
    radius_ = positive("max_radius_m", 4.0);
    max_height_ = positive("max_height_m", 1.6);
    tracking_error_ = positive("max_tracking_error_m", 0.8);
    initial_cmd_max_jump_ = positive("initial_cmd_max_jump_m", 0.30);
    cmd_timeout_ = positive("cmd_timeout_s", 0.5);
    prestream_ = positive("prestream_time_s", 2.0);
    command_timeout_ = positive("command_timeout_s", 10.0);
    settle_timeout_ = positive("settle_timeout_s", 15.0);
    mission_timeout_ = positive("mission_timeout_s", 300.0);
    position_timeout_ = positive("position_timeout_s", 0.5);
    status_timeout_ = positive("status_timeout_s", 3.0);
    land_timeout_ = positive("land_feedback_timeout_s", 3.0);
    vio_timeout_ = positive("vio_timeout_s", 0.35);
    min_vio_rate_ = positive("min_vio_rate_hz", 15.0);
    target_system_ = id("target_system", 1);
    target_component_ = id("target_component", 1);
    source_system_ = id("source_system", 1);
    source_component_ = id("source_component", 191);
    if (height_ > max_height_ || min_height_ > height_ || prestream_ < 1.1) {
      throw std::invalid_argument("invalid height bounds or prestream time");
    }
    if (offboard_land_ && land_speed_ < 0.30) {
      RCLCPP_WARN(
        get_logger(),
        "land_speed_m_s=%.2f is below 0.30 m/s; PX4 land detector requires vz >= 1.1*LNDMC_Z_VEL_MAX "
        "(0.275 m/s at default 0.25) to confirm ground contact in Offboard landing.",
        land_speed_);
    }

    const auto qos = rclcpp::SensorDataQoS().keep_last(20);
    mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", 10);
    setpoint_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      "/fmu/in/trajectory_setpoint", 10);
    command_pub_ = create_publisher<Command>("/fmu/in/vehicle_command", 10);

    status_sub_ = create_subscription<Status>(
      declare_parameter<std::string>("status_topic", "/fmu/out/vehicle_status_v1"), qos,
      [this](Status::ConstSharedPtr m) {
        const double now = seconds();
        if (m->system_id == target_system_ &&
          (m->timestamp > status_.timestamp || (!active() && now - status_received_ > status_timeout_)))
        {
          status_ = *m;
          status_received_ = now;
        }
      });
    position_sub_ = create_subscription<LocalPosition>(
      "/fmu/out/vehicle_local_position", qos, [this](LocalPosition::ConstSharedPtr m) {
        const double now = seconds();
        if (m->timestamp > position_.timestamp ||
          (!active() && now - position_received_ > position_timeout_))
        {
          position_ = *m;
          position_received_ = now;
        }
      });
    land_sub_ = create_subscription<LandDetected>(
      "/fmu/out/vehicle_land_detected", qos, [this](LandDetected::ConstSharedPtr m) {
        const double now = seconds();
        if (m->timestamp > landed_.timestamp ||
          (!active() && now - land_received_ > land_timeout_))
        {
          landed_ = *m;
          land_received_ = now;
        }
      });
    failsafe_flags_sub_ = create_subscription<FailsafeFlags>(
      "/fmu/out/failsafe_flags", qos, [this](FailsafeFlags::ConstSharedPtr m) {
        const double now = seconds();
        if (m->timestamp > failsafe_flags_.timestamp ||
          (!active() && now - failsafe_flags_received_ > status_timeout_))
        {
          failsafe_flags_ = *m;
          failsafe_flags_received_ = now;
        }
      });
    vio_sub_ = create_subscription<px4_msgs::msg::VehicleOdometry>(
      "/fmu/in/vehicle_visual_odometry", qos,
      [this](px4_msgs::msg::VehicleOdometry::ConstSharedPtr m) {
        const double now = seconds();
        const bool fresh_stamp = m->timestamp_sample > last_vio_stamp_ ||
          (!active() && now - vio_received_ > vio_timeout_);
        if (fresh_stamp &&
          std::all_of(m->position.begin(), m->position.end(), [](float x) {return std::isfinite(x);}))
        {
          last_vio_stamp_ = m->timestamp_sample;
          vio_received_ = now;
          vio_times_.push_back(vio_received_);
          prune_vio(vio_received_);
        }
      });
    ack_sub_ = create_subscription<Ack>(
      "/fmu/out/vehicle_command_ack", qos, [this](Ack::ConstSharedPtr m) {
        if (!active() || m->target_system != source_system_ ||
          m->target_component != source_component_ || m->command != pending_command_)
        {
          return;
        }
        RCLCPP_INFO(get_logger(), "Command %u ACK result=%u detail=%u/%d",
          m->command, m->result, m->result_param1, m->result_param2);
        if (m->result != Ack::VEHICLE_CMD_RESULT_ACCEPTED &&
          m->result != Ack::VEHICLE_CMD_RESULT_IN_PROGRESS &&
          m->result != Ack::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED &&
          (phase_ == Phase::Mode || phase_ == Phase::Arm))
        {
          abort("PX4 rejected mode/arming command");
        }
      });
    cmd_sub_ = create_subscription<PositionCommand>(
      declare_parameter<std::string>("position_cmd_topic", "/position_cmd"), 20,
      [this](PositionCommand::ConstSharedPtr m) {
        last_cmd_ = *m;
        last_cmd_received_ = seconds();
      });

    start_service_ = create_service<Trigger>(
      "~/start", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
        const bool was_active = active();
        r->message = start();
        r->success = !was_active && phase_ == Phase::Prestream;
      });
    land_service_ = create_service<Trigger>(
      "~/land", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
        if (!active()) {
          r->success = false;
          r->message = "No active mission";
          return;
        }
        r->success = true;
        if (!armed()) {
          abort("mission cancelled before arming");
          r->message = "Mission cancelled before arming";
        } else if (phase_ == Phase::OffboardLand) {
          request_auto_land("operator escalated to PX4 AUTO_LAND");
          r->message = "Escalating to PX4 AUTO_LAND";
        } else if (phase_ == Phase::AutoLand) {
          r->message = "PX4 AUTO_LAND already in progress";
        } else {
          request_land("operator requested landing");
          r->message = (phase_ == Phase::OffboardLand) ?
            "Offboard landing requested" : "PX4 AUTO_LAND requested";
        }
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {tick();});
    RCLCPP_INFO(
      get_logger(),
      "Ready: ~/start runs Offboard takeoff + EGO-Planner tracking; ~/land lands. "
      "auto_start=%s offboard_land=%s use_planner_yaw=%s",
      auto_start_ ? "true" : "false",
      offboard_land_ ? "true" : "false",
      use_planner_yaw_ ? "true" : "false");
  }

private:
  enum class Phase
  {
    Idle,
    Prestream,
    Mode,
    Arm,
    Liftoff,
    Takeoff,
    HoverTrack,
    OffboardLand,
    AutoLand,
    Finished,
    Aborted
  };

  static constexpr double kPi = 3.14159265358979323846;
  static constexpr double kHalfPi = 0.5 * kPi;

  static double seconds()
  {
    return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
  }

  static double wrap_pi(double a)
  {
    while (a > kPi) {a -= 2.0 * kPi;}
    while (a <= -kPi) {a += 2.0 * kPi;}
    return a;
  }

  double finite(const std::string & name, double value)
  {
    const double x = declare_parameter<double>(name, value);
    if (!std::isfinite(x)) {throw std::invalid_argument(name + " must be finite");}
    return x;
  }

  double positive(const std::string & name, double value)
  {
    const double x = declare_parameter<double>(name, value);
    if (!std::isfinite(x) || x <= 0.0) {throw std::invalid_argument(name + " must be finite and positive");}
    return x;
  }

  uint8_t id(const std::string & name, int value)
  {
    const int x = declare_parameter<int>(name, value);
    if (x < 1 || x > 255) {throw std::invalid_argument(name + " must be in [1, 255]");}
    return static_cast<uint8_t>(x);
  }

  bool armed() const {return status_.arming_state == Status::ARMING_STATE_ARMED;}
  bool active() const {return phase_ >= Phase::Prestream && phase_ <= Phase::AutoLand;}
  Point current() const {return {position_.x, position_.y, position_.z};}
  static double distance(const Point & a, const Point & b)
  {
    return std::hypot(std::hypot(a[0] - b[0], a[1] - b[1]), a[2] - b[2]);
  }

  void prune_vio(double t)
  {
    while (!vio_times_.empty() && vio_times_.front() < t - 1.0) {vio_times_.pop_front();}
  }

  std::string preflight_diag(double t) const
  {
    if (t - failsafe_flags_received_ > status_timeout_) {
      return "check QGC/PX4 arming checks";
    }
    std::string out;
    auto add = [&out](const char * s) {
      if (!out.empty()) {out += ", ";}
      out += s;
    };
    if (failsafe_flags_.offboard_control_signal_lost) {add("offboard_signal_lost");}
    if (failsafe_flags_.local_position_invalid) {add("local_position_invalid");}
    if (failsafe_flags_.local_velocity_invalid) {add("local_velocity_invalid");}
    if (failsafe_flags_.local_altitude_invalid) {add("local_altitude_invalid");}
    if (failsafe_flags_.attitude_invalid) {add("attitude_invalid");}
    if (failsafe_flags_.angular_velocity_invalid) {add("angular_velocity_invalid");}
    if (failsafe_flags_.battery_unhealthy) {add("battery_unhealthy");}
    if (failsafe_flags_.fd_critical_failure) {add("fd_critical_failure");}
    if (failsafe_flags_.geofence_breached) {add("geofence_breached");}
    return out.empty() ? "see QGC/PX4 preflight report" : out;
  }

  std::string health(double t, bool pre_arm)
  {
    if (t - status_received_ > status_timeout_) {return "vehicle_status missing/stale";}
    if (status_.failsafe) {return "PX4 failsafe active";}
    if (t - position_received_ > position_timeout_ || !position_.xy_valid ||
      !position_.z_valid || !position_.v_xy_valid || !position_.v_z_valid ||
      !std::isfinite(position_.x) || !std::isfinite(position_.y) ||
      !std::isfinite(position_.z) || !std::isfinite(position_.heading) ||
      !std::isfinite(position_.vx) || !std::isfinite(position_.vy) || !std::isfinite(position_.vz))
    {
      return "local position/velocity missing, stale or invalid";
    }
    if (require_vio_ && t - vio_received_ > vio_timeout_) {return "visual odometry missing/stale";}
    if (pre_arm) {
      prune_vio(t);
      if (require_vio_ && static_cast<double>(vio_times_.size()) < min_vio_rate_) {return "VIO rate below minimum";}
      if (armed()) {return "start requires a disarmed vehicle";}
      if (t - land_received_ > land_timeout_ || !landed_.landed) {return "start requires fresh landed confirmation";}
      if (status_.calibration_enabled || status_.rc_calibration_in_progress) {
        return "PX4 calibration in progress";
      }
      if (status_.safety_button_available && !status_.safety_off) {
        return "PX4 safety switch not off";
      }
    }
    return {};
  }

  std::string start()
  {
    if (active()) {return "A mission is already active";}
    const double t = seconds();
    const auto reason = health(t, true);
    if (!reason.empty()) {return reason;}
    origin_ = current();
    yaw_ = position_.heading;
    xy_reset_ = position_.xy_reset_counter;
    z_reset_ = position_.z_reset_counter;
    heading_reset_ = position_.heading_reset_counter;
    setpoint_ = origin_;
    velocity_.fill(0.0);
    leg_initial_vel_.fill(0.0);
    pending_command_ = 0;
    last_command_time_ = -1e9;
    mission_started_ = t;
    phase_ = Phase::Prestream;
    phase_started_ = t;
    settled_since_ = 0.0;
    has_active_cmd_ = false;
    planner_idle_logged_ = false;
    ignore_stale_traj_id_ = false;
    stale_traj_logged_ = false;
    ignored_traj_id_ = 0;
    RCLCPP_INFO(
      get_logger(),
      "Mission requested (nav_state=%u): origin NED=(%.2f, %.2f, %.2f), heading=%.1f deg",
      static_cast<unsigned>(status_.nav_state),
      origin_[0], origin_[1], origin_[2], yaw_ * 180.0 / kPi);
    return "Streaming setpoints before Offboard entry";
  }

  void abort(const std::string & reason)
  {
    RCLCPP_ERROR(
      get_logger(),
      "Mission stopped: %s. No further mode/arm commands or Offboard heartbeat.",
      reason.c_str());
    phase_ = Phase::Aborted;
    pending_command_ = 0;
  }

  void command(uint32_t code, float p1 = 0.0F, float p2 = 0.0F)
  {
    if (seconds() - last_command_time_ < 1.0) {return;}
    Command m{};
    m.timestamp = static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000);
    m.command = code;
    m.param1 = p1;
    m.param2 = p2;
    if (code == Command::VEHICLE_CMD_NAV_LAND) {
      m.param4 = std::numeric_limits<float>::quiet_NaN();
      m.param5 = std::numeric_limits<double>::quiet_NaN();
      m.param6 = std::numeric_limits<double>::quiet_NaN();
      m.param7 = std::numeric_limits<float>::quiet_NaN();
    }
    m.target_system = target_system_;
    m.target_component = target_component_;
    m.source_system = source_system_;
    m.source_component = source_component_;
    m.from_external = true;
    command_pub_->publish(m);
    pending_command_ = code;
    last_command_time_ = seconds();
  }

  void publish_setpoint()
  {
    const auto stamp = static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000);
    px4_msgs::msg::OffboardControlMode mode{};
    mode.timestamp = stamp;
    mode.position = true;
    mode.velocity = (phase_ == Phase::OffboardLand) ||
      (phase_ == Phase::HoverTrack && has_active_cmd_);
    mode_pub_->publish(mode);
    px4_msgs::msg::TrajectorySetpoint sp{};
    sp.timestamp = stamp;
    for (size_t i = 0; i < 3; ++i) {
      sp.position[i] = static_cast<float>(setpoint_[i]);
      sp.velocity[i] = static_cast<float>(velocity_[i]);
    }
    sp.acceleration.fill(std::numeric_limits<float>::quiet_NaN());
    sp.jerk.fill(std::numeric_limits<float>::quiet_NaN());
    sp.yaw = static_cast<float>(yaw_);
    sp.yawspeed = std::numeric_limits<float>::quiet_NaN();
    setpoint_pub_->publish(sp);
  }

  void begin_leg(const Point & goal, Phase phase, double now, double initial_vz = 0.0)
  {
    leg_start_ = setpoint_;
    goal_ = goal;
    const double dz = goal_[2] - leg_start_[2];
    leg_duration_ = std::max(1.0, 1.5 * std::abs(dz) / vertical_speed_);
    leg_initial_vel_.fill(0.0);
    if (dz < -1e-3 && initial_vz < 0.0) {
      const double max_v0 = std::min(vertical_speed_, 2.0 * std::abs(dz) / leg_duration_);
      leg_initial_vel_[2] = std::clamp(initial_vz, -max_v0, 0.0);
    }
    phase_ = phase;
    phase_started_ = now;
    settled_since_ = 0.0;
  }

  void request_land(const std::string & reason)
  {
    const double t = seconds();
    if (offboard_land_ && status_.nav_state == Status::NAVIGATION_STATE_OFFBOARD &&
      health(t, false).empty())
    {
      request_offboard_land(reason);
    } else {
      request_auto_land(reason);
    }
  }

  void request_offboard_land(const std::string & reason)
  {
    if (phase_ == Phase::OffboardLand || phase_ == Phase::AutoLand) {return;}
    RCLCPP_INFO(get_logger(), "Starting Offboard landing at %.2f m/s: %s",
      land_speed_, reason.c_str());
    const double t = seconds();
    setpoint_[0] = position_.x;
    setpoint_[1] = position_.y;
    setpoint_[2] = std::numeric_limits<double>::quiet_NaN();
    if (std::isfinite(position_.heading)) {
      yaw_ = position_.heading;
    }
    velocity_ = {0.0, 0.0, land_speed_};
    phase_ = Phase::OffboardLand;
    phase_started_ = t;
    settled_since_ = 0.0;
    pending_command_ = 0;
    last_command_time_ = -1e9;
    publish_setpoint();
  }

  void request_auto_land(const std::string & reason)
  {
    if (phase_ == Phase::AutoLand) {return;}
    RCLCPP_WARN(get_logger(), "Requesting PX4 AUTO_LAND: %s", reason.c_str());
    const double t = seconds();
    if (t - position_received_ < position_timeout_ && position_.xy_valid &&
      position_.z_valid && std::isfinite(position_.x) && std::isfinite(position_.y) &&
      std::isfinite(position_.z))
    {
      setpoint_ = current();
    } else if (!std::isfinite(setpoint_[2])) {
      setpoint_[2] = std::isfinite(position_.z) ? position_.z : origin_[2];
    }
    if (std::isfinite(position_.heading)) {
      yaw_ = position_.heading;
    }
    velocity_.fill(0.0);
    phase_ = Phase::AutoLand;
    phase_started_ = t;
    settled_since_ = 0.0;
    last_command_time_ = -1e9;
    if (status_.nav_state == Status::NAVIGATION_STATE_OFFBOARD) {
      publish_setpoint();
    }
    command(Command::VEHICLE_CMD_NAV_LAND);
  }

  void handle_hover_track(double t)
  {
    const bool cmd_fresh =
      (last_cmd_received_ > phase_started_) && ((t - last_cmd_received_) <= cmd_timeout_);
    bool cmd_allowed = true;
    if (ignore_stale_traj_id_) {
      if (cmd_fresh && last_cmd_.trajectory_id != ignored_traj_id_) {
        ignore_stale_traj_id_ = false;
      } else {
        cmd_allowed = false;
        if (cmd_fresh && !stale_traj_logged_) {
          RCLCPP_INFO(
            get_logger(),
            "Ignoring pre-HoverTrack trajectory_id=%u; send a new /goal_pose to start tracking",
            ignored_traj_id_);
          stale_traj_logged_ = true;
        }
      }
    }
    if (cmd_allowed && cmd_fresh &&
      last_cmd_.trajectory_flag == PositionCommand::TRAJECTORY_STATUS_READY &&
      std::isfinite(last_cmd_.position.x) && std::isfinite(last_cmd_.position.y) &&
      std::isfinite(last_cmd_.position.z) && std::isfinite(last_cmd_.velocity.x) &&
      std::isfinite(last_cmd_.velocity.y) && std::isfinite(last_cmd_.velocity.z) &&
      std::isfinite(last_cmd_.yaw))
    {
      // ENU -> NED mapping: (x_N, y_E, z_D) = (y_E_ENU, x_N_ENU, -z_U_ENU)
      const Point sp_ned = {
        last_cmd_.position.y, last_cmd_.position.x, -last_cmd_.position.z};
      Point vel_ned = {
        last_cmd_.velocity.y, last_cmd_.velocity.x, -last_cmd_.velocity.z};
      const double vxy = std::hypot(vel_ned[0], vel_ned[1]);
      if (vxy > max_vel_xy_) {
        const double scale = max_vel_xy_ / vxy;
        vel_ned[0] *= scale;
        vel_ned[1] *= scale;
      }
      vel_ned[2] = std::clamp(vel_ned[2], -max_vel_z_, max_vel_z_);

      const double target_radius = std::hypot(sp_ned[0] - origin_[0], sp_ned[1] - origin_[1]);
      const double target_alt = origin_[2] - sp_ned[2];
      const bool in_geofence =
        (target_radius <= radius_) && (target_alt >= min_height_) && (target_alt <= max_height_);

      if (!in_geofence) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Planner target outside geofence (r=%.2f/%.2f m, z=%.2f in [%.2f, %.2f] m); holding hover",
          target_radius, radius_, target_alt, min_height_, max_height_);
        velocity_.fill(0.0);
      } else if (!has_active_cmd_ && distance(current(), sp_ned) > initial_cmd_max_jump_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Ignoring initial planner cmd %.2f m away from current position (limit %.2f m); holding hover",
          distance(current(), sp_ned), initial_cmd_max_jump_);
        velocity_.fill(0.0);
      } else if (has_active_cmd_ && distance(setpoint_, sp_ned) > tracking_error_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Ignoring sudden planner setpoint jump (%.2f m); holding hover",
          distance(setpoint_, sp_ned));
        velocity_.fill(0.0);
      } else {
        setpoint_ = sp_ned;
        velocity_ = vel_ned;
        if (use_planner_yaw_) {
          yaw_ = wrap_pi(kHalfPi - last_cmd_.yaw);
        }
        if (!has_active_cmd_) {
          RCLCPP_INFO(
            get_logger(),
            "Tracking EGO-Planner /position_cmd (target NED=%.2f, %.2f, %.2f)",
            setpoint_[0], setpoint_[1], setpoint_[2]);
        }
        has_active_cmd_ = true;
        planner_idle_logged_ = false;
      }
    } else {
      if (has_active_cmd_ && !planner_idle_logged_) {
        RCLCPP_INFO(get_logger(), "Planner command idle/stale; holding hover position");
        planner_idle_logged_ = true;
      }
      has_active_cmd_ = false;
      velocity_.fill(0.0);
    }

    if (distance(current(), setpoint_) > tracking_error_) {
      request_auto_land("tracking error exceeded during planner tracking");
    }
  }

  void tick()
  {
    const double t = seconds();
    if (!active()) {
      if (auto_start_ && phase_ == Phase::Idle) {
        const auto reason = start();
        if (!active()) {RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting: %s", reason.c_str());}
      }
      return;
    }
    if (t - status_received_ > status_timeout_) {
      abort("PX4 status timeout; PX4 link-loss policy takes over");
      return;
    }
    if (phase_ == Phase::AutoLand) {
      if (!armed()) {
        phase_ = Phase::Finished;
        RCLCPP_INFO(get_logger(), "Mission finished: PX4 is disarmed");
        return;
      }
      if (status_.nav_state != Status::NAVIGATION_STATE_OFFBOARD &&
        status_.nav_state != Status::NAVIGATION_STATE_AUTO_LAND &&
        status_.nav_state != Status::NAVIGATION_STATE_DESCEND)
      {
        abort("mode changed during landing; pilot/PX4 takes control");
        return;
      }
      if (t - land_received_ < land_timeout_ && landed_.landed) {
        if (settled_since_ == 0.0) {settled_since_ = t;}
        if (t - settled_since_ >= 1.0) {command(Command::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0F, 0.0F);}
      } else {settled_since_ = 0.0;}
      if (status_.nav_state == Status::NAVIGATION_STATE_OFFBOARD) {
        publish_setpoint();
        command(Command::VEHICLE_CMD_NAV_LAND);
        if (t - phase_started_ > command_timeout_) {abort("PX4 did not enter AUTO_LAND");}
      }
      return;
    }
    if (phase_ == Phase::OffboardLand) {
      if (!armed()) {
        phase_ = Phase::Finished;
        RCLCPP_INFO(get_logger(), "Mission finished: landed and disarmed in Offboard");
        return;
      }
      if (status_.nav_state != Status::NAVIGATION_STATE_OFFBOARD) {
        abort("Offboard exited during landing; pilot/PX4 takes control");
        return;
      }
      const auto reason = health(t, false);
      const bool reset = position_.xy_reset_counter != xy_reset_ ||
        position_.z_reset_counter != z_reset_ || position_.heading_reset_counter != heading_reset_;
      const bool xy_drift = std::hypot(position_.x - setpoint_[0], position_.y - setpoint_[1]) > tracking_error_;
      const double land_descent_timeout = std::max(20.0, (max_height_ + 0.5) / land_speed_ + 15.0);
      if (!reason.empty() || reset || xy_drift || (t - phase_started_ > land_descent_timeout)) {
        const std::string why = !reason.empty() ? reason :
          reset ? "EKF local frame reset during landing" :
          xy_drift ? "horizontal tracking error during landing" :
          "Offboard landing timeout";
        request_auto_land(why);
        return;
      }
      const bool land_fresh = (t - land_received_ < land_timeout_);
      if (land_fresh && landed_.landed) {
        if (settled_since_ == 0.0) {
          settled_since_ = t;
          RCLCPP_INFO(get_logger(), "Touchdown confirmed in Offboard; settling before disarm");
        }
        if (t - settled_since_ >= 1.0) {
          command(Command::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0F, 0.0F);
        }
      } else {
        settled_since_ = 0.0;
      }
      publish_setpoint();
      return;
    }
    if (armed() && status_.nav_state != Status::NAVIGATION_STATE_OFFBOARD) {
      abort("vehicle armed outside Offboard; pilot/PX4 takes control");
      return;
    }
    if ((phase_ == Phase::Arm || phase_ == Phase::Liftoff ||
      phase_ == Phase::Takeoff || phase_ == Phase::HoverTrack) &&
      status_.nav_state != Status::NAVIGATION_STATE_OFFBOARD)
    {
      abort("Offboard exited; pilot/PX4 takes control");
      return;
    }
    if ((phase_ == Phase::Liftoff || phase_ == Phase::Takeoff || phase_ == Phase::HoverTrack) &&
      !armed())
    {
      abort("vehicle disarmed");
      return;
    }
    const bool pre_arm = phase_ == Phase::Prestream || phase_ == Phase::Mode ||
      (phase_ == Phase::Arm && !armed());
    const auto reason = health(t, pre_arm);
    const bool reset = position_.xy_reset_counter != xy_reset_ ||
      position_.z_reset_counter != z_reset_ || position_.heading_reset_counter != heading_reset_;
    if (!reason.empty() || reset || t - mission_started_ > mission_timeout_) {
      const std::string why = !reason.empty() ? reason : reset ? "EKF local frame reset" : "mission timeout";
      if (armed()) {request_auto_land(why);} else {abort(why);}
      return;
    }
    if (std::hypot(position_.x - origin_[0], position_.y - origin_[1]) > radius_ ||
      origin_[2] - position_.z > max_height_)
    {
      if (armed()) {request_auto_land("mission position limit exceeded");} else {abort("vehicle moved before takeoff");}
      return;
    }
    if (phase_ == Phase::Prestream && t - phase_started_ >= prestream_) {
      phase_ = Phase::Mode;
      phase_started_ = t;
      last_command_time_ = -1e9;
    }
    if (phase_ == Phase::Mode) {
      if (status_.nav_state == Status::NAVIGATION_STATE_OFFBOARD) {
        phase_ = Phase::Arm;
        phase_started_ = t;
        last_command_time_ = -1e9;
        pending_command_ = 0;
        RCLCPP_INFO(get_logger(), "PX4 in Offboard mode; verifying preflight checks and arming");
      } else {
        command(Command::VEHICLE_CMD_DO_SET_MODE, 1.0F, 6.0F);
      }
    }
    if (phase_ == Phase::Arm) {
      if (armed()) {
        origin_ = current();
        yaw_ = position_.heading;
        xy_reset_ = position_.xy_reset_counter;
        z_reset_ = position_.z_reset_counter;
        heading_reset_ = position_.heading_reset_counter;
        phase_ = Phase::Liftoff;
        phase_started_ = t;
        settled_since_ = 0.0;
        pending_command_ = 0;
        last_command_time_ = -1e9;
        RCLCPP_INFO(
          get_logger(),
          "PX4 armed in Offboard (origin NED=%.2f, %.2f, %.2f, heading=%.1f deg); starting Offboard liftoff",
          origin_[0], origin_[1], origin_[2], yaw_ * 180.0 / kPi);
      } else if (!status_.pre_flight_checks_pass) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Waiting for PX4 preflight checks in Offboard (%s)", preflight_diag(t).c_str());
      } else {
        command(Command::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0F, 0.0F);
      }
    }
    if ((phase_ == Phase::Mode || phase_ == Phase::Arm) && t - phase_started_ > command_timeout_) {
      if (phase_ == Phase::Mode) {
        abort("Offboard mode feedback timeout");
      } else if (!status_.pre_flight_checks_pass) {
        abort("PX4 preflight checks not passed in Offboard (" + preflight_diag(t) + ")");
      } else {
        abort("arm feedback timeout");
      }
      return;
    }
    if (phase_ == Phase::Liftoff) {
      const double liftoff_target = std::min(height_, liftoff_target_height_);
      setpoint_ = {origin_[0], origin_[1], origin_[2] - liftoff_target};
      velocity_ = {0.0, 0.0, -std::max(vertical_speed_, liftoff_speed_)};
      if (std::hypot(position_.x - origin_[0], position_.y - origin_[1]) > tracking_error_) {
        request_auto_land("horizontal tracking error exceeded during liftoff");
        return;
      }
      const double climbed = origin_[2] - position_.z;
      const double liftoff_threshold = std::min(liftoff_altitude_, 0.5 * height_);
      const bool land_fresh = (t - land_received_ < land_timeout_);
      const bool airborne = land_fresh && !landed_.landed && !landed_.ground_contact;
      if (airborne && climbed >= liftoff_threshold) {
        const double liftoff_elapsed = t - phase_started_;
        setpoint_ = {origin_[0], origin_[1], position_.z};
        begin_leg({origin_[0], origin_[1], origin_[2] - height_}, Phase::Takeoff, t,
          static_cast<double>(position_.vz));
        RCLCPP_INFO(
          get_logger(),
          "Liftoff confirmed at +%.2f m after %.2f s; climbing smoothly to %.2f m",
          climbed, liftoff_elapsed, height_);
      } else if (t - phase_started_ > liftoff_timeout_) {
        if (land_fresh && landed_.landed) {
          request_land("liftoff timeout while still landed");
        } else {
          request_auto_land("liftoff timeout");
        }
        return;
      }
    }
    if (phase_ == Phase::Takeoff) {
      const double elapsed = std::max(0.0, t - phase_started_);
      const double u = std::clamp(elapsed / leg_duration_, 0.0, 1.0);
      const double h01 = u * u * (3.0 - 2.0 * u);
      const double dh01 = 6.0 * u * (1.0 - u) / leg_duration_;
      const double h10 = (u * u * u - 2.0 * u * u + u) * leg_duration_;
      const double dh10 = 3.0 * u * u - 4.0 * u + 1.0;
      for (size_t i = 0; i < 3; ++i) {
        const double delta = goal_[i] - leg_start_[i];
        setpoint_[i] = leg_start_[i] + delta * h01 + leg_initial_vel_[i] * h10;
        velocity_[i] = delta * dh01 + leg_initial_vel_[i] * dh10;
      }
      if (distance(current(), setpoint_) > tracking_error_) {
        request_auto_land("tracking error exceeded during takeoff");
        return;
      }
      const double speed = std::hypot(std::hypot(position_.vx, position_.vy), position_.vz);
      if (u == 1.0 && distance(current(), goal_) < tolerance_ && speed < velocity_tolerance_) {
        if (settled_since_ == 0.0) {settled_since_ = t;}
        if (t - settled_since_ >= hover_time_) {
          phase_ = Phase::HoverTrack;
          phase_started_ = t;
          has_active_cmd_ = false;
          planner_idle_logged_ = false;
          if ((t - last_cmd_received_) <= cmd_timeout_) {
            ignore_stale_traj_id_ = true;
            ignored_traj_id_ = last_cmd_.trajectory_id;
            stale_traj_logged_ = false;
          } else {
            ignore_stale_traj_id_ = false;
          }
          setpoint_ = goal_;
          velocity_.fill(0.0);
          RCLCPP_INFO(
            get_logger(),
            "Hover stable at %.2f m; ready for EGO-Planner /position_cmd (call ~/land to land)",
            height_);
        }
      } else {
        settled_since_ = 0.0;
      }
      if (elapsed > leg_duration_ + settle_timeout_ + hover_time_) {
        request_auto_land("takeoff settle timeout");
        return;
      }
    } else if (phase_ == Phase::HoverTrack) {
      handle_hover_track(t);
    }
    publish_setpoint();
  }

  bool auto_start_{false}, require_vio_{true}, offboard_land_{true}, use_planner_yaw_{false};
  double height_, min_height_, vertical_speed_, hover_time_;
  double liftoff_target_height_, liftoff_speed_, liftoff_altitude_, liftoff_timeout_, land_speed_;
  double max_vel_xy_, max_vel_z_, cmd_timeout_;
  double tolerance_, velocity_tolerance_, radius_, max_height_, tracking_error_, initial_cmd_max_jump_;
  double prestream_, command_timeout_, settle_timeout_, mission_timeout_;
  double position_timeout_, status_timeout_, land_timeout_, vio_timeout_, min_vio_rate_;
  uint8_t target_system_, target_component_, source_system_, source_component_;
  Phase phase_{Phase::Idle};
  Status status_{};
  LocalPosition position_{};
  LandDetected landed_{};
  FailsafeFlags failsafe_flags_{};
  PositionCommand last_cmd_{};
  double status_received_{-1e9}, position_received_{-1e9}, land_received_{-1e9};
  double failsafe_flags_received_{-1e9}, vio_received_{-1e9}, last_cmd_received_{-1e9};
  uint64_t last_vio_stamp_{0};
  std::deque<double> vio_times_;
  Point origin_{}, setpoint_{}, velocity_{}, leg_start_{}, goal_{}, leg_initial_vel_{};
  double yaw_{0.0}, mission_started_{0.0}, phase_started_{0.0}, last_command_time_{-1e9};
  double leg_duration_{1.0}, settled_since_{0.0};
  bool has_active_cmd_{false}, planner_idle_logged_{false};
  bool ignore_stale_traj_id_{false}, stale_traj_logged_{false};
  uint32_t ignored_traj_id_{0};
  uint8_t xy_reset_{0}, z_reset_{0}, heading_reset_{0};
  uint32_t pending_command_{0};
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<Command>::SharedPtr command_pub_;
  rclcpp::Subscription<Status>::SharedPtr status_sub_;
  rclcpp::Subscription<LocalPosition>::SharedPtr position_sub_;
  rclcpp::Subscription<LandDetected>::SharedPtr land_sub_;
  rclcpp::Subscription<FailsafeFlags>::SharedPtr failsafe_flags_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr vio_sub_;
  rclcpp::Subscription<Ack>::SharedPtr ack_sub_;
  rclcpp::Subscription<PositionCommand>::SharedPtr cmd_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_service_, land_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace px4_ego_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<px4_ego_bridge::EgoOffboardTracker>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("ego_offboard_tracker"), "%s", e.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
