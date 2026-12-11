#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <GeographicLib/Geodesic.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <mavros_msgs/msg/altitude.hpp>
#include <mavros_msgs/msg/attitude_target.hpp>
#include <mavros_msgs/msg/manual_control.hpp>
#include <mavros_msgs/msg/position_target.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/status_text.hpp>
#include <mavros_msgs/msg/thrust.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_ros/qos.hpp>
#include <clover_msgs/msg/nav_target.hpp>
#include <clover_msgs/msg/state.hpp>
#include <clover_msgs/srv/get_telemetry.hpp>
#include <clover_msgs/srv/navigate.hpp>
#include <clover_msgs/srv/navigate_global.hpp>
#include <clover_msgs/srv/set_altitude.hpp>
#include <clover_msgs/srv/set_attitude.hpp>
#include <clover_msgs/srv/set_position.hpp>
#include <clover_msgs/srv/set_rates.hpp>
#include <clover_msgs/srv/set_velocity.hpp>
#include <clover_msgs/srv/set_yaw.hpp>
#include <clover_msgs/srv/set_yaw_rate.hpp>

using namespace std::chrono_literals;

namespace clover_core
{

class SimpleOffboardNode final : public rclcpp::Node
{
  using Point = geometry_msgs::msg::Point;
  using PointStamped = geometry_msgs::msg::PointStamped;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using QuaternionStamped = geometry_msgs::msg::QuaternionStamped;
  using TransformStamped = geometry_msgs::msg::TransformStamped;
  using Vector3Stamped = geometry_msgs::msg::Vector3Stamped;
  using PositionTarget = mavros_msgs::msg::PositionTarget;
  using SteadyClock = std::chrono::steady_clock;

  enum SetpointType : uint8_t {
    NONE = 0,
    NAVIGATE,
    NAVIGATE_GLOBAL,
    POSITION,
    VELOCITY,
    ATTITUDE,
    RATES,
    ALTITUDE,
    YAW,
    YAW_RATE
  };

  enum YawType : uint8_t { YAW_ANGLE = 0, YAW_RATE_MODE = 1, TOWARDS = 2 };

public:
  explicit SimpleOffboardNode(const rclcpp::NodeOptions & options)
  : Node("simple_offboard", options), tf_buffer_(get_clock())
  {
    mavros_ns_ = declare_parameter<std::string>("mavros", "mavros");
    local_frame_ = declare_parameter<std::string>("local_frame", "map");
    fcu_frame_ = declare_parameter<std::string>("fcu_frame", "base_link");
    target_frame_ = declare_parameter<std::string>("target_frame", "navigate_target");
    setpoint_frame_ = declare_parameter<std::string>("setpoint", "setpoint");
    body_frame_ = declare_parameter<std::string>("body_frame", "body");
    terrain_frame_ = declare_parameter<std::string>("terrain_frame", "terrain");
    terrain_frame_mode_ = declare_parameter<std::string>("terrain_frame_mode", "altitude");
    range_topic_ = declare_parameter<std::string>("range_topic", "/rangefinder/range");
    default_speed_ = declare_parameter<float>("default_speed", 0.5F);
    auto_release_ = declare_parameter<bool>("auto_release", true);
    land_only_in_offboard_ = declare_parameter<bool>("land_only_in_offboard", true);
    nav_from_sp_ = declare_parameter<bool>("nav_from_sp", true);
    check_kill_switch_ = declare_parameter<bool>("check_kill_switch", true);
    state_timeout_sec_ = declare_parameter<double>("state_timeout", 3.0);
    local_position_timeout_sec_ = declare_parameter<double>("local_position_timeout", 2.0);
    velocity_timeout_sec_ = declare_parameter<double>("velocity_timeout", 2.0);
    global_position_timeout_sec_ = declare_parameter<double>("global_position_timeout", 10.0);
    battery_timeout_sec_ = declare_parameter<double>("battery_timeout", 2.0);
    manual_control_timeout_sec_ = declare_parameter<double>("manual_control_timeout", 0.0);
    transform_timeout_sec_ = declare_parameter<double>("transform_timeout", 0.5);
    telemetry_transform_timeout_sec_ = declare_parameter<double>(
      "telemetry_transform_timeout", 0.5);
    offboard_timeout_sec_ = declare_parameter<double>("offboard_timeout", 3.0);
    land_timeout_sec_ = declare_parameter<double>("land_timeout", 3.0);
    arming_timeout_sec_ = declare_parameter<double>("arming_timeout", 4.0);
    setpoint_rate_ = declare_parameter<double>("setpoint_rate", 30.0);

    if (setpoint_rate_ <= 0.0 || !std::isfinite(setpoint_rate_)) {
      throw std::invalid_argument("setpoint_rate must be a finite positive value");
    }

    std::vector<std::string> configured_reference_frames = declare_parameter<std::vector<std::string>>(
      "reference_frames", std::vector<std::string>{});
    for (const auto & entry : configured_reference_frames) {
      const auto separator = entry.find('=');
      if (separator == std::string::npos || separator == 0 || separator + 1 >= entry.size()) {
        throw std::invalid_argument("reference_frames entries must use child=parent syntax");
      }
      reference_frames_[entry.substr(0, separator)] = entry.substr(separator + 1);
    }
    reference_frames_.insert({body_frame_, local_frame_});
    reference_frames_.insert({fcu_frame_, local_frame_});
    if (!target_frame_.empty()) {
      reference_frames_.insert({target_frame_, local_frame_});
    }

    state_timeout_ = rclcpp::Duration::from_seconds(state_timeout_sec_);
    local_position_timeout_ = rclcpp::Duration::from_seconds(local_position_timeout_sec_);
    velocity_timeout_ = rclcpp::Duration::from_seconds(velocity_timeout_sec_);
    global_position_timeout_ = rclcpp::Duration::from_seconds(global_position_timeout_sec_);
    battery_timeout_ = rclcpp::Duration::from_seconds(battery_timeout_sec_);
    manual_control_timeout_ = rclcpp::Duration::from_seconds(manual_control_timeout_sec_);
    transform_timeout_ = rclcpp::Duration::from_seconds(transform_timeout_sec_);
    telemetry_transform_timeout_ = rclcpp::Duration::from_seconds(
      telemetry_transform_timeout_sec_);
    offboard_timeout_ = rclcpp::Duration::from_seconds(offboard_timeout_sec_);
    land_timeout_ = rclcpp::Duration::from_seconds(land_timeout_sec_);
    arming_timeout_ = rclcpp::Duration::from_seconds(arming_timeout_sec_);

    transform_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    body_tf_.child_frame_id = body_frame_;
    target_tf_.child_frame_id = target_frame_;
    setpoint_tf_.child_frame_id = setpoint_frame_;

    service_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    telemetry_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    tf_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions subscription_options;
    subscription_options.callback_group = telemetry_group_;
    rclcpp::SubscriptionOptions tf_options;
    tf_options.callback_group = tf_group_;
    transform_listener_ = std::make_shared<tf2_ros::TransformListener>(
      tf_buffer_, this, false, tf2_ros::DynamicListenerQoS(), tf2_ros::StaticListenerQoS(),
      tf_options, tf_options);
    tf_buffer_.setUsingDedicatedThread(true);

    state_sub_ = create_subscription<mavros_msgs::msg::State>(
      topic("state"), rclcpp::SensorDataQoS(),
      [this](mavros_msgs::msg::State::ConstSharedPtr msg) { handle_state(*msg); },
      subscription_options);
    velocity_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      topic("local_position/velocity_body"), rclcpp::SensorDataQoS(),
      [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        velocity_ = *msg;
      }, subscription_options);
    global_position_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      topic("global_position/global"), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        global_position_ = *msg;
      }, subscription_options);
    battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      topic("battery"), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::BatteryState::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        battery_ = *msg;
      }, subscription_options);
    status_text_sub_ = create_subscription<mavros_msgs::msg::StatusText>(
      topic("statustext/recv"), rclcpp::SensorDataQoS(),
      [this](mavros_msgs::msg::StatusText::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        status_text_ = *msg;
      }, subscription_options);
    manual_control_sub_ = create_subscription<mavros_msgs::msg::ManualControl>(
      topic("manual_control/control"), rclcpp::SensorDataQoS(),
      [this](mavros_msgs::msg::ManualControl::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        manual_control_ = *msg;
      }, subscription_options);
    local_position_sub_ = create_subscription<PoseStamped>(
      topic("local_position/pose"), rclcpp::SensorDataQoS(),
      [this](PoseStamped::ConstSharedPtr msg) { handle_local_position(*msg); },
      subscription_options);

    if (!body_frame_.empty() && !terrain_frame_.empty()) {
      if (terrain_frame_mode_ == "altitude") {
        altitude_sub_ = create_subscription<mavros_msgs::msg::Altitude>(
          topic("altitude"), rclcpp::SensorDataQoS(),
          [this](mavros_msgs::msg::Altitude::ConstSharedPtr msg) { handle_altitude(*msg); },
          subscription_options);
      } else if (terrain_frame_mode_ == "range") {
        // A range sample can wait for future TF data. Keep that wait off the telemetry group.
        range_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        auto range_options = subscription_options;
        range_options.callback_group = range_group_;
        range_sub_ = create_subscription<sensor_msgs::msg::Range>(
          range_topic_, rclcpp::SensorDataQoS(),
          [this](sensor_msgs::msg::Range::ConstSharedPtr msg) { handle_range(*msg); },
          range_options);
      } else {
        throw std::invalid_argument("terrain_frame_mode must be altitude or range");
      }
    }

    arming_client_ = create_client<mavros_msgs::srv::CommandBool>(topic("cmd/arming"));
    set_mode_client_ = create_client<mavros_msgs::srv::SetMode>(topic("set_mode"));

    position_pub_ = create_publisher<PoseStamped>(topic("setpoint_position/local"), 1);
    position_raw_pub_ = create_publisher<PositionTarget>(topic("setpoint_raw/local"), 1);
    attitude_pub_ = create_publisher<PoseStamped>(topic("setpoint_attitude/attitude"), 1);
    attitude_raw_pub_ = create_publisher<mavros_msgs::msg::AttitudeTarget>(
      topic("setpoint_raw/attitude"), 1);
    thrust_pub_ = create_publisher<mavros_msgs::msg::Thrust>(topic("setpoint_attitude/thrust"), 1);
    state_pub_ = create_publisher<clover_msgs::msg::State>(
      "/simple_offboard/state", rclcpp::QoS(1).transient_local());
    target_pub_ = create_publisher<clover_msgs::msg::NavTarget>(
      "/simple_offboard/target", rclcpp::QoS(1).transient_local());

    get_telemetry_service_ = create_service<clover_msgs::srv::GetTelemetry>(
      "get_telemetry",
      [this](const clover_msgs::srv::GetTelemetry::Request::SharedPtr request,
        clover_msgs::srv::GetTelemetry::Response::SharedPtr response) {
        get_telemetry(*request, *response);
      },
      rclcpp::ServicesQoS(), service_group_);
    navigate_service_ = create_service<clover_msgs::srv::Navigate>(
      "navigate",
      [this](const clover_msgs::srv::Navigate::Request::SharedPtr request,
        clover_msgs::srv::Navigate::Response::SharedPtr response) {
        navigate(*request, *response);
      },
      rclcpp::ServicesQoS(), service_group_);
    navigate_global_service_ = create_service<clover_msgs::srv::NavigateGlobal>(
      "navigate_global",
      [this](const clover_msgs::srv::NavigateGlobal::Request::SharedPtr request,
        clover_msgs::srv::NavigateGlobal::Response::SharedPtr response) {
        navigate_global(*request, *response);
      },
      rclcpp::ServicesQoS(), service_group_);
    set_altitude_service_ = create_service<clover_msgs::srv::SetAltitude>(
      "set_altitude",
      [this](const clover_msgs::srv::SetAltitude::Request::SharedPtr request,
        clover_msgs::srv::SetAltitude::Response::SharedPtr response) {
        set_altitude(*request, *response);
      },
      rclcpp::ServicesQoS(), service_group_);
    set_yaw_service_ = create_service<clover_msgs::srv::SetYaw>(
      "set_yaw",
      [this](const clover_msgs::srv::SetYaw::Request::SharedPtr request,
        clover_msgs::srv::SetYaw::Response::SharedPtr response) {
        set_yaw(*request, *response);
      },
      rclcpp::ServicesQoS(), service_group_);
    set_yaw_rate_service_ = create_service<clover_msgs::srv::SetYawRate>(
      "set_yaw_rate",
      [this](const clover_msgs::srv::SetYawRate::Request::SharedPtr request,
        clover_msgs::srv::SetYawRate::Response::SharedPtr response) {
        set_yaw_rate(*request, *response);
      },
      rclcpp::ServicesQoS(), service_group_);
    set_position_service_ = create_service<clover_msgs::srv::SetPosition>(
      "set_position",
      [this](const clover_msgs::srv::SetPosition::Request::SharedPtr request,
        clover_msgs::srv::SetPosition::Response::SharedPtr response) {
        set_position(*request, *response);
      },
      rclcpp::ServicesQoS(), service_group_);
    set_velocity_service_ = create_service<clover_msgs::srv::SetVelocity>(
      "set_velocity",
      [this](const clover_msgs::srv::SetVelocity::Request::SharedPtr request,
        clover_msgs::srv::SetVelocity::Response::SharedPtr response) {
        set_velocity(*request, *response);
      },
      rclcpp::ServicesQoS(), service_group_);
    set_attitude_service_ = create_service<clover_msgs::srv::SetAttitude>(
      "set_attitude",
      [this](const clover_msgs::srv::SetAttitude::Request::SharedPtr request,
        clover_msgs::srv::SetAttitude::Response::SharedPtr response) {
        set_attitude(*request, *response);
      },
      rclcpp::ServicesQoS(), service_group_);
    set_rates_service_ = create_service<clover_msgs::srv::SetRates>(
      "set_rates",
      [this](const clover_msgs::srv::SetRates::Request::SharedPtr request,
        clover_msgs::srv::SetRates::Response::SharedPtr response) {
        set_rates(*request, *response);
      },
      rclcpp::ServicesQoS(), service_group_);
    land_service_ = create_service<std_srvs::srv::Trigger>(
      "land", [this](const std_srvs::srv::Trigger::Request::SharedPtr request,
        std_srvs::srv::Trigger::Response::SharedPtr response) { land(*request, *response); },
      rclcpp::ServicesQoS(), service_group_);
    release_service_ = create_service<std_srvs::srv::Trigger>(
      "/simple_offboard/release",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr request,
        std_srvs::srv::Trigger::Response::SharedPtr response) { release(*request, *response); },
      rclcpp::ServicesQoS(), service_group_);

    setpoint_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / setpoint_rate_),
      [this]() { publish_setpoint(); }, timer_group_);
    setpoint_timer_->cancel();
    position_msg_.header.frame_id = local_frame_;
    position_raw_msg_.header.frame_id = local_frame_;
    position_raw_msg_.coordinate_frame = PositionTarget::FRAME_LOCAL_NED;
    setpoint_lat_ = setpoint_lon_ = NAN;
    yaw_local_ = 0.0;
    yaw_type_ = YAW_ANGLE;
    publish_nav_target(false);
    RCLCPP_INFO(get_logger(), "simple_offboard ready");
  }

private:
  std::string topic(const std::string & suffix) const
  {
    return "/" + mavros_ns_ + "/" + suffix;
  }

  static double distance(const Point & a, const Point & b)
  {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  }

  static float safe(float value)
  {
    return std::isfinite(value) ? value : 0.0F;
  }

  static std::chrono::nanoseconds tf_timeout(const rclcpp::Duration & timeout)
  {
    return std::chrono::nanoseconds(timeout.nanoseconds());
  }

  bool timed_out(const std_msgs::msg::Header & header, const rclcpp::Duration & timeout) const
  {
    if (header.stamp.sec == 0 && header.stamp.nanosec == 0) {
      return true;
    }
    return (now() - rclcpp::Time(header.stamp, get_clock()->get_clock_type())) > timeout;
  }

  template<typename StampedT>
  bool timed_out(const StampedT & message, const rclcpp::Duration & timeout) const
  {
    return timed_out(message.header, timeout);
  }

  static double receipt_age(const std::optional<SteadyClock::time_point> & received)
  {
    return received ? std::chrono::duration<double>(SteadyClock::now() - *received).count() :
           std::numeric_limits<double>::infinity();
  }

  bool wait_transform(
    const std::string & target, const std::string & source,
    const rclcpp::Time & stamp, const rclcpp::Duration & timeout) const
  {
    return tf_buffer_.canTransform(target, source, stamp, tf_timeout(timeout));
  }

  void handle_state(const mavros_msgs::msg::State & state)
  {
    bool was_armed;
    bool was_offboard;
    {
      std::lock_guard<std::mutex> lock(telemetry_mutex_);
      was_armed = state_.armed;
      was_offboard = state_.mode == "OFFBOARD";
      state_ = state;
      state_received_ = SteadyClock::now();
    }
    // Once in OFFBOARD, a heartbeat with the same arm state only refreshes telemetry.
    if (state.connected && was_offboard && state.mode == "OFFBOARD" && was_armed == state.armed) {
      return;
    }
    {
      std::unique_lock<std::recursive_mutex> lock(control_mutex_);
      if (state.mode != "OFFBOARD") {
        nav_from_sp_flag_ = false;
      }
      const bool disarmed = was_armed && !state.armed;
      const bool interrupted_transition = wait_armed_ && (disarmed ||
        (was_offboard && state.mode != "OFFBOARD") ||
        (preoffboard_mode_ && state.mode != *preoffboard_mode_ && state.mode != "OFFBOARD"));
      if (state.mode == "OFFBOARD") {
        preoffboard_mode_.reset();
      }
      const bool released = auto_release_ && ((was_offboard && state.mode != "OFFBOARD") || disarmed);
      if ((!state.connected && setpoint_type_ != NONE) || interrupted_transition || released) {
        reset_setpoint_state();
      } else if (disarmed) {
        deactivate_target();
      }
    }
  }

  void handle_local_position(const PoseStamped & pose)
  {
    {
      std::lock_guard<std::mutex> lock(telemetry_mutex_);
      local_position_ = pose;
      local_position_received_ = SteadyClock::now();
    }
    if (body_frame_.empty()) {
      return;
    }
    if (body_tf_.header.stamp == pose.header.stamp &&
      (pose.header.stamp.sec != 0 || pose.header.stamp.nanosec != 0))
    {
      return;
    }
    tf2::Quaternion orientation;
    tf2::fromMsg(pose.pose.orientation, orientation);
    tf2::Quaternion yaw_only;
    yaw_only.setRPY(0.0, 0.0, tf2::getYaw(orientation));
    body_tf_.transform.rotation = tf2::toMsg(yaw_only);
    body_tf_.transform.translation.x = pose.pose.position.x;
    body_tf_.transform.translation.y = pose.pose.position.y;
    body_tf_.transform.translation.z = pose.pose.position.z;
    body_tf_.header.frame_id = pose.header.frame_id;
    body_tf_.header.stamp = pose.header.stamp;
    transform_broadcaster_->sendTransform(body_tf_);
  }

  void publish_terrain(double distance_m, const builtin_interfaces::msg::Time & stamp)
  {
    // The range stream can arrive before MAVROS and the body broadcaster populate TF.
    std::string tf_error;
    if (!tf_buffer_.canTransform(local_frame_, body_frame_, tf2::TimePointZero, &tf_error)) {
      return;
    }
    try {
      auto transform = tf_buffer_.lookupTransform(
        local_frame_, body_frame_, tf2::TimePointZero);
      transform.header.stamp = stamp;
      transform.child_frame_id = terrain_frame_;
      transform.transform.translation.z -= distance_m;
      transform_broadcaster_->sendTransform(transform);
    } catch (const tf2::TransformException & error) {
      RCLCPP_DEBUG(get_logger(), "Terrain transform unavailable: %s", error.what());
    }
  }

  void handle_altitude(const mavros_msgs::msg::Altitude & altitude)
  {
    if (std::isfinite(altitude.bottom_clearance)) {
      publish_terrain(altitude.bottom_clearance, altitude.header.stamp);
    }
  }

  void handle_range(const sensor_msgs::msg::Range & range)
  {
    if (!std::isfinite(range.range) || range.range < range.min_range ||
      range.range > range.max_range || range.header.frame_id.empty() ||
      (range.header.stamp.sec == 0 && range.header.stamp.nanosec == 0))
    {
      return;
    }
    const rclcpp::Time stamp(range.header.stamp, get_clock()->get_clock_type());
    try {
      PointStamped ray_end;
      ray_end.header = range.header;
      ray_end.point.x = range.range;
      const auto floor = tf_buffer_.transform(ray_end, local_frame_, 100ms);
      auto terrain = tf_buffer_.lookupTransform(
        local_frame_, body_frame_, stamp, rclcpp::Duration::from_seconds(0.1));
      terrain.child_frame_id = terrain_frame_;
      terrain.transform.translation.z = floor.point.z;
      transform_broadcaster_->sendTransform(terrain);
    } catch (const tf2::TransformException & error) {
      RCLCPP_DEBUG(get_logger(), "Range terrain transform unavailable: %s", error.what());
    }
  }

  void get_telemetry(
    const clover_msgs::srv::GetTelemetry::Request & request,
    clover_msgs::srv::GetTelemetry::Response & response)
  {
    const rclcpp::Time latest(0, 0, get_clock()->get_clock_type());
    const std::string frame_id = request.frame_id.empty() ? local_frame_ : request.frame_id;
    response.frame_id = frame_id;
    response.x = response.y = response.z = NAN;
    response.lat = response.lon = response.alt = NAN;
    response.vx = response.vy = response.vz = NAN;
    response.roll = response.pitch = response.yaw = NAN;
    response.roll_rate = response.pitch_rate = response.yaw_rate = NAN;
    response.voltage = response.cell_voltage = NAN;

    mavros_msgs::msg::State state;
    std::optional<SteadyClock::time_point> state_received;
    geometry_msgs::msg::TwistStamped velocity;
    sensor_msgs::msg::NavSatFix global_position;
    sensor_msgs::msg::BatteryState battery;
    {
      std::lock_guard<std::mutex> lock(telemetry_mutex_);
      state = state_;
      state_received = state_received_;
      velocity = velocity_;
      global_position = global_position_;
      battery = battery_;
    }
    if (receipt_age(state_received) <= state_timeout_.seconds()) {
      response.connected = state.connected;
      response.armed = state.armed;
      response.mode = state.mode;
    }

    try {
      if (!tf_buffer_.canTransform(frame_id, fcu_frame_, latest)) {
        wait_transform(frame_id, fcu_frame_, latest, telemetry_transform_timeout_);
      }
      auto transform = tf_buffer_.lookupTransform(frame_id, fcu_frame_, latest);
      const auto & header = transform.header;
      if ((header.stamp.sec != 0 || header.stamp.nanosec != 0) &&
        timed_out(header, local_position_timeout_))
      {
        throw tf2::ExtrapolationException("Telemetry transform is stale");
      }
      response.x = transform.transform.translation.x;
      response.y = transform.transform.translation.y;
      response.z = transform.transform.translation.z;
      double yaw, pitch, roll;
      tf2::getEulerYPR(transform.transform.rotation, yaw, pitch, roll);
      response.yaw = static_cast<float>(yaw);
      response.pitch = static_cast<float>(pitch);
      response.roll = static_cast<float>(roll);
    } catch (const tf2::TransformException & error) {
      RCLCPP_DEBUG(get_logger(), "%s", error.what());
    }

    if (!timed_out(velocity, velocity_timeout_)) {
      try {
        Vector3Stamped input;
        input.header = velocity.header;
        input.vector = velocity.twist.linear;
        const rclcpp::Time velocity_stamp(input.header.stamp, get_clock()->get_clock_type());
        if (!tf_buffer_.canTransform(frame_id, input.header.frame_id, velocity_stamp)) {
          input.header.stamp = latest;
          if (!tf_buffer_.canTransform(frame_id, input.header.frame_id, latest)) {
            wait_transform(frame_id, input.header.frame_id, latest, telemetry_transform_timeout_);
          }
        }
        auto output = tf_buffer_.transform(input, frame_id);
        response.vx = output.vector.x;
        response.vy = output.vector.y;
        response.vz = output.vector.z;
      } catch (const tf2::TransformException &) {
      }
      response.yaw_rate = velocity.twist.angular.z;
      response.pitch_rate = velocity.twist.angular.y;
      response.roll_rate = velocity.twist.angular.x;
    }
    if (!timed_out(global_position, global_position_timeout_)) {
      response.lat = global_position.latitude;
      response.lon = global_position.longitude;
      response.alt = global_position.altitude;
    }
    if (!timed_out(battery, battery_timeout_)) {
      response.voltage = battery.voltage;
      if (!battery.cell_voltage.empty()) {
        response.cell_voltage = battery.cell_voltage[0];
      }
    }
  }

  mavros_msgs::msg::State check_state()
  {
    std::optional<SteadyClock::time_point> received;
    mavros_msgs::msg::State state;
    {
      std::lock_guard<std::mutex> lock(telemetry_mutex_);
      received = state_received_;
      state = state_;
    }
    const auto age = receipt_age(received);
    if (age > state_timeout_.seconds()) {
      RCLCPP_WARN(get_logger(),
        "MAVROS state callback age %.3f s (limit %.3f s, matched publishers %zu)",
        age, state_timeout_.seconds(), state_sub_->get_publisher_count());
      throw std::runtime_error("State timeout, check mavros settings");
    }
    if (!state.connected) {
      throw std::runtime_error("No connection to FCU, https://clover.coex.tech/connection");
    }
    return state;
  }

  void check_manual_control()
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    if (manual_control_timeout_.nanoseconds() != 0 &&
      timed_out(manual_control_, manual_control_timeout_))
    {
      throw std::runtime_error("Manual control timeout, RC is switched off?");
    }
    if (check_kill_switch_) {
      constexpr uint8_t SWITCH_POS_ON = 1;
      constexpr int KILL_SWITCH_BIT = 12;
      const uint8_t kill_switch = static_cast<uint8_t>(
        (manual_control_.buttons & (0b11U << KILL_SWITCH_BIT)) >> KILL_SWITCH_BIT);
      if (kill_switch == SWITCH_POS_ON) {
        throw std::runtime_error("Kill switch is on");
      }
    }
  }

  mavros_msgs::msg::State state_snapshot() const
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    return state_;
  }

  mavros_msgs::msg::StatusText status_snapshot() const
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    return status_text_;
  }

  void wait_for_state(
    const std::function<bool(const mavros_msgs::msg::State &)> & predicate,
    const rclcpp::Time & start, const rclcpp::Duration & timeout, const std::string & description,
    bool require_offboard = false)
  {
    while (rclcpp::ok()) {
      const auto state = require_offboard ? check_offboard_transition() : check_state();
      if (predicate(state)) {
        return;
      }
      if ((now() - start) > timeout) {
        std::string error = description;
        const auto text = status_snapshot();
        if (rclcpp::Time(text.header.stamp, get_clock()->get_clock_type()) > start) {
          error += ": " + text.text;
        }
        throw std::runtime_error(error);
      }
      std::this_thread::sleep_for(100ms);
    }
    throw std::runtime_error("ROS shutdown while waiting for FCU state");
  }

  template<typename ClientT, typename RequestT>
  typename ClientT::SharedFuture send_and_wait(
    const typename RequestT::SharedPtr & request, const typename ClientT::SharedPtr & client,
    const std::string & service_name, bool require_offboard = false)
  {
    if (!client->wait_for_service(1s)) {
      throw std::runtime_error("Service unavailable: " + service_name);
    }
    auto future = [&]() {
        std::lock_guard<std::recursive_mutex> lock(control_mutex_);
        if (require_offboard) {
          check_offboard_transition();
        }
        return client->async_send_request(request);
      }();
    if (future.wait_for(2s) != std::future_status::ready) {
      client->remove_pending_request(future.request_id);
      throw std::runtime_error("Timed out calling " + service_name);
    }
    return future.future.share();
  }

  mavros_msgs::msg::State check_offboard_transition(bool allow_prestream = false)
  {
    std::lock_guard<std::recursive_mutex> lock(control_mutex_);
    const auto state = check_state();
    if (!wait_armed_ || setpoint_type_ == NONE ||
      (state.mode != "OFFBOARD" &&
      !(allow_prestream && preoffboard_mode_ && state.mode == *preoffboard_mode_)))
    {
      throw std::runtime_error("OFFBOARD transition was cancelled");
    }
    return state;
  }

  void offboard_and_arm()
  {
    auto state = check_offboard_transition(true);
    if (state.mode != "OFFBOARD") {
      const auto start = now();
      RCLCPP_INFO(get_logger(), "switch to OFFBOARD");
      auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
      request->custom_mode = "OFFBOARD";
      constexpr auto retry_interval = 300ms;
      SteadyClock::time_point next_request{};
      std::optional<int64_t> request_id;
      try {
        while (rclcpp::ok() && (now() - start) <= offboard_timeout_) {
          {
            std::lock_guard<std::recursive_mutex> lock(control_mutex_);
            if (check_offboard_transition(true).mode == "OFFBOARD") {
              preoffboard_mode_.reset();
              break;
            }
            const auto tick = SteadyClock::now();
            if (setpoint_stream_started_ && tick - *setpoint_stream_started_ >= retry_interval &&
              tick >= next_request && set_mode_client_->service_is_ready())
            {
              if (request_id) {
                set_mode_client_->remove_pending_request(*request_id);
                request_id.reset();
              }
              request_id = set_mode_client_->async_send_request(request).request_id;
              next_request = tick + retry_interval;
            }
          }
          std::this_thread::sleep_for(20ms);
        }
      } catch (...) {
        if (request_id) {
          set_mode_client_->remove_pending_request(*request_id);
        }
        throw;
      }
      if (request_id) {
        set_mode_client_->remove_pending_request(*request_id);
      }
      wait_for_state([](const auto & value) {return value.mode == "OFFBOARD";}, start,
        offboard_timeout_, "OFFBOARD timed out");
    }
    state = check_offboard_transition();
    if (!state.armed) {
      const auto start = now();
      RCLCPP_INFO(get_logger(), "arming");
      auto request = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
      request->value = true;
      auto future = send_and_wait<rclcpp::Client<mavros_msgs::srv::CommandBool>,
        mavros_msgs::srv::CommandBool::Request>(request, arming_client_, topic("cmd/arming"), true);
      if (!future.get()->success) {
        throw std::runtime_error("FCU rejected arming request");
      }
      wait_for_state([](const auto & value) {return value.armed;}, start,
        arming_timeout_, "Arming timed out", true);
    }
  }

  PoseStamped global_to_local(double latitude, double longitude)
  {
    sensor_msgs::msg::NavSatFix global;
    {
      std::lock_guard<std::mutex> lock(telemetry_mutex_);
      global = global_position_;
    }
    const auto earth = GeographicLib::Geodesic::WGS84();
    double distance_m, azimuth, unused_azimuth;
    earth.Inverse(global.latitude, global.longitude, latitude, longitude,
      distance_m, azimuth, unused_azimuth);
    const double radians = azimuth * M_PI / 180.0;
    const double x_offset = distance_m * std::sin(radians);
    const double y_offset = distance_m * std::cos(radians);
    if (!wait_transform(local_frame_, fcu_frame_,
      rclcpp::Time(global.header.stamp, get_clock()->get_clock_type()),
      rclcpp::Duration::from_seconds(0.2)))
    {
      throw std::runtime_error("No local position");
    }
    auto local = tf_buffer_.lookupTransform(
      local_frame_, fcu_frame_, rclcpp::Time(global.header.stamp, get_clock()->get_clock_type()));
    PoseStamped pose;
    pose.header.stamp = global.header.stamp;
    pose.header.frame_id = local_frame_;
    pose.pose.position.x = local.transform.translation.x + x_offset;
    pose.pose.position.y = local.transform.translation.y + y_offset;
    pose.pose.orientation.w = 1.0;
    return pose;
  }

  void publish_target_tf(const rclcpp::Time & stamp)
  {
    if (target_frame_.empty()) {
      return;
    }
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw_local_);
    target_tf_.header.frame_id = local_frame_;
    target_tf_.header.stamp = stamp;
    target_tf_.transform.translation.x = setpoint_pose_local_.pose.position.x;
    target_tf_.transform.translation.y = setpoint_pose_local_.pose.position.y;
    target_tf_.transform.translation.z = setpoint_pose_local_.pose.position.z;
    target_tf_.transform.rotation = tf2::toMsg(q);
    transform_broadcaster_->sendTransform(target_tf_);
  }

  void publish(const rclcpp::Time & stamp)
  {
    if (setpoint_type_ == NONE) {
      return;
    }
    const rclcpp::Time latest(0, 0, get_clock()->get_clock_type());
    position_raw_msg_.header.stamp = stamp;

    const bool position_control =
      setpoint_type_ == NAVIGATE || setpoint_type_ == NAVIGATE_GLOBAL || setpoint_type_ == POSITION;
    if (position_control) {
      setpoint_position_.header.stamp = latest;
      setpoint_altitude_.header.stamp = latest;
      try {
        const auto xy = tf_buffer_.transform(setpoint_position_, local_frame_);
        const auto altitude = tf_buffer_.transform(setpoint_altitude_, local_frame_);
        // Keep the last complete local position if either transform fails.
        setpoint_pose_local_.header = xy.header;
        setpoint_pose_local_.pose.position.x = xy.point.x;
        setpoint_pose_local_.pose.position.y = xy.point.y;
        setpoint_pose_local_.pose.position.z = altitude.point.z;
      } catch (const tf2::TransformException & error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
          "can't transform position setpoint: %s", error.what());
      }
      if (setpoint_pose_local_.header.frame_id.empty()) {
        return;
      }
    }

    if (setpoint_type_ == VELOCITY) {
      setpoint_velocity_.header.stamp = latest;
      try {
        setpoint_velocity_local_ = tf_buffer_.transform(setpoint_velocity_, local_frame_);
      } catch (const tf2::TransformException & error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
          "can't transform velocity: %s", error.what());
      }
      if (setpoint_velocity_local_.header.frame_id.empty()) {
        return;
      }
    }

    if (yaw_type_ == YAW_ANGLE) {
      try {
        QuaternionStamped quaternion;
        quaternion.header.stamp = latest;
        quaternion.header.frame_id = yaw_frame_id_;
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, setpoint_yaw_);
        quaternion.quaternion = tf2::toMsg(q);
        yaw_local_ = tf2::getYaw(tf_buffer_.transform(
          quaternion, local_frame_).quaternion);
        yaw_local_valid_ = true;
      } catch (const tf2::TransformException & error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
          "can't transform yaw setpoint: %s", error.what());
        if (!yaw_local_valid_ && (position_control || setpoint_type_ == VELOCITY)) {
          return;
        }
      }
    }

    if (!setpoint_stream_started_) {
      setpoint_stream_started_ = SteadyClock::now();
    }

    if (setpoint_type_ == NAVIGATE || setpoint_type_ == NAVIGATE_GLOBAL) {
      Point start;
      {
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        start = nav_start_.pose.position;
      }
      const double route_distance = distance(start, setpoint_pose_local_.pose.position);
      const double route_time = route_distance / nav_speed_;
      double passed = route_time == 0.0 ? 1.0 :
        std::min((stamp - rclcpp::Time(nav_start_.header.stamp,
        get_clock()->get_clock_type())).seconds() / route_time, 1.0);
      if (wait_armed_) {
        nav_start_.header.stamp = stamp;
        passed = 0.0;
      }
      position_msg_.pose.position.x = start.x +
        (setpoint_pose_local_.pose.position.x - start.x) * passed;
      position_msg_.pose.position.y = start.y +
        (setpoint_pose_local_.pose.position.y - start.y) * passed;
      position_msg_.pose.position.z = start.z +
        (setpoint_pose_local_.pose.position.z - start.z) * passed;
      if (yaw_type_ == TOWARDS) {
        yaw_local_ = std::atan2(position_msg_.pose.position.y - start.y,
          position_msg_.pose.position.x - start.x);
        yaw_local_valid_ = true;
      }
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, yaw_local_);
      position_msg_.pose.orientation = tf2::toMsg(q);
    }

    if (setpoint_type_ == POSITION) {
      position_msg_ = setpoint_pose_local_;
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, yaw_local_);
      position_msg_.pose.orientation = tf2::toMsg(q);
    }

    if (position_control) {
      position_msg_.header.stamp = stamp;
      if (yaw_type_ == YAW_ANGLE || yaw_type_ == TOWARDS) {
        position_pub_->publish(position_msg_);
      } else {
        position_raw_msg_.type_mask = PositionTarget::IGNORE_VX |
          PositionTarget::IGNORE_VY | PositionTarget::IGNORE_VZ |
          PositionTarget::IGNORE_AFX | PositionTarget::IGNORE_AFY |
          PositionTarget::IGNORE_AFZ | PositionTarget::IGNORE_YAW;
        position_raw_msg_.yaw_rate = setpoint_rates_.z;
        position_raw_msg_.position = position_msg_.pose.position;
        position_raw_pub_->publish(position_raw_msg_);
      }
      if (!setpoint_tf_.child_frame_id.empty()) {
        if (setpoint_tf_.header.stamp.sec != 0 || setpoint_tf_.header.stamp.nanosec != 0) {
          if (rclcpp::Time(setpoint_tf_.header.stamp, get_clock()->get_clock_type()) >= stamp) {
            return;
          }
        }
        setpoint_tf_.transform.translation.x = position_msg_.pose.position.x;
        setpoint_tf_.transform.translation.y = position_msg_.pose.position.y;
        setpoint_tf_.transform.translation.z = position_msg_.pose.position.z;
        setpoint_tf_.transform.rotation = position_msg_.pose.orientation;
        setpoint_tf_.header.frame_id = position_msg_.header.frame_id;
        setpoint_tf_.header.stamp = position_msg_.header.stamp;
        transform_broadcaster_->sendTransform(setpoint_tf_);
      }
      publish_target_tf(stamp);
      if (target_active_) {
        update_nav_target();
      }
    }

    if (setpoint_type_ == VELOCITY) {
      position_raw_msg_.type_mask = PositionTarget::IGNORE_PX |
        PositionTarget::IGNORE_PY | PositionTarget::IGNORE_PZ |
        PositionTarget::IGNORE_AFX | PositionTarget::IGNORE_AFY |
        PositionTarget::IGNORE_AFZ;
      position_raw_msg_.type_mask |= yaw_type_ == YAW_ANGLE ?
        PositionTarget::IGNORE_YAW_RATE : PositionTarget::IGNORE_YAW;
      position_raw_msg_.velocity = setpoint_velocity_local_.vector;
      position_raw_msg_.yaw = yaw_local_;
      position_raw_msg_.yaw_rate = setpoint_rates_.z;
      position_raw_pub_->publish(position_raw_msg_);
    }

    if (setpoint_type_ == ATTITUDE) {
      PoseStamped attitude;
      attitude.header.stamp = stamp;
      attitude.header.frame_id = local_frame_;
      tf2::Quaternion q;
      q.setRPY(setpoint_roll_, setpoint_pitch_, yaw_local_);
      attitude.pose.orientation = tf2::toMsg(q);
      attitude_pub_->publish(attitude);
      mavros_msgs::msg::Thrust thrust;
      thrust.header.stamp = stamp;
      thrust.thrust = setpoint_thrust_;
      thrust_pub_->publish(thrust);
    }

    if (setpoint_type_ == RATES) {
      mavros_msgs::msg::AttitudeTarget attitude;
      attitude.header.stamp = stamp;
      attitude.header.frame_id = fcu_frame_;
      attitude.type_mask = mavros_msgs::msg::AttitudeTarget::IGNORE_ATTITUDE;
      attitude.body_rate = setpoint_rates_;
      attitude.thrust = setpoint_thrust_;
      attitude_raw_pub_->publish(attitude);
    }
  }

  void publish_setpoint()
  {
    std::lock_guard<std::recursive_mutex> lock(control_mutex_);
    if (setpoint_type_ == NONE) {
      return;
    }
    try {
      if (wait_armed_) {
        check_offboard_transition(true);
      } else {
        const auto state = check_state();
        if (state.mode != "OFFBOARD" || !state.armed) {
          reset_setpoint_state();
          return;
        }
      }
    } catch (const std::runtime_error & error) {
      RCLCPP_WARN(get_logger(), "Stopping setpoints: %s", error.what());
      reset_setpoint_state();
      return;
    }
    publish(now());
  }

  void publish_state()
  {
    clover_msgs::msg::State message;
    message.mode = static_cast<uint8_t>(setpoint_type_);
    message.yaw_mode = static_cast<uint8_t>(yaw_type_);
    if (setpoint_position_.header.frame_id.empty()) {
      message.x = message.y = message.z = NAN;
    } else {
      message.x = setpoint_position_.point.x;
      message.y = setpoint_position_.point.y;
      message.z = setpoint_altitude_.point.z;
    }
    message.speed = nav_speed_;
    message.lat = setpoint_lat_;
    message.lon = setpoint_lon_;
    message.vx = setpoint_velocity_.vector.x;
    message.vy = setpoint_velocity_.vector.y;
    message.vz = setpoint_velocity_.vector.z;
    message.roll = setpoint_roll_;
    message.pitch = setpoint_pitch_;
    message.yaw = yaw_frame_id_.empty() ? NAN : setpoint_yaw_;
    message.roll_rate = setpoint_rates_.x;
    message.pitch_rate = setpoint_rates_.y;
    message.yaw_rate = setpoint_rates_.z;
    message.thrust = setpoint_thrust_;
    if (setpoint_type_ == VELOCITY) {
      message.xy_frame_id = setpoint_velocity_.header.frame_id;
      message.z_frame_id = setpoint_velocity_.header.frame_id;
    } else {
      message.xy_frame_id = setpoint_position_.header.frame_id;
      message.z_frame_id = setpoint_altitude_.header.frame_id;
    }
    message.yaw_frame_id = yaw_frame_id_;
    state_pub_->publish(message);
  }

  void publish_nav_target(bool active)
  {
    clover_msgs::msg::NavTarget target;
    target.active = active;
    target.frame_id = active ? active_target_frame_id_ : std::string();
    target.marker_id = active ? active_target_marker_id_ : -1;
    target_pub_->publish(target);
  }

  int32_t marker_id_for_frame(const std::string & frame_id) const
  {
    static const std::regex marker_pattern("^aruco_([0-9]+)$");
    std::smatch match;
    if (!std::regex_match(frame_id, match, marker_pattern)) {
      return -1;
    }
    try {
      return static_cast<int32_t>(std::stol(match[1].str()));
    } catch (const std::exception &) {
      return -1;
    }
  }

  void update_nav_target()
  {
    clover_msgs::msg::NavTarget target;
    target.active = true;
    target.frame_id = active_target_frame_id_;
    target.marker_id = active_target_marker_id_;
    target.position_in_map.x = NAN;
    target.position_in_map.y = NAN;
    target.position_in_map.z = NAN;
    PointStamped horizontal_target = setpoint_position_;
    PointStamped altitude_target = setpoint_altitude_;
    const rclcpp::Time latest(0, 0, get_clock()->get_clock_type());
    horizontal_target.header.stamp = latest;
    altitude_target.header.stamp = latest;
    if (horizontal_target.header.frame_id.empty()) horizontal_target.header.frame_id = local_frame_;
    if (altitude_target.header.frame_id.empty()) altitude_target.header.frame_id = local_frame_;
    try {
      if (horizontal_target.header.frame_id != "map") {
        horizontal_target = tf_buffer_.transform(horizontal_target, std::string("map"));
      }
      if (altitude_target.header.frame_id != "map") {
        altitude_target = tf_buffer_.transform(altitude_target, std::string("map"));
      }
      target.position_in_map.x = horizontal_target.point.x;
      target.position_in_map.y = horizontal_target.point.y;
      target.position_in_map.z = altitude_target.point.z;
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
        "can't transform navigation target into map: %s", error.what());
    }
    target_pub_->publish(target);
  }

  void deactivate_target()
  {
    target_active_ = false;
    active_target_frame_id_.clear();
    active_target_marker_id_ = -1;
    publish_nav_target(false);
  }

  void validate_non_infinite(float value, const char * name)
  {
    if (std::isinf(value)) {
      throw std::runtime_error(std::string(name) + " argument cannot be Inf");
    }
  }

  void validate_finite(float value, const char * name)
  {
    if (!std::isfinite(value)) {
      throw std::runtime_error(std::string(name) + " argument cannot be NaN or Inf");
    }
  }

  bool serve(
    SetpointType request_type, float x, float y, float z, float vx, float vy, float vz,
    float roll, float pitch, float yaw, float roll_rate, float pitch_rate, float yaw_rate,
    double latitude, double longitude, float thrust, float speed, std::string frame_id,
    bool auto_arm, bool & success, std::string & response_message)
  {
    const auto stamp = now();
    success = false;
    try {
      if (busy_.exchange(true)) {
        throw std::runtime_error("Busy");
      }
      check_state();
      if (auto_arm) {
        check_manual_control();
      }
      if (frame_id.empty()) {
        frame_id = local_frame_;
      }
      auto ref = reference_frames_.find(frame_id);
      const std::string reference_frame = ref == reference_frames_.end() ? frame_id : ref->second;

      validate_non_infinite(x, "x");
      validate_non_infinite(y, "y");
      validate_non_infinite(z, "z");
      validate_non_infinite(speed, "speed");
      validate_non_infinite(vx, "vx");
      validate_non_infinite(vy, "vy");
      validate_non_infinite(vz, "vz");
      validate_non_infinite(roll, "roll");
      validate_non_infinite(pitch, "pitch");
      validate_non_infinite(roll_rate, "roll_rate");
      validate_non_infinite(pitch_rate, "pitch_rate");
      validate_non_infinite(yaw_rate, "yaw_rate");
      validate_non_infinite(thrust, "thrust");
      if (request_type == NAVIGATE_GLOBAL) {
        validate_finite(latitude, "lat");
        validate_finite(longitude, "lon");
      }
      if (std::isfinite(x) != std::isfinite(y)) {
        throw std::runtime_error("x and y can be set only together");
      }
      if (request_type == NAVIGATE || request_type == NAVIGATE_GLOBAL) {
        sensor_msgs::msg::NavSatFix global;
        PoseStamped local;
        std::optional<SteadyClock::time_point> local_received;
        {
          std::lock_guard<std::mutex> lock(telemetry_mutex_);
          global = global_position_;
          local = local_position_;
          local_received = local_position_received_;
        }
        const auto receive_age = receipt_age(local_received);
        if (receive_age > local_position_timeout_.seconds() ||
          timed_out(local, local_position_timeout_))
        {
          const auto stamp_age = (now() -
            rclcpp::Time(local.header.stamp, get_clock()->get_clock_type())).seconds();
          RCLCPP_WARN(get_logger(),
            "MAVROS local pose callback age %.3f s, source stamp age %.3f s (limit %.3f s)",
            receive_age, stamp_age, local_position_timeout_.seconds());
          throw std::runtime_error("No local position, check settings");
        }
        if (speed < 0.0F) {
          throw std::runtime_error("Navigate speed must be positive, " + std::to_string(speed) + " passed");
        }
        if (speed == 0.0F) {
          speed = default_speed_;
        }
        if (request_type == NAVIGATE_GLOBAL && timed_out(global, global_position_timeout_)) {
          throw std::runtime_error("No global position");
        }
      }

      if (std::isfinite(x) || std::isfinite(y) || std::isfinite(z) ||
        std::isfinite(vx) || std::isfinite(vy) || std::isfinite(vz) || std::isfinite(yaw))
      {
        if (!wait_transform(reference_frame, frame_id, stamp, transform_timeout_)) {
          throw std::runtime_error("Can't transform from " + frame_id + " to " + reference_frame);
        }
        if (!wait_transform(local_frame_, reference_frame, stamp, transform_timeout_)) {
          throw std::runtime_error("Can't transform from " + reference_frame + " to " + local_frame_);
        }
      }

      if (request_type == NAVIGATE_GLOBAL) {
        auto pose_local = global_to_local(latitude, longitude);
        pose_local.header.stamp = stamp;
        const auto xy_in_request_frame = tf_buffer_.transform(pose_local, frame_id);
        x = static_cast<float>(xy_in_request_frame.pose.position.x);
        y = static_cast<float>(xy_in_request_frame.pose.position.y);
      }

      std::unique_lock<std::recursive_mutex> lock(control_mutex_);
      if (std::isfinite(yaw_rate) && request_type > RATES && setpoint_type_ == ATTITUDE) {
        throw std::runtime_error("Yaw rate cannot be set in attitude mode.");
      }
      if (request_type == ALTITUDE &&
        (setpoint_type_ == VELOCITY || setpoint_type_ == ATTITUDE || setpoint_type_ == RATES))
      {
        throw std::runtime_error("Altitude cannot be set in velocity, attitude or rates mode.");
      }
      const auto state = check_state();
      if (!auto_arm && (state.mode != "OFFBOARD" || !state.armed)) {
        reset_setpoint_state();
        throw std::runtime_error(state.mode != "OFFBOARD" ?
          "Copter is not in OFFBOARD mode, use auto_arm?" :
          "Copter is not armed, use auto_arm?");
      }
      if (request_type <= RATES) {
        setpoint_type_ = request_type;
      }
      if (setpoint_type_ != NAVIGATE && setpoint_type_ != NAVIGATE_GLOBAL) {
        nav_from_sp_flag_ = false;
      }
      const bool to_auto_arm = auto_arm && (state.mode != "OFFBOARD" || !state.armed);
      if (to_auto_arm) {
        setpoint_stream_started_.reset();
        yaw_local_valid_ = false;
      }
      if (to_auto_arm || setpoint_type_ != VELOCITY) {
        setpoint_velocity_local_.header.frame_id.clear();
      }
      if (to_auto_arm || setpoint_type_ == VELOCITY || setpoint_type_ == ATTITUDE ||
        setpoint_type_ == RATES)
      {
        setpoint_position_.header.frame_id.clear();
        setpoint_altitude_.header.frame_id.clear();
        setpoint_pose_local_.header.frame_id.clear();
        yaw_frame_id_.clear();
      }
      if (request_type == NAVIGATE || request_type == NAVIGATE_GLOBAL) {
        if (request_type == NAVIGATE_GLOBAL) {
          setpoint_lat_ = latitude;
          setpoint_lon_ = longitude;
        }
        if (nav_from_sp_ && nav_from_sp_flag_) {
          response_message = "Navigating from current setpoint";
          nav_start_ = position_msg_;
        } else {
          std::lock_guard<std::mutex> telemetry_lock(telemetry_mutex_);
          nav_start_ = local_position_;
        }
        nav_start_.header.stamp = stamp;
        if (!std::isnan(speed)) {
          nav_speed_ = speed;
        }
        nav_from_sp_flag_ = true;
      }

      if (setpoint_type_ == NAVIGATE || setpoint_type_ == NAVIGATE_GLOBAL ||
        setpoint_type_ == POSITION)
      {
        PointStamped desired;
        desired.header.frame_id = frame_id;
        desired.header.stamp = stamp;
        desired.point.x = safe(x);
        desired.point.y = safe(y);
        desired.point.z = safe(z);
        desired = tf_buffer_.transform(desired, reference_frame);
        if (std::isfinite(x) && std::isfinite(y)) {
          setpoint_position_ = desired;
        } else if (setpoint_position_.header.frame_id.empty()) {
          std::lock_guard<std::mutex> telemetry_lock(telemetry_mutex_);
          setpoint_position_.header = local_position_.header;
          setpoint_position_.point = local_position_.pose.position;
        }
        if (std::isfinite(z)) {
          setpoint_altitude_ = desired;
        } else if (setpoint_altitude_.header.frame_id.empty()) {
          std::lock_guard<std::mutex> telemetry_lock(telemetry_mutex_);
          setpoint_altitude_.header = local_position_.header;
          setpoint_altitude_.point = local_position_.pose.position;
        }
      }

      if (request_type == VELOCITY) {
        Vector3Stamped desired;
        desired.header.frame_id = frame_id;
        desired.header.stamp = stamp;
        desired.vector.x = safe(vx);
        desired.vector.y = safe(vy);
        desired.vector.z = safe(vz);
        desired = tf_buffer_.transform(desired, reference_frame);
        setpoint_velocity_.header = desired.header;
        if (std::isfinite(vx) && std::isfinite(vy)) {
          setpoint_velocity_.vector.x = desired.vector.x;
          setpoint_velocity_.vector.y = desired.vector.y;
        }
        if (std::isfinite(vz)) {
          setpoint_velocity_.vector.z = desired.vector.z;
        }
      }

      if (request_type == NAVIGATE || request_type == NAVIGATE_GLOBAL ||
        request_type == POSITION || request_type == VELOCITY || request_type == ATTITUDE ||
        request_type == YAW)
      {
        if (std::isfinite(yaw)) {
          yaw_type_ = YAW_ANGLE;
          QuaternionStamped desired;
          desired.header.frame_id = frame_id;
          desired.header.stamp = stamp;
          tf2::Quaternion q;
          q.setRPY(0.0, 0.0, yaw);
          desired.quaternion = tf2::toMsg(q);
          desired = tf_buffer_.transform(desired, reference_frame);
          setpoint_yaw_ = static_cast<float>(tf2::getYaw(desired.quaternion));
          yaw_frame_id_ = reference_frame;
        } else if (std::isinf(yaw) && yaw > 0) {
          yaw_type_ = TOWARDS;
        } else if (yaw_frame_id_.empty() || request_type == YAW) {
          yaw_type_ = YAW_ANGLE;
          PoseStamped local;
          {
            std::lock_guard<std::mutex> telemetry_lock(telemetry_mutex_);
            local = local_position_;
          }
          setpoint_yaw_ = static_cast<float>(tf2::getYaw(local.pose.orientation));
          yaw_frame_id_ = local.header.frame_id;
        }
      }
      if (std::isfinite(roll)) setpoint_roll_ = roll;
      if (std::isfinite(pitch)) setpoint_pitch_ = pitch;
      if (std::isfinite(yaw_rate)) {
        yaw_type_ = YAW_RATE_MODE;
        setpoint_rates_.z = yaw_rate;
      }
      if (std::isfinite(roll_rate)) setpoint_rates_.x = roll_rate;
      if (std::isfinite(pitch_rate)) setpoint_rates_.y = pitch_rate;
      if (std::isfinite(thrust)) setpoint_thrust_ = thrust;

      wait_armed_ = auto_arm;
      preoffboard_mode_.reset();
      if (auto_arm && state.mode != "OFFBOARD") {
        preoffboard_mode_ = state.mode;
      }
      publish(stamp);
      setpoint_timer_->reset();
      publish_state();

      if (request_type == NAVIGATE || request_type == NAVIGATE_GLOBAL || request_type == POSITION) {
        target_active_ = true;
        active_target_frame_id_ = frame_id;
        active_target_marker_id_ = marker_id_for_frame(frame_id);
        update_nav_target();
      } else if (setpoint_type_ == VELOCITY || setpoint_type_ == ATTITUDE || setpoint_type_ == RATES) {
        deactivate_target();
      }
      lock.unlock();

      if (auto_arm) {
        try {
          offboard_and_arm();
          std::lock_guard<std::recursive_mutex> final_lock(control_mutex_);
          check_offboard_transition();
          wait_armed_ = false;
          preoffboard_mode_.reset();
        } catch (const std::exception &) {
          reset_setpoint_state();
          throw;
        }
      }
      success = true;
    } catch (const std::exception & error) {
      response_message = error.what();
      RCLCPP_INFO(get_logger(), "%s", response_message.c_str());
    }
    busy_.store(false);
    return true;
  }

  template<typename ResponseT>
  void run_service(
    SetpointType type, float x, float y, float z, float vx, float vy, float vz,
    float roll, float pitch, float yaw, float roll_rate, float pitch_rate, float yaw_rate,
    double lat, double lon, float thrust, float speed, const std::string & frame_id, bool auto_arm,
    ResponseT & response)
  {
    serve(type, x, y, z, vx, vy, vz, roll, pitch, yaw, roll_rate, pitch_rate, yaw_rate,
      lat, lon, thrust, speed, frame_id, auto_arm, response.success, response.message);
  }

  void navigate(
    const clover_msgs::srv::Navigate::Request & request,
    clover_msgs::srv::Navigate::Response & response)
  {
    run_service(NAVIGATE, request.x, request.y, request.z, NAN, NAN, NAN, NAN, NAN,
      request.yaw, NAN, NAN, NAN, NAN, NAN, NAN, request.speed, request.frame_id,
      request.auto_arm, response);
  }

  void navigate_global(
    const clover_msgs::srv::NavigateGlobal::Request & request,
    clover_msgs::srv::NavigateGlobal::Response & response)
  {
    run_service(NAVIGATE_GLOBAL, NAN, NAN, request.z, NAN, NAN, NAN, NAN, NAN,
      request.yaw, NAN, NAN, NAN, request.lat, request.lon, NAN, request.speed,
      request.frame_id, request.auto_arm, response);
  }

  void set_altitude(
    const clover_msgs::srv::SetAltitude::Request & request,
    clover_msgs::srv::SetAltitude::Response & response)
  {
    run_service(ALTITUDE, NAN, NAN, request.z, NAN, NAN, NAN, NAN, NAN, NAN,
      NAN, NAN, NAN, NAN, NAN, NAN, NAN, request.frame_id, false, response);
  }

  void set_yaw(
    const clover_msgs::srv::SetYaw::Request & request,
    clover_msgs::srv::SetYaw::Response & response)
  {
    run_service(YAW, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, request.yaw,
      NAN, NAN, NAN, NAN, NAN, NAN, NAN, request.frame_id, false, response);
  }

  void set_yaw_rate(
    const clover_msgs::srv::SetYawRate::Request & request,
    clover_msgs::srv::SetYawRate::Response & response)
  {
    run_service(YAW_RATE, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN,
      NAN, NAN, request.yaw_rate, NAN, NAN, NAN, NAN, "", false, response);
  }

  void set_position(
    const clover_msgs::srv::SetPosition::Request & request,
    clover_msgs::srv::SetPosition::Response & response)
  {
    run_service(POSITION, request.x, request.y, request.z, NAN, NAN, NAN, NAN,
      NAN, request.yaw, NAN, NAN, NAN, NAN, NAN, NAN, NAN, request.frame_id,
      request.auto_arm, response);
  }

  void set_velocity(
    const clover_msgs::srv::SetVelocity::Request & request,
    clover_msgs::srv::SetVelocity::Response & response)
  {
    run_service(VELOCITY, NAN, NAN, NAN, request.vx, request.vy, request.vz,
      NAN, NAN, request.yaw, NAN, NAN, NAN, NAN, NAN, NAN, NAN,
      request.frame_id, request.auto_arm, response);
  }

  void set_attitude(
    const clover_msgs::srv::SetAttitude::Request & request,
    clover_msgs::srv::SetAttitude::Response & response)
  {
    run_service(ATTITUDE, NAN, NAN, NAN, NAN, NAN, NAN, request.roll, request.pitch,
      request.yaw, NAN, NAN, NAN, NAN, NAN, request.thrust, NAN, request.frame_id,
      request.auto_arm, response);
  }

  void set_rates(
    const clover_msgs::srv::SetRates::Request & request,
    clover_msgs::srv::SetRates::Response & response)
  {
    run_service(RATES, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN,
      request.roll_rate, request.pitch_rate, request.yaw_rate, NAN, NAN,
      request.thrust, NAN, "", request.auto_arm, response);
  }

  void reset_setpoint_state()
  {
    std::lock_guard<std::recursive_mutex> lock(control_mutex_);
    setpoint_timer_->cancel();
    setpoint_stream_started_.reset();
    setpoint_type_ = NONE;
    nav_from_sp_flag_ = false;
    wait_armed_ = false;
    preoffboard_mode_.reset();
    setpoint_position_.header.frame_id.clear();
    setpoint_altitude_.header.frame_id.clear();
    setpoint_pose_local_.header.frame_id.clear();
    setpoint_velocity_local_.header.frame_id.clear();
    yaw_frame_id_.clear();
    yaw_local_valid_ = false;
    deactivate_target();
    publish_state();
  }

  void land(
    const std_srvs::srv::Trigger::Request &, std_srvs::srv::Trigger::Response & response)
  {
    try {
      if (busy_.exchange(true)) {
        throw std::runtime_error("Busy");
      }
      {
        std::lock_guard<std::recursive_mutex> lock(control_mutex_);
        deactivate_target();
      }
      check_state();
      const auto state = state_snapshot();
      if (land_only_in_offboard_ && state.mode != "OFFBOARD") {
        throw std::runtime_error("Copter is not in OFFBOARD mode");
      }
      auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
      request->custom_mode = "AUTO.LAND";
      auto future = send_and_wait<rclcpp::Client<mavros_msgs::srv::SetMode>,
        mavros_msgs::srv::SetMode::Request>(request, set_mode_client_, topic("set_mode"));
      if (!future.get()->mode_sent) {
        throw std::runtime_error("Can't send set_mode request");
      }
      const auto start = now();
      wait_for_state([](const auto & value) {return value.mode == "AUTO.LAND";}, start,
        land_timeout_, "Land request timed out");
      reset_setpoint_state();
      response.success = true;
    } catch (const std::exception & error) {
      response.message = error.what();
      RCLCPP_INFO(get_logger(), "%s", error.what());
    }
    busy_.store(false);
  }

  void release(
    const std_srvs::srv::Trigger::Request &, std_srvs::srv::Trigger::Response & response)
  {
    reset_setpoint_state();
    response.success = true;
  }

  std::string mavros_ns_, local_frame_, fcu_frame_, target_frame_, setpoint_frame_;
  std::string body_frame_, terrain_frame_, terrain_frame_mode_, range_topic_;
  std::map<std::string, std::string> reference_frames_;
  double state_timeout_sec_, local_position_timeout_sec_, velocity_timeout_sec_;
  double global_position_timeout_sec_, battery_timeout_sec_, manual_control_timeout_sec_;
  double transform_timeout_sec_, telemetry_transform_timeout_sec_, offboard_timeout_sec_;
  double land_timeout_sec_, arming_timeout_sec_, setpoint_rate_;
  rclcpp::Duration state_timeout_{0, 0}, local_position_timeout_{0, 0}, velocity_timeout_{0, 0};
  rclcpp::Duration global_position_timeout_{0, 0}, battery_timeout_{0, 0};
  rclcpp::Duration manual_control_timeout_{0, 0}, transform_timeout_{0, 0};
  rclcpp::Duration telemetry_transform_timeout_{0, 0}, offboard_timeout_{0, 0};
  rclcpp::Duration land_timeout_{0, 0}, arming_timeout_{0, 0};
  float default_speed_;
  bool auto_release_, land_only_in_offboard_, nav_from_sp_, check_kill_switch_;
  std::atomic<bool> busy_{false};
  mutable std::mutex telemetry_mutex_;
  std::recursive_mutex control_mutex_;
  mavros_msgs::msg::State state_;
  std::optional<SteadyClock::time_point> state_received_, local_position_received_;
  mavros_msgs::msg::StatusText status_text_;
  mavros_msgs::msg::ManualControl manual_control_;
  PoseStamped local_position_, nav_start_;
  geometry_msgs::msg::TwistStamped velocity_;
  sensor_msgs::msg::NavSatFix global_position_;
  sensor_msgs::msg::BatteryState battery_;
  tf2_ros::Buffer tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> transform_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> transform_broadcaster_;
  TransformStamped body_tf_, target_tf_, setpoint_tf_;
  PointStamped setpoint_position_, setpoint_altitude_;
  Vector3Stamped setpoint_velocity_, setpoint_velocity_local_;
  PoseStamped position_msg_, setpoint_pose_local_;
  PositionTarget position_raw_msg_;
  std::string yaw_frame_id_;
  float setpoint_yaw_{0.0F}, setpoint_roll_{0.0F}, setpoint_pitch_{0.0F};
  geometry_msgs::msg::Vector3 setpoint_rates_;
  float setpoint_thrust_{0.0F}, nav_speed_{0.0F};
  double setpoint_lat_{NAN}, setpoint_lon_{NAN};
  float yaw_local_{0.0F};
  bool yaw_local_valid_{false};
  std::optional<SteadyClock::time_point> setpoint_stream_started_;
  bool wait_armed_{false};
  std::optional<std::string> preoffboard_mode_;
  bool nav_from_sp_flag_{false};
  bool target_active_{false};
  std::string active_target_frame_id_;
  int32_t active_target_marker_id_{-1};
  SetpointType setpoint_type_{NONE};
  YawType yaw_type_{YAW_ANGLE};
  rclcpp::CallbackGroup::SharedPtr service_group_, timer_group_, telemetry_group_, range_group_, tf_group_;
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming_client_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client_;
  rclcpp::Publisher<PoseStamped>::SharedPtr position_pub_, attitude_pub_;
  rclcpp::Publisher<PositionTarget>::SharedPtr position_raw_pub_;
  rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr attitude_raw_pub_;
  rclcpp::Publisher<mavros_msgs::msg::Thrust>::SharedPtr thrust_pub_;
  rclcpp::Publisher<clover_msgs::msg::State>::SharedPtr state_pub_;
  rclcpp::Publisher<clover_msgs::msg::NavTarget>::SharedPtr target_pub_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr global_position_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<mavros_msgs::msg::StatusText>::SharedPtr status_text_sub_;
  rclcpp::Subscription<mavros_msgs::msg::ManualControl>::SharedPtr manual_control_sub_;
  rclcpp::Subscription<PoseStamped>::SharedPtr local_position_sub_;
  rclcpp::Subscription<mavros_msgs::msg::Altitude>::SharedPtr altitude_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_sub_;
  rclcpp::Service<clover_msgs::srv::GetTelemetry>::SharedPtr get_telemetry_service_;
  rclcpp::Service<clover_msgs::srv::Navigate>::SharedPtr navigate_service_;
  rclcpp::Service<clover_msgs::srv::NavigateGlobal>::SharedPtr navigate_global_service_;
  rclcpp::Service<clover_msgs::srv::SetAltitude>::SharedPtr set_altitude_service_;
  rclcpp::Service<clover_msgs::srv::SetYaw>::SharedPtr set_yaw_service_;
  rclcpp::Service<clover_msgs::srv::SetYawRate>::SharedPtr set_yaw_rate_service_;
  rclcpp::Service<clover_msgs::srv::SetPosition>::SharedPtr set_position_service_;
  rclcpp::Service<clover_msgs::srv::SetVelocity>::SharedPtr set_velocity_service_;
  rclcpp::Service<clover_msgs::srv::SetAttitude>::SharedPtr set_attitude_service_;
  rclcpp::Service<clover_msgs::srv::SetRates>::SharedPtr set_rates_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr land_service_, release_service_;
  rclcpp::TimerBase::SharedPtr setpoint_timer_;
};

}  // namespace clover_core

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<clover_core::SimpleOffboardNode>(rclcpp::NodeOptions());
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
