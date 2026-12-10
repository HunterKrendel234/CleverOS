#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/qos.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

using namespace std::chrono_literals;

namespace clover_core
{

class VpePublisherNode final : public rclcpp::Node
{
public:
  explicit VpePublisherNode(const rclcpp::NodeOptions & options)
  : Node("vpe_publisher", options), tf_buffer_(get_clock())
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "");
    offset_frame_id_ = declare_parameter<std::string>("offset_frame_id", "");
    local_frame_id_ = declare_parameter<std::string>("local_frame", "map");
    child_frame_id_ = declare_parameter<std::string>("child_frame", "base_link");
    offset_timeout_ = rclcpp::Duration::from_seconds(
      declare_parameter<double>("offset_timeout", 3.0));
    force_init_ = declare_parameter<bool>(
      "force_init", declare_parameter<bool>("publish_zero", false));
    const auto timeout = declare_parameter<double>("force_init_timeout", 5.0);
    const auto duration = declare_parameter<double>("force_init_duration", 5.0);
    const auto state_timeout = declare_parameter<double>("force_init_state_timeout", 3.0);
    if (!std::isfinite(timeout) || !std::isfinite(duration) || !std::isfinite(state_timeout) ||
      timeout <= 0.0 || duration <= 0.0 || state_timeout <= 0.0)
    {
      throw std::invalid_argument("Force-init timeouts must be finite and positive");
    }
    force_init_window_ = std::chrono::duration_cast<SteadyClock::duration>(
      std::chrono::duration<double>(std::min(timeout, duration)));
    force_init_state_timeout_ = rclcpp::Duration::from_seconds(state_timeout);
    max_jump_m_ = declare_parameter<double>("max_jump_m", 1.5);
    if (!std::isfinite(max_jump_m_) || max_jump_m_ < 0.0) {
      throw std::invalid_argument("max_jump_m must be finite and nonnegative");
    }

    const auto xy_variance = declare_parameter<double>("xy_variance", 0.005);
    const auto z_variance = declare_parameter<double>("z_variance", 0.01);
    const auto rpy_variance = declare_parameter<double>("rpy_variance", 0.01);
    const auto yaw_variance = declare_parameter<double>("yaw_variance", 0.01);
    const std::array diagonal{xy_variance, xy_variance, z_variance,
      rpy_variance, rpy_variance, yaw_variance};
    if (!std::all_of(diagonal.begin(), diagonal.end(), [](double value) {
        return std::isfinite(value) && value >= 0.0;
      }))
    {
      throw std::invalid_argument("Pose variances must be finite and nonnegative");
    }
    for (size_t i = 0; i < diagonal.size(); ++i) {
      covariance_[i * 7] = diagonal[i];
    }

    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    const auto output_topic = declare_parameter<std::string>(
      "output_topic", "/vpe_publisher/vpe");
    const auto output_cov_topic = declare_parameter<std::string>(
      "output_cov_topic", "/vpe_publisher/vpe_cov");
    const auto output_qos = rclcpp::QoS(1).reliable();
    if (declare_parameter<bool>("publish_pose_cov", false)) {
      covariance_publisher_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        output_cov_topic, output_qos);
    } else {
      publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(output_topic, output_qos);
    }
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/vpe_publisher/pose", qos,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
        publish_pose(message->header, message->pose);
      });
    pose_cov_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/vpe_publisher/pose_cov", qos,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) {
        publish_pose(message->header, message->pose.pose);
      });
    tf_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions tf_subscription_options;
    tf_subscription_options.callback_group = tf_callback_group_;
    transform_listener_ = std::make_shared<tf2_ros::TransformListener>(
      tf_buffer_, this, false, tf2_ros::DynamicListenerQoS(), tf2_ros::StaticListenerQoS(),
      tf_subscription_options, tf_subscription_options);
    tf_buffer_.setUsingDedicatedThread(true);
    static_transform_broadcaster_ =
      std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    reset_service_ = create_service<std_srvs::srv::Trigger>(
      "/vpe_publisher/reset",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(mutex_);
        reset_offset_ = true;
        candidate_.reset();
        response->success = true;
        response->message = "VPE offset will be recalculated on the next pose";
      });

    if (!offset_frame_id_.empty()) {
      local_position_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/mavros/local_position/pose", qos,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
          const rclcpp::Time stamp(message->header.stamp, get_clock()->get_clock_type());
          const auto age = (now() - stamp).seconds();
          const auto & p = message->pose.position;
          tf2::Quaternion rotation;
          tf2::fromMsg(message->pose.orientation, rotation);
          if (message->header.frame_id != local_frame_id_ || stamp.nanoseconds() == 0 ||
            age < -0.05 || age > max_pose_age_sec ||
            !std::isfinite(tf2::Vector3(p.x, p.y, p.z).length2()) || !normalize_rotation(rotation))
          {
            return;
          }
          std::lock_guard<std::mutex> lock(mutex_);
          if (stamp > local_pose_stamp_) {
            local_pose_ = tf2::Transform(rotation, tf2::Vector3(p.x, p.y, p.z));
            local_pose_stamp_ = stamp;
          }
        });
    }
    if (force_init_) {
      state_sub_ = create_subscription<mavros_msgs::msg::State>(
        "/mavros/state", rclcpp::SensorDataQoS(),
        [this](mavros_msgs::msg::State::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(mutex_);
          fcu_state_ = *message;
          if (message->armed) {
            zero_timer_->cancel();
          }
        });
      zero_timer_ = create_wall_timer(100ms, [this]() { publish_zero_if_needed(); });
    }
    RCLCPP_INFO(get_logger(), "VPE publisher ready (source frame: '%s')", frame_id_.c_str());
  }

private:
  using SteadyClock = std::chrono::steady_clock;
  static constexpr double max_pose_age_sec = 0.3;

  struct OffsetCandidate
  {
    tf2::Vector3 position;
    tf2::Quaternion rotation;
    bool align_offset;
  };

  static bool normalize_rotation(tf2::Quaternion & rotation)
  {
    const auto length_squared = rotation.length2();
    if (!std::isfinite(length_squared) || length_squared <= 0.0) {
      return false;
    }
    rotation.normalize();
    return true;
  }

  void publish_estimate(const geometry_msgs::msg::PoseStamped & pose)
  {
    if (covariance_publisher_) {
      geometry_msgs::msg::PoseWithCovarianceStamped output;
      output.header = pose.header;
      output.pose.pose = pose.pose;
      output.pose.covariance = covariance_;
      covariance_publisher_->publish(output);
    } else {
      publisher_->publish(pose);
    }
  }

  std::optional<tf2::Transform> fresh_local_pose(const rclcpp::Time & stamp)
  {
    const auto usable = [&](const builtin_interfaces::msg::Time & sample_stamp,
        tf2::Transform transform) -> std::optional<tf2::Transform> {
        const rclcpp::Time local_stamp(sample_stamp, stamp.get_clock_type());
        auto rotation = transform.getRotation();
        if (local_stamp.nanoseconds() != 0 && std::abs((stamp - local_stamp).seconds()) <= 0.1 &&
          normalize_rotation(rotation) && std::isfinite(transform.getOrigin().length2()))
        {
          transform.setRotation(rotation);
          return transform;
        }
        return std::nullopt;
      };
    try {
      const auto local = tf_buffer_.canTransform(local_frame_id_, child_frame_id_, stamp) ?
        tf_buffer_.lookupTransform(local_frame_id_, child_frame_id_, stamp) :
        tf_buffer_.lookupTransform(local_frame_id_, child_frame_id_, tf2::TimePointZero);
      tf2::Transform transform;
      tf2::fromMsg(local.transform, transform);
      if (const auto pose = usable(local.header.stamp, transform)) {
        return pose;
      }
    } catch (const tf2::TransformException & error) {
      RCLCPP_DEBUG(get_logger(), "Local pose unavailable for VPE offset: %s", error.what());
    }
    if (local_pose_ && std::abs((stamp - local_pose_stamp_).seconds()) <= 0.1) {
      return local_pose_;
    }
    return std::nullopt;
  }

  bool accept_timestamp(const rclcpp::Time & stamp)
  {
    const auto age = (now() - stamp).seconds();
    if (stamp.nanoseconds() == 0 || age < -0.05 || age > max_pose_age_sec) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Skipping VPE pose: timestamp outside acceptance window (age %.3f s)", age);
      return false;
    }
    // Only real measurements participate in pose ordering. A camera frame can
    // predate the last synthetic zero while still being a fresh observation.
    return stamp > last_seen_stamp_;
  }

  void publish_pose(
    const std_msgs::msg::Header & header, const geometry_msgs::msg::Pose & input_pose)
  {
    const rclcpp::Time stamp(header.stamp, get_clock()->get_clock_type());
    std::lock_guard<std::mutex> lock(mutex_);
    if (!accept_timestamp(stamp)) {
      return;
    }
    try {
      tf2::Transform vpe_transform;
      if (frame_id_.empty() || (!header.frame_id.empty() && header.frame_id != frame_id_)) {
        tf2::Quaternion rotation;
        tf2::fromMsg(input_pose.orientation, rotation);
        if (!normalize_rotation(rotation)) {
          return;
        }
        vpe_transform = tf2::Transform(rotation, tf2::Vector3(
            input_pose.position.x, input_pose.position.y, input_pose.position.z));
        if (!frame_id_.empty()) {
          // Use the board pose from this image even if its dynamic TF has not arrived yet.
          const auto camera_tf = tf_buffer_.lookupTransform(
            child_frame_id_, header.frame_id, tf2::TimePointZero);
          tf2::Transform base_to_camera;
          tf2::fromMsg(camera_tf.transform, base_to_camera);
          vpe_transform = (base_to_camera * vpe_transform).inverse();
        }
      } else {
        const auto transform = tf_buffer_.lookupTransform(frame_id_, child_frame_id_, stamp, 20ms);
        tf2::fromMsg(transform.transform, vpe_transform);
      }

      if (!accept_timestamp(stamp)) {
        return;
      }
      const auto raw_position = vpe_transform.getOrigin();
      auto raw_rotation = vpe_transform.getRotation();
      const char * rejection = nullptr;
      if (!std::isfinite(raw_position.length2())) {
        rejection = "position is non-finite";
      } else if (std::abs(raw_position.z()) > 15.0) {
        rejection = "position Z exceeds 15 m";
      } else if (!normalize_rotation(raw_rotation)) {
        rejection = "rotation is invalid";
      }
      if (rejection) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "Skipping VPE pose: %s", rejection);
        return;
      }
      vpe_transform.setRotation(raw_rotation);
      if ((stamp - last_seen_stamp_).seconds() > max_pose_age_sec) {
        candidate_.reset();
      }
      last_seen_stamp_ = stamp;
      const bool expired = have_vpe_ && stamp - last_vpe_stamp_ > offset_timeout_;
      const bool position_jump = have_vpe_ && max_jump_m_ > 0.0 &&
        raw_position.distance2(last_raw_position_) > max_jump_m_ * max_jump_m_;
      constexpr double max_attitude_jump = 1.047197551;  // 60 degrees
      const bool attitude_jump = have_vpe_ &&
        raw_rotation.angleShortestPath(last_raw_rotation_) > max_attitude_jump;
      const bool reset = !offset_frame_id_.empty() &&
        (reset_offset_ || !offset_initialized_ || expired);
      const auto local = reset || position_jump || attitude_jump ? fresh_local_pose(stamp) :
        std::nullopt;
      const bool align_offset = reset && local.has_value();
      if (reset && !offset_initialized_ && !align_offset) {
        // Force-init supplies the FCU's startup samples. Only a measured local
        // position may anchor the map, including its vertical origin.
        candidate_.reset();
        return;
      }
      if ((position_jump || attitude_jump) && !align_offset) {
        const tf2::Transform corrected = offset_ * vpe_transform;
        if (!local || corrected.getOrigin().distance2(local->getOrigin()) > 0.5625 ||
          corrected.getRotation().angleShortestPath(local->getRotation()) > max_attitude_jump)
        {
          candidate_.reset();
          return;
        }
      }
      if (align_offset || (expired && !offset_frame_id_.empty())) {
        tf2::Transform candidate_offset = offset_;
        tf2::Quaternion candidate_rotation = raw_rotation;
        if (align_offset) {
          // Reconstruct the same local <- detected-map transform as the v0.25 TF lookup.
          candidate_offset = *local * vpe_transform.inverse();
          candidate_rotation = candidate_offset.getRotation();
          if (offset_initialized_ && !reset_offset_ &&
            candidate_rotation.angleShortestPath(offset_.getRotation()) > max_attitude_jump)
          {
            candidate_.reset();
            return;
          }
        }
        // Confirm tracking before applying a startup, reset, or expired offset.
        const double max_candidate_angle = align_offset ? 0.087266463 : 0.261799388;
        if (!candidate_ || candidate_->align_offset != align_offset ||
          raw_position.distance2(candidate_->position) > 0.25 ||
          candidate_rotation.angleShortestPath(candidate_->rotation) > max_candidate_angle)
        {
          candidate_ = OffsetCandidate{raw_position, candidate_rotation, align_offset};
          return;
        }
        if (align_offset) {
          offset_ = candidate_offset;
          geometry_msgs::msg::TransformStamped offset_tf;
          offset_tf.header.frame_id = local_frame_id_;
          offset_tf.header.stamp = header.stamp;
          offset_tf.child_frame_id = offset_frame_id_;
          offset_tf.transform = tf2::toMsg(offset_);
          static_transform_broadcaster_->sendTransform(offset_tf);
          offset_initialized_ = true;
          reset_offset_ = false;
          RCLCPP_INFO(get_logger(), "VPE offset reset");
        }
      }
      candidate_.reset();
      if (!offset_frame_id_.empty()) {
        vpe_transform = offset_ * vpe_transform;
      }
      auto orientation = vpe_transform.getRotation();
      if (!normalize_rotation(orientation) || !std::isfinite(vpe_transform.getOrigin().length2())) {
        return;
      }
      geometry_msgs::msg::PoseStamped output;
      output.header.frame_id = local_frame_id_;
      output.header.stamp = header.stamp;
      output.pose.position.x = vpe_transform.getOrigin().x();
      output.pose.position.y = vpe_transform.getOrigin().y();
      output.pose.position.z = vpe_transform.getOrigin().z();
      output.pose.orientation = tf2::toMsg(orientation);
      if (zero_timer_) {
        zero_timer_->cancel();
      }
      publish_estimate(output);
      last_raw_position_ = raw_position;
      last_raw_rotation_ = raw_rotation;
      last_vpe_stamp_ = stamp;
      have_vpe_ = true;
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
    }
  }

  void publish_zero_if_needed()
  {
    const auto current = now();
    std::lock_guard<std::mutex> lock(mutex_);
    const auto tick = SteadyClock::now();
    if (have_vpe_ || fcu_state_.armed || (force_init_deadline_ && tick >= *force_init_deadline_)) {
      zero_timer_->cancel();
      return;
    }
    const rclcpp::Time stamp(fcu_state_.header.stamp, get_clock()->get_clock_type());
    if (!fcu_state_.connected || stamp.nanoseconds() == 0 || stamp > current ||
      current - stamp > force_init_state_timeout_)
    {
      return;
    }
    if (!force_init_deadline_) {
      force_init_deadline_ = tick + force_init_window_;
    }
    geometry_msgs::msg::PoseStamped zero;
    zero.header.frame_id = local_frame_id_;
    zero.header.stamp = current;
    zero.pose.orientation.w = 1.0;
    publish_estimate(zero);
  }

  std::string frame_id_, offset_frame_id_, local_frame_id_, child_frame_id_;
  rclcpp::Duration offset_timeout_{0, 0};
  SteadyClock::duration force_init_window_{};
  std::optional<SteadyClock::time_point> force_init_deadline_;
  rclcpp::Duration force_init_state_timeout_{0, 0};
  mavros_msgs::msg::State fcu_state_;
  bool reset_offset_{true};
  bool offset_initialized_{false};
  bool have_vpe_{false};
  bool force_init_{false};
  double max_jump_m_{1.5};
  std::array<double, 36> covariance_{};
  std::optional<OffsetCandidate> candidate_;
  rclcpp::Time last_seen_stamp_{0, 0, RCL_ROS_TIME};
  tf2::Vector3 last_raw_position_{0.0, 0.0, 0.0};
  tf2::Quaternion last_raw_rotation_{0.0, 0.0, 0.0, 1.0};
  rclcpp::Time last_vpe_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time local_pose_stamp_{0, 0, RCL_ROS_TIME};
  tf2::Transform offset_{tf2::Transform::getIdentity()};
  std::optional<tf2::Transform> local_pose_;
  std::mutex mutex_;
  tf2_ros::Buffer tf_buffer_;
  rclcpp::CallbackGroup::SharedPtr tf_callback_group_;
  std::shared_ptr<tf2_ros::TransformListener> transform_listener_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_transform_broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr covariance_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_, local_position_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_cov_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::TimerBase::SharedPtr zero_timer_;
};

}  // namespace clover_core

RCLCPP_COMPONENTS_REGISTER_NODE(clover_core::VpePublisherNode)
