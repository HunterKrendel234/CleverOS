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
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>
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
    force_init_timeout_ = rclcpp::Duration::from_seconds(
      declare_parameter<double>("force_init_timeout", 5.0));
    force_init_duration_ = rclcpp::Duration::from_seconds(
      declare_parameter<double>("force_init_duration", 5.0));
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

    if (force_init_ || !offset_frame_id_.empty()) {
      local_position_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/mavros/local_position/pose", qos,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(mutex_);
          local_pose_ = *message;
          local_pose_received_ = now();
        });
    }
    if (force_init_) {
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/mavros/imu/data", qos,
        [this](sensor_msgs::msg::Imu::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(mutex_);
          imu_ = std::move(message);
        });
      zero_timer_ = create_wall_timer(100ms, [this]() { publish_zero_if_needed(); });
    }
    RCLCPP_INFO(get_logger(), "VPE publisher ready (source frame: '%s')", frame_id_.c_str());
  }

private:
  struct OffsetCandidate
  {
    tf2::Vector3 position;
    tf2::Quaternion heading;
    bool has_local_pose;
    bool bootstrap;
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
        if (std::abs((stamp - local_stamp).seconds()) <= 0.1 &&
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
    if (local_pose_.header.frame_id == local_frame_id_) {
      const auto & position = local_pose_.pose.position;
      tf2::Quaternion rotation;
      tf2::fromMsg(local_pose_.pose.orientation, rotation);
      return usable(local_pose_.header.stamp,
        tf2::Transform(rotation, tf2::Vector3(position.x, position.y, position.z)));
    }
    return std::nullopt;
  }

  std::optional<tf2::Transform> bootstrap_pose(const rclcpp::Time & stamp) const
  {
    if (!force_init_ || !imu_ || imu_->header.frame_id != child_frame_id_ ||
      imu_->orientation_covariance[0] < 0.0 ||
      std::abs((stamp - rclcpp::Time(imu_->header.stamp, stamp.get_clock_type())).seconds()) > 0.1)
    {
      return std::nullopt;
    }
    tf2::Quaternion rotation;
    tf2::fromMsg(imu_->orientation, rotation);
    if (!normalize_rotation(rotation)) {
      return std::nullopt;
    }
    // The local origin is zero until the FCU publishes a position. Its attitude
    // is already available, so real vision can seed the estimator at that origin.
    return tf2::Transform(rotation, tf2::Vector3(0.0, 0.0, 0.0));
  }

  void publish_pose(
    const std_msgs::msg::Header & header, const geometry_msgs::msg::Pose & input_pose)
  {
    const rclcpp::Time stamp(header.stamp, get_clock()->get_clock_type());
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

      std::lock_guard<std::mutex> lock(mutex_);
      const auto raw_position = vpe_transform.getOrigin();
      const auto age = (now() - stamp).seconds();
      auto raw_rotation = vpe_transform.getRotation();
      const char * rejection = nullptr;
      if (age < -0.05 || age > 0.3) {
        rejection = "timestamp outside acceptance window";
      } else if (stamp <= last_seen_stamp_) {
        rejection = "timestamp is duplicate or out of order";
      } else if (!std::isfinite(raw_position.length2())) {
        rejection = "position is non-finite";
      } else if (std::abs(raw_position.z()) > 15.0) {
        rejection = "position Z exceeds 15 m";
      } else if (!normalize_rotation(raw_rotation)) {
        rejection = "rotation is invalid";
      }
      if (rejection) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "Skipping VPE pose: %s (age %.3f s)", rejection, age);
        return;
      }
      if ((stamp - last_seen_stamp_).seconds() > 0.3) {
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
      if ((position_jump || attitude_jump) && !reset) {
        const auto local = fresh_local_pose(stamp);
        const tf2::Transform corrected = offset_ * vpe_transform;
        if (!local || corrected.getOrigin().distance2(local->getOrigin()) > 0.5625 ||
          corrected.getRotation().angleShortestPath(local->getRotation()) > max_attitude_jump)
        {
          return;
        }
      }
      if (reset) {
        auto local = fresh_local_pose(stamp);
        const bool bootstrap = !local && !offset_initialized_;
        if (bootstrap) {
          local = bootstrap_pose(stamp);
        }
        if (!local && !offset_initialized_) {
          candidate_.reset();
          return;
        }
        tf2::Quaternion heading = raw_rotation;
        if (local) {
          constexpr double kPi = 3.14159265358979323846;
          const tf2::Quaternion delta = local->getRotation() * raw_rotation.inverse();
          const bool ceiling_flipped = tf2::Matrix3x3(delta).getColumn(2).z() < 0.0;
          tf2::Quaternion flip;
          flip.setRPY(kPi, 0.0, 0.0);
          const tf2::Quaternion unflipped = ceiling_flipped ? (delta * flip.inverse()) : delta;
          heading.setRPY(0.0, 0.0, tf2::getYaw(unflipped));
          if (ceiling_flipped) {
            heading = heading * flip;
          }
          heading.normalize();
          if (offset_initialized_ && !reset_offset_ &&
            heading.angleShortestPath(offset_.getRotation()) > max_attitude_jump)
          {
            candidate_.reset();
            return;
          }
        } else if (attitude_jump) {
          candidate_.reset();
          return;
        }
        // Compare map headings with a local pose, or allow normal vehicle rotation without one.
        const double max_candidate_angle = local ? 0.087266463 : 0.261799388;
        if (!candidate_ || candidate_->has_local_pose != local.has_value() ||
          candidate_->bootstrap != bootstrap ||
          raw_position.distance2(candidate_->position) > 0.25 ||
          heading.angleShortestPath(candidate_->heading) > max_candidate_angle)
        {
          candidate_ = OffsetCandidate{raw_position, heading, local.has_value(), bootstrap};
          return;
        }
        if (local) {
          offset_ = tf2::Transform(
            heading, local->getOrigin() - tf2::quatRotate(heading, raw_position));
          geometry_msgs::msg::TransformStamped offset_tf;
          offset_tf.header.frame_id = local_frame_id_;
          offset_tf.header.stamp = header.stamp;
          offset_tf.child_frame_id = offset_frame_id_;
          offset_tf.transform = tf2::toMsg(offset_);
          static_transform_broadcaster_->sendTransform(offset_tf);
          offset_initialized_ = true;
          reset_offset_ = false;
          RCLCPP_INFO(get_logger(), "VPE offset reset");
        } else if (reset_offset_) {
          reset_offset_ = false;
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Fresh local pose unavailable for VPE offset reset; keeping existing offset");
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
    if (have_vpe_) {
      return;
    }
    if (local_pose_received_.nanoseconds() != 0 &&
      (current - local_pose_received_) <= force_init_timeout_)
    {
      if (force_init_started_.nanoseconds() == 0) {
        force_init_started_ = current;
        RCLCPP_INFO(get_logger(), "got local position; publishing force-init zero pose");
      }
      if ((current - force_init_started_) >= force_init_duration_) {
        return;
      }
    } else {
      force_init_started_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    }
    geometry_msgs::msg::PoseStamped zero;
    zero.header.frame_id = local_frame_id_;
    zero.header.stamp = current;
    zero.pose.orientation.w = 1.0;
    publish_estimate(zero);
  }

  std::string frame_id_, offset_frame_id_, local_frame_id_, child_frame_id_;
  rclcpp::Duration offset_timeout_{0, 0};
  rclcpp::Duration force_init_timeout_{0, 0};
  rclcpp::Duration force_init_duration_{0, 0};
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
  rclcpp::Time force_init_started_{0, 0, RCL_ROS_TIME};
  rclcpp::Time local_pose_received_{0, 0, RCL_ROS_TIME};
  tf2::Transform offset_{tf2::Transform::getIdentity()};
  geometry_msgs::msg::PoseStamped local_pose_;
  sensor_msgs::msg::Imu::ConstSharedPtr imu_;
  std::mutex mutex_;
  tf2_ros::Buffer tf_buffer_;
  rclcpp::CallbackGroup::SharedPtr tf_callback_group_;
  std::shared_ptr<tf2_ros::TransformListener> transform_listener_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_transform_broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr covariance_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_, local_position_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_cov_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  rclcpp::TimerBase::SharedPtr zero_timer_;
};

}  // namespace clover_core

RCLCPP_COMPONENTS_REGISTER_NODE(clover_core::VpePublisherNode)
