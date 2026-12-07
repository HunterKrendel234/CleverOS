#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_srvs/srv/trigger.hpp>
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
    const auto force_init = declare_parameter<bool>(
      "force_init", declare_parameter<bool>("publish_zero", false));
    force_init_timeout_ = rclcpp::Duration::from_seconds(
      declare_parameter<double>("force_init_timeout", 5.0));
    force_init_duration_ = rclcpp::Duration::from_seconds(
      declare_parameter<double>("force_init_duration", 5.0));

    const auto qos = rclcpp::SensorDataQoS();
    const auto output_topic = declare_parameter<std::string>(
      "output_topic", "/vpe_publisher/vpe");
    publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(output_topic, rclcpp::QoS(1).reliable());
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
        response->success = true;
        response->message = "VPE offset will be recalculated on the next pose";
      });

    if (force_init) {
      local_position_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/mavros/local_position/pose", qos,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(mutex_);
          local_pose_ = *message;
          local_pose_received_ = now();
        });
      zero_timer_ = create_wall_timer(100ms, [this]() { publish_zero_if_needed(); });
    }
    RCLCPP_INFO(get_logger(), "VPE publisher ready (source frame: '%s')", frame_id_.c_str());
  }

private:
  void publish_pose(
    const std_msgs::msg::Header & header, const geometry_msgs::msg::Pose & input_pose)
  {
    geometry_msgs::msg::PoseStamped output;
    output.header = header;
    try {
      if (!frame_id_.empty()) {
        const rclcpp::Time stamp(header.stamp, get_clock()->get_clock_type());
        const rclcpp::Time latest(0, 0, get_clock()->get_clock_type());
        const auto transform = tf_buffer_.lookupTransform(
          frame_id_, child_frame_id_,
          tf_buffer_.canTransform(frame_id_, child_frame_id_, stamp) ? stamp : latest);
        output.pose.position.x = transform.transform.translation.x;
        output.pose.position.y = transform.transform.translation.y;
        output.pose.position.z = transform.transform.translation.z;
        output.pose.orientation = transform.transform.rotation;
      } else {
        output.pose = input_pose;
      }

      std::lock_guard<std::mutex> lock(mutex_);
      if (!offset_frame_id_.empty()) {
        const auto stamp = rclcpp::Time(header.stamp, get_clock()->get_clock_type());
        if (reset_offset_ || !offset_initialized_ ||
          (stamp - last_vpe_stamp_) > offset_timeout_)
        {
          if (!frame_id_.empty()) {
            offset_ = tf_buffer_.lookupTransform(
              local_frame_id_, frame_id_, tf2::TimePointZero);
            tf2::Quaternion yaw_only;
            yaw_only.setRPY(0.0, 0.0, tf2::getYaw(offset_.transform.rotation));
            offset_.transform.rotation = tf2::toMsg(yaw_only);
          } else {
            auto local = tf_buffer_.lookupTransform(
              local_frame_id_, child_frame_id_, stamp, 20ms);
            tf2::Quaternion local_q;
            tf2::fromMsg(local.transform.rotation, local_q);
            tf2::Quaternion yaw_only;
            yaw_only.setRPY(0.0, 0.0, tf2::getYaw(local_q));
            local.transform.rotation = tf2::toMsg(yaw_only);
            tf2::Transform vpe_transform, local_transform;
            tf2::fromMsg(output.pose, vpe_transform);
            tf2::fromMsg(local.transform, local_transform);
            const auto offset_transform = vpe_transform.inverseTimes(local_transform);
            offset_.header.frame_id = local_frame_id_;
            offset_.transform = tf2::toMsg(offset_transform);
          }
          offset_.header.frame_id = local_frame_id_;
          offset_.header.stamp = header.stamp;
          offset_.child_frame_id = offset_frame_id_;
          static_transform_broadcaster_->sendTransform(offset_);
          offset_initialized_ = true;
          reset_offset_ = false;
          RCLCPP_INFO(get_logger(), "VPE offset reset");
        }
        tf2::doTransform(output, output, offset_);
      } else {
        output.header.frame_id = local_frame_id_;
      }
      output.header.frame_id = local_frame_id_;
      output.header.stamp = header.stamp;
      publisher_->publish(output);
      last_vpe_stamp_ = rclcpp::Time(header.stamp, get_clock()->get_clock_type());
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
    publisher_->publish(zero);
  }

  std::string frame_id_, offset_frame_id_, local_frame_id_, child_frame_id_;
  rclcpp::Duration offset_timeout_{0, 0};
  rclcpp::Duration force_init_timeout_{0, 0};
  rclcpp::Duration force_init_duration_{0, 0};
  bool reset_offset_{true};
  bool offset_initialized_{false};
  bool have_vpe_{false};
  rclcpp::Time last_vpe_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time force_init_started_{0, 0, RCL_ROS_TIME};
  rclcpp::Time local_pose_received_{0, 0, RCL_ROS_TIME};
  geometry_msgs::msg::TransformStamped offset_;
  geometry_msgs::msg::PoseStamped local_pose_;
  std::mutex mutex_;
  tf2_ros::Buffer tf_buffer_;
  rclcpp::CallbackGroup::SharedPtr tf_callback_group_;
  std::shared_ptr<tf2_ros::TransformListener> transform_listener_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_transform_broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_, local_position_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_cov_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  rclcpp::TimerBase::SharedPtr zero_timer_;
};

}  // namespace clover_core

RCLCPP_COMPONENTS_REGISTER_NODE(clover_core::VpePublisherNode)
