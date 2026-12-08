#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <mavros_msgs/msg/optical_flow_rad.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/qos.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace clover_core
{

using SteadyClock = std::chrono::steady_clock;

class OpticalFlowNode final : public rclcpp::Node
{
public:
  explicit OpticalFlowNode(const rclcpp::NodeOptions & options)
  : Node("optical_flow", options), tf_buffer_(get_clock())
  {
    enabled_ = declare_parameter<bool>("enabled", true);
    roi_px_ = declare_parameter<int>("roi", 128);
    roi_rad_ = declare_parameter<double>("roi_rad", 0.0);
    calc_flow_gyro_ = declare_parameter<bool>("calc_flow_gyro", false);
    flow_gyro_default_ = declare_parameter<double>("flow_gyro_default", NAN);
    disable_on_vpe_ = declare_parameter<bool>("disable_on_vpe", false);
    local_frame_id_ = declare_parameter<std::string>("local_frame", "map");
    fcu_frame_id_ = declare_parameter<std::string>("fcu_frame", "base_link");
    image_topic_ = declare_parameter<std::string>("image_topic", "/main_camera/image_raw");
    camera_info_topic_ = declare_parameter<std::string>(
      "camera_info_topic", "/main_camera/camera_info");
    const auto flow_topic = declare_parameter<std::string>(
      "flow_topic", "/mavros/px4flow/raw/send");
    const auto qos = rclcpp::SensorDataQoS();
    flow_pub_ = create_publisher<mavros_msgs::msg::OpticalFlowRad>(flow_topic, rclcpp::QoS(1).reliable());
    velocity_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      "/optical_flow/angular_velocity", qos);
    shift_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
      "/optical_flow/shift", qos);
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>("/optical_flow/debug", qos);
    flow_.time_delta_distance_us = 0;
    flow_.distance = -1.0F;
    flow_.temperature = 0.0F;

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_, qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
        // CameraInfo is republished with each image. Rebuild only when calibration changes.
        if (camera_info_ && camera_info_->k == message->k && camera_info_->d == message->d &&
          camera_info_->width == message->width && camera_info_->height == message->height)
        {
          return;
        }
        camera_matrix_ = camera_matrix(*message);
        distortion_ = cv::Mat(message->d, true);
        camera_info_ = std::move(message);
        roi_initialized_ = false;
        previous_.release();
      });
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr message) { process_image(message); });
    if (disable_on_vpe_) {
      vpe_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/mavros/vision_pose/pose", qos,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
          receive_vpe(message->header, message->pose);
        });
      vpe_cov_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/mavros/vision_pose/pose_cov", qos,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) {
          receive_vpe(message->header, message->pose.pose);
        });
    }
    tf_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions tf_subscription_options;
    tf_subscription_options.callback_group = tf_callback_group_;
    transform_listener_ = std::make_shared<tf2_ros::TransformListener>(
      tf_buffer_, this, false, tf2_ros::DynamicListenerQoS(), tf2_ros::StaticListenerQoS(),
      tf_subscription_options, tf_subscription_options);
    tf_buffer_.setUsingDedicatedThread(true);
    set_parameters_callback_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & param : params) {
          if (param.get_name() == "enabled" && param.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
            enabled_ = param.as_bool();
          }
        }
        return result;
      });
    RCLCPP_INFO(get_logger(), "optical flow initialized");
  }

private:
  void receive_vpe(const std_msgs::msg::Header & header, const geometry_msgs::msg::Pose & pose)
  {
    const auto age = (now() - rclcpp::Time(header.stamp, get_clock()->get_clock_type())).seconds();
    if (age < -0.05 || age > 0.3) {
      return;
    }
    const auto & position = pose.position;
    const auto & orientation = pose.orientation;
    // Force-init messages contain a zero position and identity orientation.
    if (position.x == 0.0 && position.y == 0.0 && position.z == 0.0 &&
      orientation.x == 0.0 && orientation.y == 0.0 && orientation.z == 0.0 &&
      orientation.w == 1.0)
    {
      return;
    }
    previous_.release();
    last_vpe_received_ = SteadyClock::now();
  }

  static cv::Mat camera_matrix(const sensor_msgs::msg::CameraInfo & info)
  {
    cv::Mat matrix(3, 3, CV_64F);
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) {
        matrix.at<double>(row, column) = info.k[static_cast<size_t>(row * 3 + column)];
      }
    }
    return matrix;
  }

  void draw_flow(cv::Mat & image, double x, double y, double quality) const
  {
    const auto brightness = std::clamp((1.0 - quality) * 25.0, 0.0, 255.0);
    const cv::Scalar color(brightness, brightness, brightness);
    const cv::Point center(image.cols >> 1, image.rows >> 1);
    const auto radius = static_cast<int>(std::sqrt(x * x + y * y) * 5.0);
    cv::circle(image, center, std::max(radius, 1), color, 3, cv::LINE_AA);
    cv::line(image, center,
      cv::Point(center.x + static_cast<int>(x * 5.0), center.y + static_cast<int>(y * 5.0)),
      color, 3, cv::LINE_AA);
  }

  void publish_debug(
    const std_msgs::msg::Header & header, const cv::Mat & image,
    double shift_x, double shift_y, double quality)
  {
    if (debug_pub_->get_subscription_count() == 0 &&
      debug_pub_->get_intra_process_subscription_count() == 0)
    {
      return;
    }
    cv::Mat overlay = image.clone();
    draw_flow(overlay, shift_x, shift_y, quality);
    auto debug = cv_bridge::CvImage(
      header, sensor_msgs::image_encodings::MONO8, std::move(overlay)).toImageMsg();
    debug_pub_->publish(
      std::make_unique<sensor_msgs::msg::Image>(std::move(*debug)));
  }

  cv::Rect calculate_roi(
    const sensor_msgs::msg::Image & image, const sensor_msgs::msg::CameraInfo & info,
    const cv::Mat & matrix, const cv::Mat & distortion)
  {
    cv::Rect roi;
    if (roi_rad_ > 0.0) {
      const auto radius = std::sin(roi_rad_ / 2.0);
      std::vector<cv::Point3f> rays{
        {-static_cast<float>(radius), -static_cast<float>(radius),
          static_cast<float>(std::cos(roi_rad_ / 2.0))},
        {static_cast<float>(radius), static_cast<float>(radius),
          static_cast<float>(std::cos(roi_rad_ / 2.0))}};
      std::vector<cv::Point2f> pixels;
      cv::projectPoints(rays, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), matrix, distortion, pixels);
      if (pixels.size() == 2) {
        roi = cv::Rect(cv::Point2i(cvRound(pixels[0].x), cvRound(pixels[0].y)),
            cv::Point2i(cvRound(pixels[1].x), cvRound(pixels[1].y)));
      }
    } else if (roi_px_ > 0) {
      roi = cv::Rect(static_cast<int>(image.width) / 2 - roi_px_ / 2,
          static_cast<int>(image.height) / 2 - roi_px_ / 2, roi_px_, roi_px_);
    }
    if (roi.width <= 0 || roi.height <= 0) {
      return cv::Rect();
    }
    roi &= cv::Rect(0, 0, static_cast<int>(image.width), static_cast<int>(image.height));
    if (info.width != 0 && info.height != 0 &&
      (info.width != image.width || info.height != image.height))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "CameraInfo dimensions differ from image dimensions");
    }
    return roi;
  }

  void process_image(const sensor_msgs::msg::Image::ConstSharedPtr & message)
  {
    if (!enabled_ || !message) {
      return;
    }
    if (disable_on_vpe_ && last_vpe_received_ &&
      SteadyClock::now() - *last_vpe_received_ < std::chrono::milliseconds(300))
    {
      return;
    }
    const rclcpp::Time stamp(message->header.stamp, get_clock()->get_clock_type());
    const auto & info = camera_info_;
    if (!info) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for camera info");
      return;
    }

    if (!std::isfinite(info->k[0]) || !std::isfinite(info->k[4]) ||
      info->k[0] <= 0.0 || info->k[4] <= 0.0)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
        "Optical flow requires calibrated camera intrinsics");
      return;
    }

    try {
      const auto & matrix = camera_matrix_;
      const auto & distortion = distortion_;
      const auto shared_image = cv_bridge::toCvShare(message);
      cv::Mat view = shared_image->image;
      if (!roi_initialized_) {
        roi_ = calculate_roi(*message, *info, matrix, distortion);
        roi_initialized_ = true;
      }
      if (roi_.width > 0) {
        view = view(roi_);
      }
      if (shared_image->encoding == sensor_msgs::image_encodings::BGR8) {
        cv::cvtColor(view, gray_, cv::COLOR_BGR2GRAY);
        view = gray_;
      } else if (shared_image->encoding == sensor_msgs::image_encodings::RGB8) {
        cv::cvtColor(view, gray_, cv::COLOR_RGB2GRAY);
        view = gray_;
      } else if (shared_image->encoding != sensor_msgs::image_encodings::MONO8) {
        view = cv_bridge::cvtColor(std::make_shared<cv_bridge::CvImage>(
            message->header, shared_image->encoding, view), sensor_msgs::image_encodings::MONO8)->image;
      }
      cv::Mat current;
      view.convertTo(current, CV_32F);
      if (previous_.empty() || (stamp - previous_stamp_).seconds() > 0.1 || stamp <= previous_stamp_) {
        previous_ = std::move(current);
        previous_stamp_ = stamp;
        cv::createHanningWindow(hann_, previous_.size(), CV_32F);
        return;
      }

      double response = 0.0;
      // OpenCV 4.6 can apply the window in place when the ROI needs no DFT padding.
      const cv::Point2d shift = cv::phaseCorrelate(previous_.clone(), current.clone(), hann_, &response);
      geometry_msgs::msg::Vector3Stamped shift_message;
      shift_message.header = message->header;
      shift_message.vector.x = shift.x;
      shift_message.vector.y = shift.y;
      shift_pub_->publish(shift_message);

      const bool has_roi = roi_.width > 0 && roi_.height > 0;
      const double ref_x = has_roi ?
        static_cast<double>(roi_.x) + 0.5 * static_cast<double>(roi_.width) :
        static_cast<double>(message->width) / 2.0;
      const double ref_y = has_roi ?
        static_cast<double>(roi_.y) + 0.5 * static_cast<double>(roi_.height) :
        static_cast<double>(message->height) / 2.0;
      std::vector<cv::Point2d> distorted{{ref_x, ref_y}, {shift.x + ref_x, shift.y + ref_y}};
      std::vector<cv::Point2d> undistorted(2);
      cv::undistortPoints(distorted, undistorted, matrix, distortion, cv::noArray(), matrix);
      const double flow_x = std::atan2(
        undistorted[1].x - undistorted[0].x, matrix.at<double>(0, 0));
      const double flow_y = std::atan2(
        undistorted[1].y - undistorted[0].y, matrix.at<double>(1, 1));

      geometry_msgs::msg::Vector3Stamped flow_camera;
      flow_camera.header = message->header;
      flow_camera.vector.x = flow_y;
      flow_camera.vector.y = -flow_x;
      geometry_msgs::msg::Vector3Stamped flow_fcu;
      geometry_msgs::msg::TransformStamped camera_to_fcu;
      try {
        camera_to_fcu = tf_buffer_.lookupTransform(
          fcu_frame_id_, message->header.frame_id, tf2::TimePointZero, tf2::Duration::zero());
        tf2::doTransform(flow_camera, flow_fcu, camera_to_fcu);
      } catch (const tf2::TransformException & error) {
        RCLCPP_DEBUG(get_logger(), "Flow transform unavailable: %s", error.what());
        previous_ = std::move(current);
        previous_stamp_ = stamp;
        publish_debug(message->header, view, shift.x, shift.y, response);
        return;
      }

      const auto integration = stamp - previous_stamp_;
      if (integration.nanoseconds() <= 0) {
        previous_ = std::move(current);
        previous_stamp_ = stamp;
        return;
      }
      flow_.header = message->header;
      flow_.integration_time_us = static_cast<uint32_t>(integration.nanoseconds() / 1000);
      flow_.integrated_x = static_cast<float>(flow_fcu.vector.x);
      flow_.integrated_y = static_cast<float>(flow_fcu.vector.y);
      flow_.integrated_xgyro = static_cast<float>(flow_gyro_default_);
      flow_.integrated_ygyro = static_cast<float>(flow_gyro_default_);
      flow_.integrated_zgyro = static_cast<float>(flow_gyro_default_);
      flow_.quality = static_cast<uint8_t>(std::clamp(response * 255.0, 0.0, 255.0));
      if (calc_flow_gyro_ &&
        tf_buffer_.canTransform(message->header.frame_id, local_frame_id_, stamp) &&
        tf_buffer_.canTransform(message->header.frame_id, local_frame_id_, previous_stamp_))
      {
        try {
          const auto previous_transform = tf_buffer_.lookupTransform(
            message->header.frame_id, local_frame_id_, previous_stamp_);
          const auto current_transform = tf_buffer_.lookupTransform(
            message->header.frame_id, local_frame_id_, stamp);
          tf2::Quaternion previous_rotation, current_rotation;
          tf2::fromMsg(previous_transform.transform.rotation, previous_rotation);
          tf2::fromMsg(current_transform.transform.rotation, current_rotation);
          const auto delta = current_rotation * previous_rotation.inverse();
          // Equivalent quaternion signs must produce the same integrated rotation.
          const double scale = delta.w() < 0.0 ? 2.0 : -2.0;
          geometry_msgs::msg::Vector3Stamped gyro;
          gyro.header = message->header;
          gyro.vector.x = scale * delta.x();
          gyro.vector.y = scale * delta.y();
          gyro.vector.z = scale * delta.z();
          geometry_msgs::msg::Vector3Stamped gyro_fcu;
          tf2::doTransform(gyro, gyro_fcu, camera_to_fcu);
          flow_.integrated_xgyro = static_cast<float>(gyro_fcu.vector.x);
          flow_.integrated_ygyro = static_cast<float>(gyro_fcu.vector.y);
          flow_.integrated_zgyro = static_cast<float>(gyro_fcu.vector.z);
        } catch (const tf2::TransformException &) {
          // Keep the configured fallback when camera orientation TF is unavailable.
        }
      }
      flow_pub_->publish(flow_);

      geometry_msgs::msg::TwistStamped velocity;
      velocity.header.stamp = message->header.stamp;
      velocity.header.frame_id = fcu_frame_id_;
      velocity.twist.angular.x = flow_fcu.vector.x / integration.seconds();
      velocity.twist.angular.y = flow_fcu.vector.y / integration.seconds();
      velocity_pub_->publish(velocity);

      previous_ = std::move(current);
      previous_stamp_ = stamp;
      publish_debug(message->header, view, shift.x, shift.y, response);
    } catch (const cv_bridge::Exception & error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Image conversion failed: %s", error.what());
    } catch (const cv::Exception & error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "OpenCV failed: %s", error.what());
    }
  }

  bool enabled_{true};
  bool calc_flow_gyro_{false};
  bool disable_on_vpe_{false};
  bool roi_initialized_{false};
  int roi_px_{128};
  double roi_rad_{0.0};
  double flow_gyro_default_{NAN};
  std::string local_frame_id_, fcu_frame_id_, image_topic_, camera_info_topic_;
  cv::Rect roi_;
  cv::Mat previous_, hann_, gray_, camera_matrix_, distortion_;
  rclcpp::Time previous_stamp_{0, 0, RCL_ROS_TIME};
  std::optional<SteadyClock::time_point> last_vpe_received_;
  mavros_msgs::msg::OpticalFlowRad flow_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info_;
  tf2_ros::Buffer tf_buffer_;
  rclcpp::CallbackGroup::SharedPtr tf_callback_group_;
  std::shared_ptr<tf2_ros::TransformListener> transform_listener_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr vpe_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr vpe_cov_sub_;
  rclcpp::Publisher<mavros_msgs::msg::OpticalFlowRad>::SharedPtr flow_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr shift_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr set_parameters_callback_handle_;
};

}  // namespace clover_core

RCLCPP_COMPONENTS_REGISTER_NODE(clover_core::OpticalFlowNode)
