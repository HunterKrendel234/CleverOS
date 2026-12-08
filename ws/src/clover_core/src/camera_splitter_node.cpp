#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/core/utility.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/region_of_interest.hpp>
#include <std_msgs/msg/header.hpp>

namespace clover_core
{

class CameraSplitterNode final : public rclcpp::Node
{
public:
  explicit CameraSplitterNode(const rclcpp::NodeOptions & options)
  : Node("camera_splitter_node", options)
  {
    cv::setNumThreads(1);
    const auto input_image_topic = declare_parameter<std::string>(
      "input_image_topic", "/main_camera/image_raw_original");
    const auto input_camera_info_topic = declare_parameter<std::string>(
      "input_camera_info_topic", "/main_camera/camera_info_original");
    const auto output_image_topic = declare_parameter<std::string>(
      "output_image_topic", "/main_camera/image_raw");
    const auto output_camera_info_topic = declare_parameter<std::string>(
      "output_camera_info_topic", "/main_camera/camera_info");
    const auto throttled_image_topic = declare_parameter<std::string>(
      "throttled_image_topic", "/main_camera/image_raw_throttled");
    output_width_ = declare_parameter<int>("output_width", 320);
    output_height_ = declare_parameter<int>("output_height", 240);
    output_fps_ = declare_parameter<double>("output_fps", 30.0);
    throttled_fps_ = declare_parameter<double>("throttled_fps", 5.0);
    jpeg_quality_ = declare_parameter<int>("jpeg_quality", 80);

    if (output_width_ <= 0 || output_height_ <= 0) {
      throw std::invalid_argument("output_width and output_height must be positive");
    }
    if (jpeg_quality_ < 0 || jpeg_quality_ > 100) {
      throw std::invalid_argument("jpeg_quality must be between 0 and 100");
    }
    if (!std::isfinite(output_fps_) || output_fps_ <= 0.0 ||
      !std::isfinite(throttled_fps_) || throttled_fps_ <= 0.0)
    {
      throw std::invalid_argument("output_fps and throttled_fps must be finite and positive");
    }

    const auto qos = rclcpp::SensorDataQoS();
    image_publisher_ = create_publisher<sensor_msgs::msg::Image>(output_image_topic, qos);
    camera_info_publisher_ = create_publisher<sensor_msgs::msg::CameraInfo>(
      output_camera_info_topic, qos);
    throttled_publisher_ = create_publisher<sensor_msgs::msg::Image>(
      throttled_image_topic, qos);
    compressed_throttled_publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(
      throttled_image_topic + "/compressed", qos);

    camera_info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      input_camera_info_topic, qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(camera_info_mutex_);
        latest_camera_info_ = std::move(message);
      });
    image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      input_image_topic, qos,
      [this](sensor_msgs::msg::Image::UniquePtr message) {
        handle_image(std::move(message));
      });

    RCLCPP_INFO(
      get_logger(), "Splitting camera stream to %dx%d at up to %.1f FPS and %.1f FPS HD",
      output_width_, output_height_, output_fps_, throttled_fps_);
  }

private:
  using SteadyClock = std::chrono::steady_clock;
  using FrameTime = std::chrono::time_point<SteadyClock, std::chrono::duration<double>>;

  static FrameTime next_frame_time(FrameTime deadline, FrameTime now, double fps)
  {
    const auto period = std::chrono::duration<double>(1.0 / fps);
    // Keep the cadence across small arrival-time jitter, without catching up in bursts.
    return std::max(deadline, now - period / 2) + period;
  }

  static void scale_roi(sensor_msgs::msg::RegionOfInterest & roi, double scale_x, double scale_y)
  {
    roi.x_offset = static_cast<std::uint32_t>(std::lround(roi.x_offset * scale_x));
    roi.y_offset = static_cast<std::uint32_t>(std::lround(roi.y_offset * scale_y));
    roi.width = static_cast<std::uint32_t>(std::lround(roi.width * scale_x));
    roi.height = static_cast<std::uint32_t>(std::lround(roi.height * scale_y));
  }

  sensor_msgs::msg::CameraInfo::UniquePtr scaled_camera_info(
    const sensor_msgs::msg::CameraInfo & source,
    const std_msgs::msg::Header & header,
    double scale_x,
    double scale_y) const
  {
    auto scaled = std::make_unique<sensor_msgs::msg::CameraInfo>(source);
    scaled->header = header;
    scaled->width = static_cast<std::uint32_t>(output_width_);
    scaled->height = static_cast<std::uint32_t>(output_height_);
    scaled->k[0] *= scale_x;
    scaled->k[2] *= scale_x;
    scaled->k[4] *= scale_y;
    scaled->k[5] *= scale_y;
    scaled->p[0] *= scale_x;
    scaled->p[2] *= scale_x;
    scaled->p[3] *= scale_x;
    scaled->p[5] *= scale_y;
    scaled->p[6] *= scale_y;
    scaled->p[7] *= scale_y;
    scale_roi(scaled->roi, scale_x, scale_y);
    return scaled;
  }

  void publish_hd_frame(
    sensor_msgs::msg::Image::UniquePtr & message,
    bool publish_hd,
    SteadyClock::time_point now)
  {
    if (!publish_hd) {
      return;
    }
    const bool raw_requested = throttled_publisher_->get_subscription_count() > 0 ||
      throttled_publisher_->get_intra_process_subscription_count() > 0;
    const bool jpeg_requested = compressed_throttled_publisher_->get_subscription_count() > 0 ||
      compressed_throttled_publisher_->get_intra_process_subscription_count() > 0;
    if (!raw_requested && !jpeg_requested) {
      return;
    }
    if (jpeg_requested) {
      try {
        const auto encoding = sensor_msgs::image_encodings::isMono(message->encoding) ?
          sensor_msgs::image_encodings::MONO8 : sensor_msgs::image_encodings::BGR8;
        const auto image = cv_bridge::toCvShare(*message, {}, encoding);
        auto compressed = std::make_unique<sensor_msgs::msg::CompressedImage>();
        compressed->header = message->header;
        compressed->format = "jpeg";
        if (!cv::imencode(".jpg", image->image, compressed->data, {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_})) {
          throw std::runtime_error("OpenCV JPEG encoding failed");
        }
        compressed_throttled_publisher_->publish(std::move(compressed));
      } catch (const std::exception & error) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000, "Could not encode throttled camera frame: %s", error.what());
      }
    }
    if (raw_requested) {
      throttled_publisher_->publish(std::move(message));
    }
    next_hd_publish_ = next_frame_time(next_hd_publish_, now, throttled_fps_);
  }

  void handle_image(sensor_msgs::msg::Image::UniquePtr message)
  {
    if (!message || message->width == 0U || message->height == 0U) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring an empty camera frame");
      return;
    }

    const auto now = SteadyClock::now();
    const bool publish_fast = now >= next_fast_publish_;
    const bool publish_hd = now >= next_hd_publish_;

    if (publish_fast) {
      try {
        // The callback owns the image for the lifetime of this view.
        const auto cv_image = cv_bridge::toCvShare(*message, {}, message->encoding);
        cv::Mat resized;
        // INTER_AREA has a SIMD fast path for exact 2x downscales.
        const bool half_size = message->width == 2U * static_cast<std::uint32_t>(output_width_) &&
          message->height == 2U * static_cast<std::uint32_t>(output_height_);
        const auto interpolation = half_size ? cv::INTER_AREA : cv::INTER_LINEAR;
        cv::resize(
          cv_image->image, resized, cv::Size(output_width_, output_height_), 0.0, 0.0,
          interpolation);

        auto scaled_message = cv_bridge::CvImage(
          message->header, message->encoding, std::move(resized)).toImageMsg();
        image_publisher_->publish(
          std::make_unique<sensor_msgs::msg::Image>(std::move(*scaled_message)));
        next_fast_publish_ = next_frame_time(next_fast_publish_, now, output_fps_);

        sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info;
        {
          std::lock_guard<std::mutex> lock(camera_info_mutex_);
          camera_info = latest_camera_info_;
        }
        if (camera_info) {
          const double source_width =
            camera_info->width > 0U ? static_cast<double>(camera_info->width) :
            static_cast<double>(message->width);
          const double source_height =
            camera_info->height > 0U ? static_cast<double>(camera_info->height) :
            static_cast<double>(message->height);
          const double scale_x = static_cast<double>(output_width_) / source_width;
          const double scale_y = static_cast<double>(output_height_) / source_height;
          camera_info_publisher_->publish(
            scaled_camera_info(*camera_info, message->header, scale_x, scale_y));
        } else {
          auto fallback_info = std::make_unique<sensor_msgs::msg::CameraInfo>();
          fallback_info->header = message->header;
          fallback_info->width = static_cast<std::uint32_t>(output_width_);
          fallback_info->height = static_cast<std::uint32_t>(output_height_);
          camera_info_publisher_->publish(std::move(fallback_info));
        }
      } catch (const cv_bridge::Exception & error) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000, "Could not convert camera frame: %s", error.what());
        publish_hd_frame(message, publish_hd, now);
        return;
      } catch (const cv::Exception & error) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000, "Could not resize camera frame: %s", error.what());
        publish_hd_frame(message, publish_hd, now);
        return;
      }
    }

    publish_hd_frame(message, publish_hd, now);
  }

  int output_width_;
  int output_height_;
  int jpeg_quality_;
  double output_fps_;
  double throttled_fps_;
  FrameTime next_fast_publish_{};
  FrameTime next_hd_publish_{};
  std::mutex camera_info_mutex_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr latest_camera_info_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr throttled_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_throttled_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
};

}  // namespace clover_core

RCLCPP_COMPONENTS_REGISTER_NODE(clover_core::CameraSplitterNode)
