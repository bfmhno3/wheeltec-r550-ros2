// Tracks a box chosen in the camera image and publishes where the object in it is.

#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "cv_bridge/cv_bridge.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "opencv2/core/quaternion.hpp"
#include "opencv2/imgproc.hpp"
#include "opencv2/tracking.hpp"
#include "r550_following/box_bearing.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/region_of_interest.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace r550_following
{
namespace
{

constexpr int min_box_px = 16;
constexpr const char * scan_frame = "lidar_link";

class VisualTargetNode : public rclcpp::Node
{
public:
  VisualTargetNode() : Node("visual_target"), buffer_(get_clock()), listener_(buffer_)
  {
    pose_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>("follow/visual/pose", 1);
    debug_publisher_ = create_publisher<sensor_msgs::msg::Image>("~/debug_image", 1);
    roi_subscription_ = create_subscription<sensor_msgs::msg::RegionOfInterest>(
      "~/roi", 1, [this](const sensor_msgs::msg::RegionOfInterest & roi) { on_roi(roi); });
    info_subscription_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "camera/camera_info", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::CameraInfo::ConstSharedPtr & info) { info_ = info; });
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan) { scan_ = scan; });
    image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
      "camera/image_raw", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Image::ConstSharedPtr & image) { on_image(image); });
  }

private:
  void on_roi(const sensor_msgs::msg::RegionOfInterest & roi)
  {
    tracker_.reset();
    requested_.reset();
    if (roi.width == 0 || roi.height == 0) {
      RCLCPP_INFO(get_logger(), "tracking stopped");
      return;
    }
    requested_ = cv::Rect(
      static_cast<int>(roi.x_offset), static_cast<int>(roi.y_offset), static_cast<int>(roi.width),
      static_cast<int>(roi.height));
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & message)
  {
    if (!requested_ && !tracker_) {
      return;
    }
    const auto image = cv_bridge::toCvShare(message, "bgr8");
    cv::Rect box;
    if (requested_) {
      box = *requested_ & cv::Rect(0, 0, image->image.cols, image->image.rows);
      requested_.reset();
      if (box.width < min_box_px || box.height < min_box_px) {
        RCLCPP_WARN(get_logger(), "the region is smaller than %d pixels", min_box_px);
        return;
      }
      tracker_ = cv::TrackerKCF::create();
      tracker_->init(image->image, box);
    } else if (!tracker_->update(image->image, box)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "the tracker lost the object");
      return;
    }
    publish_debug_image(*image, box);
    publish_pose(message->header, box);
  }

  void publish_debug_image(const cv_bridge::CvImage & image, const cv::Rect & box)
  {
    if (debug_publisher_->get_subscription_count() == 0) {
      return;
    }
    cv_bridge::CvImage annotated(image.header, image.encoding, image.image.clone());
    cv::rectangle(annotated.image, box, cv::Scalar(0, 255, 0), 2);
    debug_publisher_->publish(*annotated.toImageMsg());
  }

  void publish_pose(const std_msgs::msg::Header & header, const cv::Rect & box)
  {
    if (!info_ || !scan_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for camera info and scan");
      return;
    }
    CameraModel camera;
    camera.matrix = cv::Matx33d(info_->k.data());
    camera.distortion = info_->d;
    try {
      const auto q =
        buffer_.lookupTransform(scan_frame, header.frame_id, tf2::TimePointZero).transform.rotation;
      camera.rotation = cv::Quatd(q.w, q.x, q.y, q.z).toRotMat3x3();
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.what());
      return;
    }
    const Bearings bearings = box_bearings(box, camera);
    const auto range = median_range(
      {.angle_min_rad = scan_->angle_min,
       .angle_increment_rad = scan_->angle_increment,
       .ranges = scan_->ranges},
      bearings);
    if (!range) {
      return;
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = header.stamp;
    pose.header.frame_id = scan_frame;
    pose.pose.position.x = *range * std::cos(bearings.centre_rad);
    pose.pose.position.y = *range * std::sin(bearings.centre_rad);
    pose_publisher_->publish(pose);
  }

  std::optional<cv::Rect> requested_;
  cv::Ptr<cv::Tracker> tracker_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::RegionOfInterest>::SharedPtr roi_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
};

}  // namespace
}  // namespace r550_following

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<r550_following::VisualTargetNode>());
  rclcpp::shutdown();
  return 0;
}
