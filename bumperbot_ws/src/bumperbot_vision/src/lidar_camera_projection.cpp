#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>

#include <cv_bridge/cv_bridge.h>
#include <image_geometry/pinhole_camera_model.h>
#include <opencv2/opencv.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

class LidarCameraProjection : public rclcpp::Node
{
public:
  LidarCameraProjection() : Node("lidar_camera_projection")
  {
    const std::string image_topic =
      declare_parameter<std::string>("image_topic", "/camera/image_raw");
    const std::string info_topic =
      declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
    const std::string scan_topic =
      declare_parameter<std::string>("scan_topic", "/scan");
    const std::string output_topic =
      declare_parameter<std::string>("output_topic", "/vision/lidar_projection");
    const std::string fallback_frame =
      declare_parameter<std::string>("camera_frame", "camera_optical_frame");

    min_depth_ = declare_parameter<double>("min_depth", 0.15);
    max_depth_ = declare_parameter<double>("max_depth", 4.0);
    point_radius_ = declare_parameter<int>("point_radius", 3);

    // Precompute 256-level depth colormap (red = close, blue = far)
    cv::Mat ramp(256, 1, CV_8UC1);
    for (int i = 0; i < 256; ++i) {
      ramp.at<uint8_t>(i, 0) = static_cast<uint8_t>(255 - i);
    }
    cv::applyColorMap(ramp, colormap_, cv::COLORMAP_TURBO);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
          info_topic, rclcpp::SensorDataQoS(),
          [this, fallback_frame](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
            if (!has_camera_info_) {
              sensor_msgs::msg::CameraInfo info = *msg;
              if (info.header.frame_id.empty()) {
                info.header.frame_id = fallback_frame;
              }
              cam_model_.fromCameraInfo(info);
              has_camera_info_ = true;
              RCLCPP_INFO(
                get_logger(), "Loaded CameraInfo for frame '%s' (%dx%d)",
                cam_model_.tfFrame().c_str(), info.width, info.height);
            }
          });

    image_pub_ = create_publisher<sensor_msgs::msg::Image>(output_topic, 10);

    image_sub_.subscribe(this, image_topic, rmw_qos_profile_sensor_data);
    scan_sub_.subscribe(this, scan_topic, rmw_qos_profile_sensor_data);

    sync_ = std::make_shared<Synchronizer>(SyncPolicy(15), image_sub_, scan_sub_);
    sync_->registerCallback(
      std::bind(
        &LidarCameraProjection::syncCallback, this,
        std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(), "Subscribing to image='%s', scan='%s' -> publishing '%s'",
      image_topic.c_str(), scan_topic.c_str(), output_topic.c_str());
  }

private:
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::Image, sensor_msgs::msg::LaserScan>;
  using Synchronizer = message_filters::Synchronizer<SyncPolicy>;

  void syncCallback(
    const sensor_msgs::msg::Image::ConstSharedPtr & img_msg,
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan_msg)
  {
    if (!has_camera_info_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000, "Waiting for CameraInfo...");
      return;
    }

    const std::string cam_frame = cam_model_.tfFrame();
    geometry_msgs::msg::TransformStamped transform;
    try {
      // Static rigid-body transform between laser_link and camera_optical_frame
      transform = tf_buffer_->lookupTransform(
        cam_frame, scan_msg->header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "TF lookup failed (%s -> %s): %s",
        scan_msg->header.frame_id.c_str(), cam_frame.c_str(), ex.what());
      return;
    }

    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & ex) {
      RCLCPP_ERROR(get_logger(), "cv_bridge error: %s", ex.what());
      return;
    }

    cv::Mat & frame = cv_ptr->image;
    double angle = scan_msg->angle_min;
    int projected_count = 0;

    for (const float range : scan_msg->ranges) {
      const double theta = angle;
      angle += scan_msg->angle_increment;

      if (!std::isfinite(range) ||
          range < scan_msg->range_min ||
          range > scan_msg->range_max) {
        continue;
      }

      geometry_msgs::msg::PointStamped pt_laser;
      pt_laser.point.x = range * std::cos(theta);
      pt_laser.point.y = range * std::sin(theta);
      pt_laser.point.z = 0.0;

      geometry_msgs::msg::PointStamped pt_cam;
      tf2::doTransform(pt_laser, pt_cam, transform);

      // Ignore points behind the camera optical plane
      if (pt_cam.point.z <= 0.05) {
        continue;
      }

      const cv::Point2d uv = cam_model_.project3dToPixel(
        cv::Point3d(pt_cam.point.x, pt_cam.point.y, pt_cam.point.z));

      const int u = static_cast<int>(std::lround(uv.x));
      const int v = static_cast<int>(std::lround(uv.y));

      if (u >= 0 && u < frame.cols && v >= 0 && v < frame.rows) {
        const double norm = std::clamp(
          (pt_cam.point.z - min_depth_) / (max_depth_ - min_depth_), 0.0, 1.0);
        const int lut_idx = static_cast<int>(norm * 255.0);
        const cv::Vec3b bgr = colormap_.at<cv::Vec3b>(lut_idx, 0);

        cv::circle(
          frame, cv::Point(u, v), point_radius_,
          cv::Scalar(bgr[0], bgr[1], bgr[2]), cv::FILLED);
        ++projected_count;
      }
    }

    cv::putText(
      frame, "LiDAR pts: " + std::to_string(projected_count),
      cv::Point(12, 26), cv::FONT_HERSHEY_SIMPLEX, 0.65,
      cv::Scalar(0, 255, 0), 2);

    image_pub_->publish(*cv_ptr->toImageMsg());
  }

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;

  message_filters::Subscriber<sensor_msgs::msg::Image> image_sub_;
  message_filters::Subscriber<sensor_msgs::msg::LaserScan> scan_sub_;
  std::shared_ptr<Synchronizer> sync_;

  image_geometry::PinholeCameraModel cam_model_;
  bool has_camera_info_{false};

  cv::Mat colormap_;
  double min_depth_{0.15};
  double max_depth_{4.0};
  int point_radius_{3};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarCameraProjection>());
  rclcpp::shutdown();
  return 0;
}