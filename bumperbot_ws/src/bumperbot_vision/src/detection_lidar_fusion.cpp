#include <algorithm>
#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <image_geometry/pinhole_camera_model.h>
#include <opencv2/core.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

struct ProjectedPoint
{
  double u;
  double v;
  double depth;
  geometry_msgs::msg::Point pt_cam;
};

class DetectionLidarFusion : public rclcpp::Node
{
public:
  DetectionLidarFusion() : Node("detection_lidar_fusion")
  {
    const std::string detections_topic =
      declare_parameter<std::string>("detections_topic", "/vision/detections_2d");
    const std::string scan_topic =
      declare_parameter<std::string>("scan_topic", "/scan");
    const std::string info_topic =
      declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
    const std::string output_detections_topic =
      declare_parameter<std::string>("output_detections_topic", "/vision/detections_3d");
    const std::string output_markers_topic =
      declare_parameter<std::string>("output_markers_topic", "/vision/object_markers");
    const std::string fallback_frame =
      declare_parameter<std::string>("camera_frame", "camera_optical_frame");

    target_frame_ = declare_parameter<std::string>("target_frame", "map");
    min_depth_ = declare_parameter<double>("min_depth", 0.15);
    max_depth_ = declare_parameter<double>("max_depth", 6.0);
    inner_box_ratio_ = declare_parameter<double>("inner_box_ratio", 0.5);
    min_inlier_points_ = declare_parameter<int>("min_inlier_points", 2);
    marker_lifetime_ = declare_parameter<double>("marker_lifetime", 1.5);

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
          img_width_ = static_cast<int>(info.width);
          img_height_ = static_cast<int>(info.height);
          has_camera_info_ = true;
          RCLCPP_INFO(
            get_logger(), "Loaded CameraInfo for frame '%s' (%dx%d)",
            cam_model_.tfFrame().c_str(), img_width_, img_height_);
        }
      });

    det3d_pub_ = create_publisher<vision_msgs::msg::Detection3DArray>(
      output_detections_topic, 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      output_markers_topic, 10);

    // BEST_EFFORT subscribers receive from both RELIABLE and BEST_EFFORT publishers
    det_sub_.subscribe(this, detections_topic, rmw_qos_profile_sensor_data);
    scan_sub_.subscribe(this, scan_topic, rmw_qos_profile_sensor_data);

    sync_ = std::make_shared<Synchronizer>(SyncPolicy(20), det_sub_, scan_sub_);
    sync_->registerCallback(
      std::bind(
        &DetectionLidarFusion::syncCallback, this,
        std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(),
      "Fusing '%s' + '%s' -> '%s' & '%s' (target_frame='%s')",
      detections_topic.c_str(), scan_topic.c_str(),
      output_detections_topic.c_str(), output_markers_topic.c_str(),
      target_frame_.c_str());
  }

private:
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
    vision_msgs::msg::Detection2DArray, sensor_msgs::msg::LaserScan>;
  using Synchronizer = message_filters::Synchronizer<SyncPolicy>;

  void syncCallback(
    const vision_msgs::msg::Detection2DArray::ConstSharedPtr & det_msg,
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan_msg)
  {
    if (!has_camera_info_) {
      return;
    }

    const std::string camera_frame = cam_model_.tfFrame();
    const std::string laser_frame = scan_msg->header.frame_id;

    // 1. Look up static/latest laser -> camera transform
    geometry_msgs::msg::TransformStamped tf_laser_to_cam;
    try {
      tf_laser_to_cam = tf_buffer_->lookupTransform(
        camera_frame, laser_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "TF lookup failed (%s -> %s): %s",
        laser_frame.c_str(), camera_frame.c_str(), ex.what());
      return;
    }

    // 2. Look up camera -> target_frame (e.g., map) transform at scan timestamp
    geometry_msgs::msg::TransformStamped tf_cam_to_target;
    try {
      tf_cam_to_target = tf_buffer_->lookupTransform(
        target_frame_, camera_frame, scan_msg->header.stamp,
        tf2::durationFromSec(0.1));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "TF lookup failed (%s -> %s): %s",
        camera_frame.c_str(), target_frame_.c_str(), ex.what());
      return;
    }

    // 3. Project all valid LiDAR scan points into the camera image plane
    std::vector<ProjectedPoint> projected;
    projected.reserve(scan_msg->ranges.size());

    for (size_t i = 0; i < scan_msg->ranges.size(); ++i) {
      const float r = scan_msg->ranges[i];
      if (!std::isfinite(r) || r < scan_msg->range_min || r > scan_msg->range_max) {
        continue;
      }

      const double angle = scan_msg->angle_min + static_cast<double>(i) * scan_msg->angle_increment;
      geometry_msgs::msg::PointStamped pt_laser, pt_cam;
      pt_laser.header = scan_msg->header;
      pt_laser.point.x = r * std::cos(angle);
      pt_laser.point.y = r * std::sin(angle);
      pt_laser.point.z = 0.0;

      tf2::doTransform(pt_laser, pt_cam, tf_laser_to_cam);

      const double depth = pt_cam.point.z;
      if (depth < min_depth_ || depth > max_depth_) {
        continue;
      }

      const cv::Point2d uv = cam_model_.project3dToPixel(
        cv::Point3d(pt_cam.point.x, pt_cam.point.y, pt_cam.point.z));

      if (uv.x >= 0.0 && uv.x < img_width_ && uv.y >= 0.0 && uv.y < img_height_) {
        projected.push_back({uv.x, uv.y, depth, pt_cam.point});
      }
    }

    // 4. Fuse each 2D bounding box with inlier LiDAR points
    vision_msgs::msg::Detection3DArray out_array;
    out_array.header.stamp = scan_msg->header.stamp;
    out_array.header.frame_id = target_frame_;

    visualization_msgs::msg::MarkerArray marker_array;
    const builtin_interfaces::msg::Duration marker_life =
      rclcpp::Duration::from_seconds(marker_lifetime_);

    int marker_id = 0;
    const double fx = cam_model_.fx() > 1e-3 ? cam_model_.fx() : 500.0;
    const double fy = cam_model_.fy() > 1e-3 ? cam_model_.fy() : 500.0;

    for (const auto & det2d : det_msg->detections) {
      const double cx = det2d.bbox.center.position.x;
      const double cy = det2d.bbox.center.position.y;
      const double w = det2d.bbox.size_x;
      const double h = det2d.bbox.size_y;

      // Crop horizontally to inner_box_ratio_ to avoid background wall bleed
      const double u_min = cx - 0.5 * w * inner_box_ratio_;
      const double u_max = cx + 0.5 * w * inner_box_ratio_;
      const double v_min = cy - 0.5 * h;
      const double v_max = cy + 0.5 * h;

      std::vector<ProjectedPoint> inliers;
      for (const auto & p : projected) {
        if (p.u >= u_min && p.u <= u_max && p.v >= v_min && p.v <= v_max) {
          inliers.push_back(p);
        }
      }

      if (static_cast<int>(inliers.size()) < min_inlier_points_) {
        continue;
      }

      // Median depth rejects single-beam outliers
      std::sort(
        inliers.begin(), inliers.end(),
        [](const ProjectedPoint & a, const ProjectedPoint & b) {
          return a.depth < b.depth;
        });
      const ProjectedPoint & med = inliers[inliers.size() / 2];

      geometry_msgs::msg::PointStamped pt_cam_stamped, pt_target;
      pt_cam_stamped.header.frame_id = camera_frame;
      pt_cam_stamped.header.stamp = scan_msg->header.stamp;
      pt_cam_stamped.point = med.pt_cam;
      tf2::doTransform(pt_cam_stamped, pt_target, tf_cam_to_target);

      // Estimate physical bounding-box size from pinhole geometry
      const double est_w = std::clamp((w * med.depth) / fx, 0.15, 2.5);
      const double est_h = std::clamp((h * med.depth) / fy, 0.15, 2.5);

      vision_msgs::msg::Detection3D det3d;
      det3d.header = out_array.header;
      det3d.bbox.center.position = pt_target.point;
      det3d.bbox.center.orientation.w = 1.0;
      det3d.bbox.size.x = est_w;
      det3d.bbox.size.y = est_w;
      det3d.bbox.size.z = est_h;

      std::string label = "object";
      double score = 0.0;
      for (const auto & res : det2d.results) {
        vision_msgs::msg::ObjectHypothesisWithPose hyp;
        hyp.hypothesis = res.hypothesis;
        hyp.pose.pose = det3d.bbox.center;
        det3d.results.push_back(hyp);
        if (res.hypothesis.score >= score) {
          score = res.hypothesis.score;
          label = res.hypothesis.class_id;
        }
      }
      out_array.detections.push_back(det3d);

      // 3D Cube marker resting flush on the map plane (z = 0)
      visualization_msgs::msg::Marker box_marker;
      box_marker.header = out_array.header;
      box_marker.ns = "detections_3d";
      box_marker.id = marker_id++;
      box_marker.type = visualization_msgs::msg::Marker::CUBE;
      box_marker.action = visualization_msgs::msg::Marker::ADD;
      box_marker.pose = det3d.bbox.center;
      box_marker.scale.x = std::min(est_w, 0.6);
      box_marker.scale.y = std::min(est_w, 0.6);
      box_marker.scale.z = 0.35;
      box_marker.pose.position.z = box_marker.scale.z * 0.5;
      box_marker.color.r = 0.0f;
      box_marker.color.g = 0.9f;
      box_marker.color.b = 0.3f;
      box_marker.color.a = 0.6f;
      box_marker.lifetime = marker_life;
      marker_array.markers.push_back(box_marker);

      // Text label marker above the cube
      std::ostringstream text_ss;
      text_ss << label << " (" << std::fixed << std::setprecision(2) << med.depth << "m)";

      visualization_msgs::msg::Marker text_marker;
      text_marker.header = out_array.header;
      text_marker.ns = "detections_3d_labels";
      text_marker.id = marker_id++;
      text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text_marker.action = visualization_msgs::msg::Marker::ADD;
      text_marker.pose = det3d.bbox.center;
      text_marker.pose.position.z = box_marker.scale.z + 0.30;
      text_marker.scale.z = 0.18;
      text_marker.color.r = 1.0f;
      text_marker.color.g = 1.0f;
      text_marker.color.b = 1.0f;
      text_marker.color.a = 1.0f;
      text_marker.text = text_ss.str();
      text_marker.lifetime = marker_life;
      marker_array.markers.push_back(text_marker);
    }

    det3d_pub_->publish(out_array);
    if (!marker_array.markers.empty()) {
      marker_pub_->publish(marker_array);
    }
  }

  std::string target_frame_;
  double min_depth_{0.15};
  double max_depth_{6.0};
  double inner_box_ratio_{0.5};
  int min_inlier_points_{2};
  double marker_lifetime_{1.5};

  bool has_camera_info_{false};
  int img_width_{0};
  int img_height_{0};
  image_geometry::PinholeCameraModel cam_model_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr det3d_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  message_filters::Subscriber<vision_msgs::msg::Detection2DArray> det_sub_;
  message_filters::Subscriber<sensor_msgs::msg::LaserScan> scan_sub_;
  std::shared_ptr<Synchronizer> sync_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectionLidarFusion>());
  rclcpp::shutdown();
  return 0;
}
