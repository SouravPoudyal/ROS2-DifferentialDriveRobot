#include <algorithm>
#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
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
    const std::string output_floor_cloud_topic =
      declare_parameter<std::string>("output_floor_cloud_topic", "/vision/floor_obstacles");
    const std::string safety_stop_topic =
      declare_parameter<std::string>("safety_stop_topic", "/safety_stop");
    const std::string fallback_frame =
      declare_parameter<std::string>("camera_frame", "camera_optical_frame");

    target_frame_ = declare_parameter<std::string>("target_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    min_depth_ = declare_parameter<double>("min_depth", 0.15);
    max_depth_ = declare_parameter<double>("max_depth", 6.0);
    max_ground_depth_ = declare_parameter<double>("max_ground_depth", 3.5);
    inner_box_ratio_ = declare_parameter<double>("inner_box_ratio", 0.5);
    min_inlier_points_ = declare_parameter<int>("min_inlier_points", 2);
    marker_lifetime_ = declare_parameter<double>("marker_lifetime", 1.5);
    enable_ground_fallback_ = declare_parameter<bool>("enable_ground_fallback", true);
    enable_safety_stop_ = declare_parameter<bool>("enable_safety_stop", true);
    safety_stop_distance_ = declare_parameter<double>("safety_stop_distance", 0.50);
    safety_stop_half_width_ = declare_parameter<double>("safety_stop_half_width", 0.22);
    safety_stop_release_sec_ = declare_parameter<double>("safety_stop_release_sec", 1.0);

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
    floor_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_floor_cloud_topic, rclcpp::QoS(10));
    safety_stop_pub_ = create_publisher<std_msgs::msg::Bool>(safety_stop_topic, 10);

    det_sub_.subscribe(this, detections_topic, rmw_qos_profile_sensor_data);
    scan_sub_.subscribe(this, scan_topic, rmw_qos_profile_sensor_data);

    sync_ = std::make_shared<Synchronizer>(SyncPolicy(20), det_sub_, scan_sub_);
    sync_->registerCallback(
      std::bind(
        &DetectionLidarFusion::syncCallback, this,
        std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(),
      "Fusing '%s' + '%s' -> '%s', '%s', '%s' (cloud_frame='%s', safety_stop=%s @ %.2fm)",
      detections_topic.c_str(), scan_topic.c_str(),
      output_detections_topic.c_str(), output_markers_topic.c_str(),
      output_floor_cloud_topic.c_str(), base_frame_.c_str(),
      enable_safety_stop_ ? "true" : "false", safety_stop_distance_);
  }

private:
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
    vision_msgs::msg::Detection2DArray, sensor_msgs::msg::LaserScan>;
  using Synchronizer = message_filters::Synchronizer<SyncPolicy>;

  bool projectPixelToGround(
    double u, double v,
    const geometry_msgs::msg::TransformStamped & tf_cam_to_base,
    geometry_msgs::msg::Point & pt_cam_out,
    geometry_msgs::msg::Point & pt_base_out,
    double & depth_out) const
  {
    const cv::Point3d ray = cam_model_.projectPixelTo3dRay(cv::Point2d(u, v));

    geometry_msgs::msg::PointStamped origin_cam, origin_base;
    origin_cam.point.x = 0.0;
    origin_cam.point.y = 0.0;
    origin_cam.point.z = 0.0;
    tf2::doTransform(origin_cam, origin_base, tf_cam_to_base);

    geometry_msgs::msg::PointStamped ray_cam, ray_base;
    ray_cam.point.x = ray.x;
    ray_cam.point.y = ray.y;
    ray_cam.point.z = ray.z;
    tf2::doTransform(ray_cam, ray_base, tf_cam_to_base);

    const double dz = ray_base.point.z - origin_base.point.z;
    if (dz >= -1e-3 || origin_base.point.z <= 0.01) {
      return false;
    }

    const double t = -origin_base.point.z / dz;
    if (t <= 0.0) {
      return false;
    }

    pt_cam_out.x = t * ray.x;
    pt_cam_out.y = t * ray.y;
    pt_cam_out.z = t * ray.z;
    depth_out = pt_cam_out.z;

    geometry_msgs::msg::PointStamped hit_cam, hit_base;
    hit_cam.point = pt_cam_out;
    tf2::doTransform(hit_cam, hit_base, tf_cam_to_base);
    pt_base_out = hit_base.point;

    return depth_out >= min_depth_ && depth_out <= max_ground_depth_;
  }

  void syncCallback(
    const vision_msgs::msg::Detection2DArray::ConstSharedPtr & det_msg,
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan_msg)
  {
    if (!has_camera_info_) {
      return;
    }

    const std::string camera_frame = cam_model_.tfFrame();
    const std::string laser_frame = scan_msg->header.frame_id;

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

    bool has_base_tf = false;
    geometry_msgs::msg::TransformStamped tf_cam_to_base;
    if (enable_ground_fallback_) {
      try {
        tf_cam_to_base = tf_buffer_->lookupTransform(
          base_frame_, camera_frame, tf2::TimePointZero);
        has_base_tf = true;
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Ground fallback disabled this frame (%s -> %s): %s",
          camera_frame.c_str(), base_frame_.c_str(), ex.what());
      }
    }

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

    vision_msgs::msg::Detection3DArray out_array;
    out_array.header.stamp = scan_msg->header.stamp;
    out_array.header.frame_id = target_frame_;

    visualization_msgs::msg::MarkerArray marker_array;
    const builtin_interfaces::msg::Duration marker_life =
      rclcpp::Duration::from_seconds(marker_lifetime_);

    // Floor obstacle points stored in base_frame_ so Nav2 range limits stay robot-centered
    std::vector<geometry_msgs::msg::Point> floor_points_base;
    bool hazard_in_bumper_zone = false;

    int marker_id = 0;
    const double fx = cam_model_.fx() > 1e-3 ? cam_model_.fx() : 500.0;
    const double fy = cam_model_.fy() > 1e-3 ? cam_model_.fy() : 500.0;

    for (const auto & det2d : det_msg->detections) {
      const double cx = det2d.bbox.center.position.x;
      const double cy = det2d.bbox.center.position.y;
      const double w = det2d.bbox.size_x;
      const double h = det2d.bbox.size_y;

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

      geometry_msgs::msg::Point pt_cam_fused;
      geometry_msgs::msg::Point pt_base_fused;
      double depth = 0.0;
      bool used_ground_fallback = false;

      if (static_cast<int>(inliers.size()) >= min_inlier_points_) {
        std::sort(
          inliers.begin(), inliers.end(),
          [](const ProjectedPoint & a, const ProjectedPoint & b) {
            return a.depth < b.depth;
          });
        const size_t fg_idx = static_cast<size_t>(inliers.size() * 0.15);
        const ProjectedPoint & med = inliers[fg_idx];
        pt_cam_fused = med.pt_cam;
        depth = med.depth;
      } else if (enable_ground_fallback_ && has_base_tf) {
        const double v_bottom = std::min(
          cy + 0.5 * h, static_cast<double>(img_height_ - 1));
        if (!projectPixelToGround(
            cx, v_bottom, tf_cam_to_base, pt_cam_fused, pt_base_fused, depth))
        {
          continue;
        }
        used_ground_fallback = true;
      } else {
        continue;
      }

      geometry_msgs::msg::PointStamped pt_cam_stamped, pt_target;
      pt_cam_stamped.header.frame_id = camera_frame;
      pt_cam_stamped.header.stamp = scan_msg->header.stamp;
      pt_cam_stamped.point = pt_cam_fused;
      tf2::doTransform(pt_cam_stamped, pt_target, tf_cam_to_target);

      const double est_w = std::clamp((w * depth) / fx, 0.15, 2.5);
      const double est_h = std::clamp((h * depth) / fy, 0.10, 2.5);

      vision_msgs::msg::Detection3D det3d;
      det3d.header = out_array.header;
      det3d.id = det2d.id;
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

      if (used_ground_fallback) {
        // 3x3 point footprint in base_footprint at z = 0.08 m for Nav2 ObstacleLayer
        const double half_foot = std::min(est_w, 0.45) * 0.5;
        for (int dx = -1; dx <= 1; ++dx) {
          for (int dy = -1; dy <= 1; ++dy) {
            geometry_msgs::msg::Point fp;
            fp.x = pt_base_fused.x + dx * half_foot;
            fp.y = pt_base_fused.y + dy * half_foot;
            fp.z = 0.08;
            floor_points_base.push_back(fp);
          }
        }

        // Trigger safety stop if floor obstacle is inside front bumper danger zone
        if (pt_base_fused.x >= 0.12 &&
          pt_base_fused.x <= safety_stop_distance_ &&
          std::abs(pt_base_fused.y) <= safety_stop_half_width_)
        {
          hazard_in_bumper_zone = true;
        }
      }

      visualization_msgs::msg::Marker box_marker;
      box_marker.header = out_array.header;
      box_marker.ns = "detections_3d";
      box_marker.id = marker_id++;
      box_marker.type = visualization_msgs::msg::Marker::CUBE;
      box_marker.action = visualization_msgs::msg::Marker::ADD;
      box_marker.pose = det3d.bbox.center;
      box_marker.scale.x = std::min(est_w, 0.6);
      box_marker.scale.y = std::min(est_w, 0.6);
      box_marker.scale.z = used_ground_fallback ? 0.12 : 0.35;
      box_marker.pose.position.z = box_marker.scale.z * 0.5;
      box_marker.color.r = used_ground_fallback ? 1.0f : 0.0f;
      box_marker.color.g = used_ground_fallback ? 0.5f : 0.9f;
      box_marker.color.b = used_ground_fallback ? 0.0f : 0.3f;
      box_marker.color.a = 0.7f;
      box_marker.lifetime = marker_life;
      marker_array.markers.push_back(box_marker);

      std::ostringstream text_ss;
      if (!det2d.id.empty()) {
        text_ss << "[#" << det2d.id << "] ";
      }
      text_ss << label << " (" << std::fixed << std::setprecision(2) << depth << "m)";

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

    // Publish /vision/floor_obstacles in base_footprint
    sensor_msgs::msg::PointCloud2 cloud_msg;
    cloud_msg.header.stamp = scan_msg->header.stamp;
    cloud_msg.header.frame_id = base_frame_;
    cloud_msg.height = 1;
    cloud_msg.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(floor_points_base.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg, "z");
    for (const auto & pt : floor_points_base) {
      *iter_x = static_cast<float>(pt.x);
      *iter_y = static_cast<float>(pt.y);
      *iter_z = static_cast<float>(pt.z);
      ++iter_x;
      ++iter_y;
      ++iter_z;
    }
    floor_cloud_pub_->publish(cloud_msg);

    // Trigger or release /safety_stop lock on twist_mux
    if (enable_safety_stop_) {
      const rclcpp::Time now = get_clock()->now();
      if (hazard_in_bumper_zone) {
        last_hazard_time_ = now;
        if (!safety_stop_active_) {
          safety_stop_active_ = true;
          RCLCPP_WARN(
            get_logger(), "Floor hazard within %.2fm — engaging /safety_stop!",
            safety_stop_distance_);
        }
        std_msgs::msg::Bool stop_msg;
        stop_msg.data = true;
        safety_stop_pub_->publish(stop_msg);
      } else if (safety_stop_active_ &&
        (now - last_hazard_time_).seconds() >= safety_stop_release_sec_)
      {
        safety_stop_active_ = false;
        std_msgs::msg::Bool stop_msg;
        stop_msg.data = false;
        safety_stop_pub_->publish(stop_msg);
        RCLCPP_INFO(get_logger(), "Floor clear — releasing /safety_stop.");
      }
    }
  }

  std::string target_frame_;
  std::string base_frame_;
  double min_depth_{0.15};
  double max_depth_{6.0};
  double max_ground_depth_{3.5};
  double inner_box_ratio_{0.5};
  int min_inlier_points_{2};
  double marker_lifetime_{1.5};
  bool enable_ground_fallback_{true};
  bool enable_safety_stop_{true};
  double safety_stop_distance_{0.50};
  double safety_stop_half_width_{0.22};
  double safety_stop_release_sec_{1.0};

  bool safety_stop_active_{false};
  rclcpp::Time last_hazard_time_{0, 0, RCL_ROS_TIME};

  bool has_camera_info_{false};
  int img_width_{0};
  int img_height_{0};
  image_geometry::PinholeCameraModel cam_model_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr det3d_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr floor_cloud_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr safety_stop_pub_;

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
