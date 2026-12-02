// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0
//
// human_detector: finds people (or any object that is not on the static map)
// by comparing each LiDAR scan with the map, and publishes confirmed
// detections in the map frame.
//
//   Subscribes:  scan  (sensor_msgs/LaserScan)
//                map   (nav_msgs/OccupancyGrid, transient local)
//   Publishes:   human_detections   (geometry_msgs/PointStamped, one per new person)
//                ~/markers          (visualization_msgs/MarkerArray, for RViz)
//   Writes:      CSV log of confirmed detections (optional)

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>
#include <vector>

#include "amr_patrol/human_tracker.hpp"
#include "amr_patrol/map_change_detector.hpp"
#include "amr_patrol/ros_conversions.hpp"

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace amr_patrol
{

class HumanDetectorNode : public rclcpp::Node
{
public:
  explicit HumanDetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("human_detector", options)
  {
    map_frame_ = declare_parameter("map_frame", std::string("map"));
    max_range_ = declare_parameter("max_detection_range", 6.0);

    MapChangeDetector::Params dp;
    dp.map_tolerance = declare_parameter("detector.map_tolerance", dp.map_tolerance);
    dp.cluster_tolerance = declare_parameter("detector.cluster_tolerance", dp.cluster_tolerance);
    dp.min_cluster_points = static_cast<std::size_t>(declare_parameter(
        "detector.min_cluster_points", static_cast<int64_t>(dp.min_cluster_points)));
    dp.min_cluster_width = declare_parameter("detector.min_cluster_width", dp.min_cluster_width);
    dp.max_cluster_width = declare_parameter("detector.max_cluster_width", dp.max_cluster_width);
    dp.max_unexplained_ratio = declare_parameter(
      "detector.max_unexplained_ratio", dp.max_unexplained_ratio);
    detector_ = MapChangeDetector(dp);

    HumanTracker::Params tp;
    tp.association_radius = declare_parameter("tracker.association_radius", tp.association_radius);
    tp.min_hits = static_cast<int>(declare_parameter(
        "tracker.min_hits", static_cast<int64_t>(tp.min_hits)));
    tp.candidate_timeout = declare_parameter("tracker.candidate_timeout", tp.candidate_timeout);
    tp.duplicate_radius = declare_parameter("tracker.duplicate_radius", tp.duplicate_radius);
    tracker_ = HumanTracker(tp);

    open_csv(declare_parameter("csv_path", std::string("~/detected_humans.csv")));

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    detection_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(
      "human_detections", rclcpp::QoS(10).reliable());
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/markers", 10);

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", rclcpp::QoS(1).transient_local().reliable(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {on_map(*msg);});
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {on_scan(*msg);});

    RCLCPP_INFO(get_logger(), "Waiting for map and scans...");
  }

private:
  void open_csv(std::string path)
  {
    if (path.empty()) {
      return;
    }
    if (path.rfind("~/", 0) == 0) {
      const char * home = std::getenv("HOME");
      path = std::string(home ? home : "/tmp") + path.substr(1);
    }
    csv_.open(path, std::ios::trunc);
    if (!csv_) {
      RCLCPP_WARN(get_logger(), "Could not open %s; detections will not be logged", path.c_str());
      return;
    }
    csv_ << std::fixed << std::setprecision(3) << "id,stamp_sec,x,y\n" << std::flush;
    RCLCPP_INFO(get_logger(), "Logging detections to %s", path.c_str());
  }

  void on_map(const nav_msgs::msg::OccupancyGrid & msg)
  {
    if (has_rotated_origin(msg)) {
      RCLCPP_ERROR(get_logger(), "Maps with a rotated origin are not supported");
      return;
    }
    detector_.set_map(from_msg(msg));
    RCLCPP_INFO(
      get_logger(), "Static map received (%ux%u @ %.2f m)",
      msg.info.width, msg.info.height, msg.info.resolution);
  }

  void on_scan(const sensor_msgs::msg::LaserScan & scan)
  {
    if (!detector_.has_map()) {
      return;
    }

    // One lookup per scan, at the scan's own timestamp, so points land where
    // they were measured even while the robot is moving.
    tf2::Transform map_from_laser;
    try {
      const auto tf = tf_buffer_->lookupTransform(
        map_frame_, scan.header.frame_id, scan.header.stamp,
        rclcpp::Duration::from_seconds(0.1));
      tf2::fromMsg(tf.transform, map_from_laser);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF unavailable: %s", e.what());
      return;
    }

    std::vector<Point2D> points;
    points.reserve(scan.ranges.size());
    const double max_range = std::min<double>(scan.range_max, max_range_);
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const float r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min || r > max_range) {
        continue;
      }
      const double a = scan.angle_min + i * scan.angle_increment;
      const tf2::Vector3 p = map_from_laser * tf2::Vector3(r * std::cos(a), r * std::sin(a), 0.0);
      points.push_back({p.x(), p.y()});
    }

    const auto result = detector_.process(points);
    if (result.rejected_as_mislocalised) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Scan disagrees with map too much (%zu/%zu points); localisation may be off, skipping",
        result.unexplained_points.size(), points.size());
    }

    const rclcpp::Time stamp(scan.header.stamp);
    for (const auto & h : tracker_.update(result.clusters, stamp.seconds())) {
      report(h, stamp);
    }
    publish_markers(result, scan.header.stamp);
  }

  void report(const Point2D & h, const rclcpp::Time & stamp)
  {
    const auto id = tracker_.confirmed().size();
    RCLCPP_WARN(get_logger(), "HUMAN %zu detected at map (%.2f, %.2f)", id, h.x, h.y);

    geometry_msgs::msg::PointStamped msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = stamp;
    msg.point.x = h.x;
    msg.point.y = h.y;
    detection_pub_->publish(msg);

    if (csv_) {
      csv_ << id << ',' << stamp.seconds() << ',' << h.x << ',' << h.y << '\n' << std::flush;
    }
  }

  void publish_markers(
    const MapChangeDetector::Result & result,
    const builtin_interfaces::msg::Time & stamp)
  {
    if (marker_pub_->get_subscription_count() == 0) {
      return;
    }
    using visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray out;

    auto make = [&](const std::string & ns, int id, int type) {
        Marker m;
        m.header.frame_id = map_frame_;
        m.header.stamp = stamp;
        m.ns = ns;
        m.id = id;
        m.type = type;
        m.action = Marker::ADD;
        m.pose.orientation.w = 1.0;
        return m;
      };

    Marker clear;
    clear.action = Marker::DELETEALL;
    out.markers.push_back(clear);

    // Raw evidence: scan points the map cannot explain.
    auto pts = make("unexplained_points", 0, Marker::POINTS);
    pts.scale.x = pts.scale.y = 0.06;
    pts.color.r = 1.0; pts.color.a = 0.9;
    for (const auto & p : result.unexplained_points) {
      geometry_msgs::msg::Point gp;
      gp.x = p.x; gp.y = p.y; gp.z = 0.1;
      pts.points.push_back(gp);
    }
    out.markers.push_back(pts);

    // Candidates, more opaque as evidence accumulates.
    int id = 0;
    for (const auto & c : tracker_.candidates()) {
      auto m = make("candidates", id++, Marker::SPHERE);
      m.pose.position.x = c.position.x;
      m.pose.position.y = c.position.y;
      m.pose.position.z = 0.3;
      m.scale.x = m.scale.y = m.scale.z = 0.35;
      m.color.r = 1.0; m.color.g = 0.8;
      m.color.a = std::min(1.0, 0.2 + 0.15 * c.hits);
      out.markers.push_back(m);
    }

    // Confirmed humans.
    id = 0;
    for (const auto & h : tracker_.confirmed()) {
      auto body = make("humans", id, Marker::CYLINDER);
      body.pose.position.x = h.x;
      body.pose.position.y = h.y;
      body.pose.position.z = 0.9;
      body.scale.x = body.scale.y = 0.5;
      body.scale.z = 1.8;
      body.color.g = 0.8; body.color.b = 0.3; body.color.a = 0.8;
      out.markers.push_back(body);

      auto label = make("human_labels", id, Marker::TEXT_VIEW_FACING);
      label.pose.position = body.pose.position;
      label.pose.position.z = 2.1;
      label.scale.z = 0.4;
      label.color.r = label.color.g = label.color.b = label.color.a = 1.0;
      label.text = "Human " + std::to_string(id + 1);
      out.markers.push_back(label);
      ++id;
    }

    marker_pub_->publish(out);
  }

  std::string map_frame_;
  double max_range_{6.0};
  MapChangeDetector detector_;
  HumanTracker tracker_;
  std::ofstream csv_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr detection_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace amr_patrol

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_patrol::HumanDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
