// Copyright 2025 rcamacho11
// SPDX-License-Identifier: Apache-2.0
//
// patrol: drives the robot through the map with Nav2 until every viewpoint
// has been observed or the expected number of people has been found.
//
//   Subscribes:  map               (nav_msgs/OccupancyGrid, transient local)
//                human_detections  (geometry_msgs/PointStamped)
//   Action:      navigate_to_pose  (nav2_msgs/NavigateToPose client)
//   Publishes:   ~/waypoints       (visualization_msgs/MarkerArray, for RViz)
//
// State machine (ticked by a timer):
//
//   WAIT_FOR_MAP -> WAIT_FOR_NAV2 -> SELECT_GOAL <-> NAVIGATING
//                                       ^   |            |
//                                       |   v            v  (human detected)
//                                       +- PAUSED <------+
//                                           |
//                                       DONE (coverage complete / all humans found)

#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "amr_patrol/coverage_planner.hpp"
#include "amr_patrol/ros_conversions.hpp"

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace amr_patrol
{

class PatrolNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  enum class State { kWaitForMap, kWaitForNav2, kSelectGoal, kNavigating, kPaused, kDone };

  explicit PatrolNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("patrol", options)
  {
    map_frame_ = declare_parameter("map_frame", std::string("map"));
    robot_frame_ = declare_parameter("robot_frame", std::string("base_link"));
    expected_humans_ = declare_parameter("expected_humans", 2);
    pause_sec_ = declare_parameter("pause_on_detection_sec", 3.0);
    goal_timeout_sec_ = declare_parameter("goal_timeout_sec", 90.0);

    CoveragePlanner::Params cp;
    cp.waypoint_spacing = declare_parameter("coverage.waypoint_spacing", cp.waypoint_spacing);
    cp.min_clearance = declare_parameter("coverage.min_clearance", cp.min_clearance);
    cp.sensing_radius = declare_parameter("coverage.sensing_radius", cp.sensing_radius);
    planner_ = CoveragePlanner(cp);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/waypoints", 10);

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", rclcpp::QoS(1).transient_local().reliable(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {on_map(*msg);});
    detection_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "human_detections", rclcpp::QoS(10).reliable(),
      [this](geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {on_detection(*msg);});

    tick_timer_ = create_wall_timer(std::chrono::milliseconds(250), [this] {tick();});
    marker_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {publish_markers();});
  }

private:
  // ---------------------------------------------------------------- inputs

  void on_map(const nav_msgs::msg::OccupancyGrid & msg)
  {
    if (state_ != State::kWaitForMap) {
      return;  // keep progress; the static map does not change
    }
    if (has_rotated_origin(msg)) {
      RCLCPP_ERROR(get_logger(), "Maps with a rotated origin are not supported");
      return;
    }
    const auto n = planner_.set_map(from_msg(msg));
    if (n == 0) {
      RCLCPP_ERROR(get_logger(), "No reachable viewpoints in map; check coverage.min_clearance");
      return;
    }
    RCLCPP_INFO(get_logger(), "Coverage lattice built: %zu viewpoints", n);
    state_ = State::kWaitForNav2;
  }

  void on_detection(const geometry_msgs::msg::PointStamped & msg)
  {
    humans_.push_back(msg.point);
    RCLCPP_INFO(
      get_logger(), "Detection %zu received at (%.2f, %.2f)",
      humans_.size(), msg.point.x, msg.point.y);

    // Only interrupt an active patrol; before Nav2 is up there is nothing to pause.
    const bool patrolling = state_ == State::kSelectGoal || state_ == State::kNavigating ||
      state_ == State::kPaused;
    if (!patrolling || pause_sec_ <= 0.0) {
      return;
    }
    // Stop and "inspect" the person before carrying on. The interrupted
    // viewpoint is still pending, so it is re-selected afterwards.
    abandon_goal();
    pause_until_ = now() + rclcpp::Duration::from_seconds(pause_sec_);
    state_ = State::kPaused;
  }

  // ------------------------------------------------------------ main loop

  void tick()
  {
    if (state_ == State::kDone || state_ == State::kWaitForMap) {
      return;
    }

    const auto robot = robot_position();
    if (!robot) {
      return;
    }
    planner_.observe_from(*robot);

    if (expected_humans_ > 0 && static_cast<int64_t>(humans_.size()) >= expected_humans_) {
      finish("all " + std::to_string(expected_humans_) + " expected humans found");
      return;
    }

    switch (state_) {
      case State::kWaitForNav2:
        if (nav_client_->action_server_is_ready()) {
          RCLCPP_INFO(get_logger(), "Nav2 is up, starting patrol");
          state_ = State::kSelectGoal;
        } else {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for Nav2...");
        }
        break;

      case State::kPaused:
        if (now() >= pause_until_) {
          RCLCPP_INFO(get_logger(), "Resuming patrol");
          state_ = State::kSelectGoal;
        }
        break;

      case State::kNavigating:
        // The target was seen en route (it is within sensor range with line of
        // sight), so there is no need to drive all the way there. Retarget;
        // Nav2 preempts the running goal smoothly.
        if (planner_.waypoints()[*target_].state != CoveragePlanner::State::kPending) {
          state_ = State::kSelectGoal;
        } else if (now() - goal_sent_at_ > rclcpp::Duration::from_seconds(goal_timeout_sec_)) {
          RCLCPP_WARN(get_logger(), "Viewpoint %zu timed out, skipping", *target_);
          planner_.mark_unreachable(*target_);
          abandon_goal();
          state_ = State::kSelectGoal;
        }
        if (state_ != State::kSelectGoal) {
          break;
        }
        [[fallthrough]];

      case State::kSelectGoal:
        if (const auto next = planner_.next(*robot)) {
          send_goal(*next, *robot);
        } else {
          finish("coverage complete");
        }
        break;

      default:
        break;
    }
  }

  // ------------------------------------------------------------- Nav2 I/O

  void send_goal(std::size_t index, const Point2D & robot)
  {
    const auto & wp = planner_.waypoints()[index].position;
    const double yaw = std::atan2(wp.y - robot.y, wp.x - robot.x);

    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = map_frame_;
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = wp.x;
    goal.pose.pose.position.y = wp.y;
    goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(yaw / 2.0);

    // Every goal gets a sequence number so callbacks from a goal we have
    // since replaced or cancelled can be recognised and ignored.
    const auto seq = ++goal_seq_;
    target_ = index;
    goal_sent_at_ = now();
    state_ = State::kNavigating;

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions opts;
    opts.goal_response_callback = [this, seq, index](GoalHandle::SharedPtr handle) {
        if (!handle) {
          if (seq == goal_seq_) {
            RCLCPP_WARN(get_logger(), "Viewpoint %zu rejected by Nav2, skipping", index);
            planner_.mark_unreachable(index);
            state_ = State::kSelectGoal;
          }
          return;
        }
        if (seq != goal_seq_) {
          nav_client_->async_cancel_goal(handle);  // superseded before it was accepted
          return;
        }
        active_goal_ = handle;
      };
    opts.result_callback = [this, seq, index](const GoalHandle::WrappedResult & result) {
        if (seq != goal_seq_) {
          return;  // stale
        }
        active_goal_.reset();
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            planner_.observe_from(planner_.waypoints()[index].position);
            break;
          case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_WARN(get_logger(), "Nav2 aborted viewpoint %zu, skipping", index);
            planner_.mark_unreachable(index);
            break;
          default:
            break;
        }
        if (state_ == State::kNavigating) {
          state_ = State::kSelectGoal;
        }
      };

    RCLCPP_INFO(
      get_logger(), "-> viewpoint %zu (%.2f, %.2f) | %zu pending",
      index, wp.x, wp.y, planner_.count(CoveragePlanner::State::kPending));
    nav_client_->async_send_goal(goal, opts);
  }

  void abandon_goal()
  {
    ++goal_seq_;  // invalidate any in-flight callbacks
    if (active_goal_) {
      nav_client_->async_cancel_goal(active_goal_);
      active_goal_.reset();
    }
  }

  void finish(const std::string & reason)
  {
    abandon_goal();
    state_ = State::kDone;
    RCLCPP_INFO(get_logger(), "Patrol finished: %s", reason.c_str());
    RCLCPP_INFO(
      get_logger(), "Viewpoints observed: %zu, unreachable: %zu, pending: %zu",
      planner_.count(CoveragePlanner::State::kObserved),
      planner_.count(CoveragePlanner::State::kUnreachable),
      planner_.count(CoveragePlanner::State::kPending));
    for (std::size_t i = 0; i < humans_.size(); ++i) {
      RCLCPP_INFO(get_logger(), "  Human %zu: (%.2f, %.2f)", i + 1, humans_[i].x, humans_[i].y);
    }
    publish_markers();
  }

  // -------------------------------------------------------------- helpers

  std::optional<Point2D> robot_position()
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
      return Point2D{tf.transform.translation.x, tf.transform.translation.y};
    } catch (const tf2::TransformException & e) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000, "Waiting for localisation (%s)", e.what());
      return std::nullopt;
    }
  }

  void publish_markers()
  {
    if (marker_pub_->get_subscription_count() == 0 || planner_.waypoints().empty()) {
      return;
    }
    using visualization_msgs::msg::Marker;
    Marker m;
    m.header.frame_id = map_frame_;
    m.header.stamp = now();
    m.ns = "viewpoints";
    m.type = Marker::SPHERE_LIST;
    m.action = Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = 0.2;

    const auto & wps = planner_.waypoints();
    for (std::size_t i = 0; i < wps.size(); ++i) {
      geometry_msgs::msg::Point p;
      p.x = wps[i].position.x;
      p.y = wps[i].position.y;
      p.z = 0.05;
      std_msgs::msg::ColorRGBA c;
      c.a = 0.8;
      if (state_ == State::kNavigating && target_ && *target_ == i) {
        c.b = 1.0;                       // current target: blue
      } else if (wps[i].state == CoveragePlanner::State::kObserved) {
        c.g = 0.7;                       // observed: green
      } else if (wps[i].state == CoveragePlanner::State::kUnreachable) {
        c.r = 1.0;                       // unreachable: red
      } else {
        c.r = c.g = c.b = 0.6;           // pending: grey
      }
      m.points.push_back(p);
      m.colors.push_back(c);
    }
    visualization_msgs::msg::MarkerArray out;
    out.markers.push_back(m);
    marker_pub_->publish(out);
  }

  // ---------------------------------------------------------------- state

  std::string map_frame_;
  std::string robot_frame_;
  int64_t expected_humans_{2};
  double pause_sec_{3.0};
  double goal_timeout_sec_{90.0};

  CoveragePlanner planner_;
  State state_{State::kWaitForMap};
  std::optional<std::size_t> target_;
  uint64_t goal_seq_{0};
  GoalHandle::SharedPtr active_goal_;
  rclcpp::Time goal_sent_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Time pause_until_{0, 0, RCL_ROS_TIME};
  std::vector<geometry_msgs::msg::Point> humans_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr detection_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
};

}  // namespace amr_patrol

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_patrol::PatrolNode>());
  rclcpp::shutdown();
  return 0;
}
