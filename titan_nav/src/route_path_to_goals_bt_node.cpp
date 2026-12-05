#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/compute_route.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.h"

// Follows the route polyline, including its 90 degree corners.
// While the upcoming route is blocked, the same tick replaces that
// stretch with one global-planner detour and then rejoins the route.
// The controller therefore receives a single path and never blends
// the two planners into a filleted corner.
class RouteTrackingPath : public BT::SyncActionNode
{
public:
  RouteTrackingPath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config)
  {
    node_ = config.blackboard->template get<rclcpp::Node::SharedPtr>("node");
    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
    route_client_ = rclcpp_action::create_client<nav2_msgs::action::ComputeRoute>(
      node_, "compute_route", callback_group_);
    planner_client_ = rclcpp_action::create_client<nav2_msgs::action::ComputePathToPose>(
      node_, "compute_path_to_pose", callback_group_);

    // The BT client node is not spun by Nav2, so the costmap subscription has
    // to live on the callback group this node spins itself.
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    costmap_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      "global_costmap/costmap_raw",
      rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      [this](const nav2_msgs::msg::Costmap::SharedPtr msg) {
        costmap_msg_ = msg;
      },
      options);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::OutputPort<nav_msgs::msg::Path>("path"),
    };
  }

  BT::NodeStatus tick() override
  {
    executor_.spin_some();
    if (!costmap_msg_) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "Route tracker has no global costmap yet, so it cannot leave the route for an obstacle");
    }

    geometry_msgs::msg::PoseStamped goal;
    if (!getInput("goal", goal)) {
      return BT::NodeStatus::FAILURE;
    }
    if (goal.header.frame_id.empty()) {
      goal.header.frame_id = "map";
    }
    const double gx = goal.pose.position.x;
    const double gy = goal.pose.position.y;
    if (!have_goal_ || std::hypot(gx - goal_x_, gy - goal_y_) > 0.05) {
      detouring_ = false;
      frozen_route_.poses.clear();
      last_path_.poses.clear();
      cached_route_.poses.clear();
      have_goal_ = true;
      goal_x_ = gx;
      goal_y_ = gy;
    }

    const auto now = std::chrono::steady_clock::now();
    nav_msgs::msg::Path fresh;
    const bool route_stale =
      cached_route_.poses.empty() || now - last_route_time_ > std::chrono::seconds(1);
    if (route_stale && !detouring_) {
      auto route_result = requestRoute(goal);
      if (route_result && !route_result->path.poses.empty()) {
        cached_route_ = route_result->path;
        last_route_time_ = now;
      }
    }
    if (!cached_route_.poses.empty()) {
      fresh = cached_route_;
    }

    nav_msgs::msg::Path route;
    if (detouring_ && !frozen_route_.poses.empty()) {
      route = frozen_route_;
    } else if (!fresh.poses.empty()) {
      route = fresh;
    } else if (!frozen_route_.poses.empty()) {
      route = frozen_route_;
    } else {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "Route tracking has no route to the goal yet");
      return BT::NodeStatus::FAILURE;
    }
    if (route.header.frame_id.empty()) {
      route.header.frame_id = "map";
    }

    geometry_msgs::msg::PoseStamped robot;
    const bool have_robot = nav2_util::getCurrentPose(
      robot, *tf(), "map", "base_footprint", 0.1);

    std::vector<double> arc;
    arcLength(route, arc);
    const size_t closest = have_robot ? nearestIndex(route, robot) : 0;
    const double closest_s = arc[closest];
    const double off_route = have_robot ? std::hypot(
      robot.pose.position.x - route.poses[closest].pose.position.x,
      robot.pose.position.y - route.poses[closest].pose.position.y) : 0.0;

    const double blocked_s = firstBlockedArc(route, arc, closest_s + 0.30, closest_s + 2.2);
    const bool blocked = blocked_s >= 0.0;
    bool approach_blocked = false;
    if (have_robot && !route.poses.empty() && off_route > 0.35) {
      const auto & anchor = route.poses[closest].pose.position;
      approach_blocked = !segmentClear(
        robot.pose.position.x, robot.pose.position.y, anchor.x, anchor.y);
    }

    if (detouring_) {
      const bool reached = have_rejoin_ && closest_s >= rejoin_s_ - 0.30 && off_route < 0.45;
      const bool clear_ahead = firstBlockedArc(route, arc, closest_s + 0.30, closest_s + 2.0) < 0.0;
      if (reached && clear_ahead) {
        detouring_ = false;
        have_rejoin_ = false;
        frozen_route_.poses.clear();
        if (!fresh.poses.empty()) {
          route = fresh;
          arcLength(route, arc);
        }
      }
    }

    nav_msgs::msg::Path path;
    if (!detouring_ && !blocked && !approach_blocked) {
      const size_t begin = have_robot ? nearestIndex(route, robot) : 0;
      path = sharpPath(route, begin, goal);
      setMode("route");
    } else {
      if (!detouring_) {
        detouring_ = true;
        frozen_route_ = route;
        have_rejoin_ = false;
      }
      if (frozen_route_.poses.empty()) {
        frozen_route_ = route;
      }
      std::vector<double> frozen_arc;
      arcLength(frozen_route_, frozen_arc);
      const size_t frozen_closest = have_robot ? nearestIndex(frozen_route_, robot) : 0;
      const double frozen_s = frozen_arc[frozen_closest];
      const double block = firstBlockedArc(
        frozen_route_, frozen_arc, frozen_s + 0.20, frozen_arc.back() + 1.0);
      double rejoin = block < 0.0 ?
        std::min(frozen_s + 2.0, frozen_arc.back()) :
        rejoinArc(frozen_route_, frozen_arc, block);
      rejoin = std::max(rejoin, frozen_s + 1.2);
      rejoin = std::min(rejoin, frozen_arc.back());
      if (!have_rejoin_ || rejoin > rejoin_s_ + 0.05) {
        rejoin_s_ = rejoin;
        have_rejoin_ = true;
      }
      geometry_msgs::msg::PoseStamped rejoin_pose = poseAtArc(frozen_route_, frozen_arc, rejoin_s_);
      auto planned = requestDetour(rejoin_pose);
      if (!planned || planned->path.poses.size() < 2) {
        if (last_path_.poses.size() >= 2) {
          setOutput("path", last_path_);
          return BT::NodeStatus::SUCCESS;
        }
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 2000,
          "Global planner could not detour around the blocked route");
        return BT::NodeStatus::FAILURE;
      }
      const size_t tail = indexAtArc(frozen_arc, rejoin_s_);
      path = stitch(planned->path, sharpPath(frozen_route_, tail, goal));
      setMode("detour");
    }

    if (path.poses.empty()) {
      return BT::NodeStatus::FAILURE;
    }
    // Stamp 0 makes the controller use the latest sim-time TF. The BT
    // client clock is not the sim clock, so node->now() is wall time and
    // the controller rejects the path as too new for the map->odom TF.
    path.header.frame_id = "map";
    path.header.stamp = rclcpp::Time(0);
    for (auto & pose : path.poses) {
      pose.header.stamp = rclcpp::Time(0);
      if (pose.header.frame_id.empty()) {
        pose.header.frame_id = "map";
      }
    }
    last_path_ = path;
    setOutput("path", path);
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<tf2_ros::Buffer> tf()
  {
    return config().blackboard->template get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  }

  void setMode(const char * mode)
  {
    if (mode_ != mode) {
      mode_ = mode;
      RCLCPP_INFO(
        node_->get_logger(),
        "Controller path source switched to %s", mode_.c_str());
    }
  }

  static double angleDiff(double a, double b)
  {
    double d = a - b;
    while (d > M_PI) {d -= 2.0 * M_PI;}
    while (d < -M_PI) {d += 2.0 * M_PI;}
    return d;
  }

  static double yawBetween(
    const geometry_msgs::msg::PoseStamped & a,
    const geometry_msgs::msg::PoseStamped & b)
  {
    return std::atan2(
      b.pose.position.y - a.pose.position.y,
      b.pose.position.x - a.pose.position.x);
  }

  static void setYaw(geometry_msgs::msg::Pose & pose, double yaw)
  {
    pose.orientation.x = 0.0;
    pose.orientation.y = 0.0;
    pose.orientation.z = std::sin(yaw * 0.5);
    pose.orientation.w = std::cos(yaw * 0.5);
  }

  static void arcLength(const nav_msgs::msg::Path & path, std::vector<double> & arc)
  {
    arc.resize(path.poses.size());
    if (arc.empty()) {
      return;
    }
    arc[0] = 0.0;
    for (size_t i = 1; i < path.poses.size(); ++i) {
      const auto & a = path.poses[i - 1].pose.position;
      const auto & b = path.poses[i].pose.position;
      arc[i] = arc[i - 1] + std::hypot(b.x - a.x, b.y - a.y);
    }
  }

  static size_t nearestIndex(
    const nav_msgs::msg::Path & path,
    const geometry_msgs::msg::PoseStamped & pose)
  {
    size_t best = 0;
    double best_d = 1.0e9;
    for (size_t i = 0; i < path.poses.size(); ++i) {
      const double d = std::hypot(
        path.poses[i].pose.position.x - pose.pose.position.x,
        path.poses[i].pose.position.y - pose.pose.position.y);
      if (d < best_d) {
        best_d = d;
        best = i;
      }
    }
    return best;
  }

  static size_t indexAtArc(const std::vector<double> & arc, double s)
  {
    for (size_t i = 0; i < arc.size(); ++i) {
      if (arc[i] >= s) {
        return i;
      }
    }
    return arc.empty() ? 0 : arc.size() - 1;
  }

  static geometry_msgs::msg::PoseStamped poseAtArc(
    const nav_msgs::msg::Path & path,
    const std::vector<double> & arc,
    double s)
  {
    geometry_msgs::msg::PoseStamped pose = path.poses.back();
    if (path.poses.size() < 2) {
      return pose;
    }
    size_t i = 0;
    while (i + 1 < path.poses.size() && arc[i + 1] < s) {
      ++i;
    }
    if (i + 1 >= path.poses.size()) {
      return path.poses.back();
    }
    const double span = std::max(1.0e-3, arc[i + 1] - arc[i]);
    const double t = std::clamp((s - arc[i]) / span, 0.0, 1.0);
    pose = path.poses[i];
    pose.pose.position.x += t * (path.poses[i + 1].pose.position.x - pose.pose.position.x);
    pose.pose.position.y += t * (path.poses[i + 1].pose.position.y - pose.pose.position.y);
    pose.header.frame_id = "map";
    setYaw(pose.pose, yawBetween(path.poses[i], path.poses[i + 1]));
    return pose;
  }

  // Polyline through the route vertices where the direction changes.
  // Straight samples are dropped so a corner stays a single 90 degree kink
  // instead of a sequence of small NavFn steps.
  nav_msgs::msg::Path sharpPath(
    const nav_msgs::msg::Path & route,
    size_t begin,
    const geometry_msgs::msg::PoseStamped & goal) const
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    path.header.stamp = rclcpp::Time(0);
    if (route.poses.empty() || begin >= route.poses.size()) {
      return path;
    }

    auto push = [&](geometry_msgs::msg::PoseStamped pose, double yaw) {
      pose.header.frame_id = "map";
      setYaw(pose.pose, yaw);
      if (!path.poses.empty()) {
        const auto & last = path.poses.back().pose.position;
        if (std::hypot(pose.pose.position.x - last.x, pose.pose.position.y - last.y) < 0.05) {
          path.poses.back() = pose;
          return;
        }
      }
      path.poses.push_back(pose);
    };

    size_t i = begin;
    size_t next = i + 1;
    while (next < route.poses.size() &&
      std::hypot(
        route.poses[next].pose.position.x - route.poses[i].pose.position.x,
        route.poses[next].pose.position.y - route.poses[i].pose.position.y) < 0.05)
    {
      ++next;
    }
    if (next >= route.poses.size()) {
      push(route.poses[i], 0.0);
    } else {
      double heading = yawBetween(route.poses[i], route.poses[next]);
      push(route.poses[i], heading);
      i = next;
      while (i < route.poses.size()) {
        size_t ahead = i + 1;
        while (ahead < route.poses.size() &&
          std::hypot(
            route.poses[ahead].pose.position.x - route.poses[i].pose.position.x,
            route.poses[ahead].pose.position.y - route.poses[i].pose.position.y) < 0.05)
        {
          ++ahead;
        }
        if (ahead >= route.poses.size()) {
          break;
        }
        const double outgoing = yawBetween(route.poses[i], route.poses[ahead]);
        if (std::abs(angleDiff(outgoing, heading)) > 0.50) {
          push(route.poses[i], outgoing);
          heading = outgoing;
        }
        i = ahead;
      }
      push(route.poses.back(), heading);
    }

    if (path.poses.empty()) {
      return path;
    }
    const auto & end = path.poses.back().pose.position;
    const double goal_gap = std::hypot(goal.pose.position.x - end.x, goal.pose.position.y - end.y);
    if (goal_gap > 0.15) {
      auto extra = goal;
      extra.header.frame_id = "map";
      if (path.poses.size() >= 1) {
        setYaw(extra.pose, yawBetween(path.poses.back(), goal));
      }
      path.poses.push_back(extra);
    }
    if (std::hypot(
        path.poses.back().pose.position.x - goal.pose.position.x,
        path.poses.back().pose.position.y - goal.pose.position.y) <= 0.20)
    {
      path.poses.back().pose.orientation = goal.pose.orientation;
    }
    return path;
  }

  nav_msgs::msg::Path stitch(
    const nav_msgs::msg::Path & detour,
    nav_msgs::msg::Path tail) const
  {
    nav_msgs::msg::Path path = detour;
    path.header.frame_id = "map";
    path.header.stamp = rclcpp::Time(0);
    for (auto & pose : tail.poses) {
      if (path.poses.empty()) {
        path.poses.push_back(pose);
        continue;
      }
      const auto & last = path.poses.back().pose.position;
      if (std::hypot(pose.pose.position.x - last.x, pose.pose.position.y - last.y) < 0.12) {
        continue;
      }
      pose.header.frame_id = "map";
      path.poses.push_back(pose);
    }
    return path;
  }

  int costAt(double x, double y) const
  {
    if (!costmap_msg_ || costmap_msg_->data.empty()) {
      return -1;
    }
    const auto & info = costmap_msg_->metadata;
    if (info.resolution <= 0.0 || info.size_x == 0 || info.size_y == 0) {
      return -1;
    }
    const int mx = static_cast<int>((x - info.origin.position.x) / info.resolution);
    const int my = static_cast<int>((y - info.origin.position.y) / info.resolution);
    if (mx < 0 || my < 0 ||
      mx >= static_cast<int>(info.size_x) || my >= static_cast<int>(info.size_y))
    {
      return -1;
    }
    const size_t index = static_cast<size_t>(my) * info.size_x + static_cast<size_t>(mx);
    if (index >= costmap_msg_->data.size()) {
      return -1;
    }
    return costmap_msg_->data[index];
  }

  bool cellBlocked(double x, double y) const
  {
    const int cost = costAt(x, y);
    return cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ||
           cost == nav2_costmap_2d::LETHAL_OBSTACLE;
  }

  bool segmentClear(double x0, double y0, double x1, double y1) const
  {
    const double length = std::hypot(x1 - x0, y1 - y0);
    const int steps = std::max(1, static_cast<int>(std::ceil(length / 0.10)));
    for (int s = 0; s <= steps; ++s) {
      const double t = static_cast<double>(s) / static_cast<double>(steps);
      const int cost = costAt(x0 + t * (x1 - x0), y0 + t * (y1 - y0));
      if (cost < 0) {
        continue;
      }
      if (cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ||
        cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
        (cost != nav2_costmap_2d::NO_INFORMATION && cost >= 200))
      {
        return false;
      }
    }
    return true;
  }

  // Arc length of the first lethal sample in (s_min, s_max), or -1.
  double firstBlockedArc(
    const nav_msgs::msg::Path & path,
    const std::vector<double> & arc,
    double s_min,
    double s_max)
  {
    for (size_t i = 0; i < path.poses.size(); ++i) {
      if (arc[i] < s_min || arc[i] > s_max) {
        continue;
      }
      if (cellBlocked(path.poses[i].pose.position.x, path.poses[i].pose.position.y)) {
        return arc[i];
      }
    }
    return -1.0;
  }

  // First point past the blockage with a clear metre of route after it.
  double rejoinArc(
    const nav_msgs::msg::Path & path,
    const std::vector<double> & arc,
    double blocked_s)
  {
    double blocked_end = blocked_s;
    for (size_t i = 0; i < path.poses.size(); ++i) {
      if (arc[i] < blocked_s) {
        continue;
      }
      if (arc[i] > blocked_end + 0.6) {
        break;
      }
      if (cellBlocked(path.poses[i].pose.position.x, path.poses[i].pose.position.y)) {
        blocked_end = arc[i];
      }
    }
    for (size_t i = 0; i + 1 < path.poses.size(); ++i) {
      if (arc[i] < blocked_end + 0.40) {
        continue;
      }
      const size_t j = indexAtArc(arc, arc[i] + 1.0);
      if (segmentClear(
          path.poses[i].pose.position.x, path.poses[i].pose.position.y,
          path.poses[j].pose.position.x, path.poses[j].pose.position.y))
      {
        return arc[i];
      }
    }
    return arc.empty() ? blocked_s : arc.back();
  }

  template<typename ActionT>
  typename ActionT::Result::SharedPtr call(
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    const typename ActionT::Goal & goal,
    std::chrono::milliseconds timeout)
  {
    if (!client->action_server_is_ready()) {
      return nullptr;
    }
    auto send_future = client->async_send_goal(goal);
    if (executor_.spin_until_future_complete(send_future, timeout) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      return nullptr;
    }
    auto handle = send_future.get();
    if (!handle) {
      return nullptr;
    }
    auto result_future = client->async_get_result(handle);
    if (executor_.spin_until_future_complete(result_future, timeout) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      return nullptr;
    }
    auto wrapped = result_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED || !wrapped.result) {
      return nullptr;
    }
    return wrapped.result;
  }

  nav2_msgs::action::ComputeRoute::Result::SharedPtr requestRoute(
    const geometry_msgs::msg::PoseStamped & goal)
  {
    nav2_msgs::action::ComputeRoute::Goal request;
    request.goal = goal;
    request.use_poses = true;
    request.use_start = false;
    return call<nav2_msgs::action::ComputeRoute>(
      route_client_, request, std::chrono::milliseconds(1500));
  }

  nav2_msgs::action::ComputePathToPose::Result::SharedPtr requestDetour(
    const geometry_msgs::msg::PoseStamped & rejoin)
  {
    nav2_msgs::action::ComputePathToPose::Goal request;
    request.goal = rejoin;
    request.goal.header.frame_id = "map";
    request.goal.header.stamp = rclcpp::Time(0);
    request.planner_id = "GridBased";
    request.use_start = false;
    return call<nav2_msgs::action::ComputePathToPose>(
      planner_client_, request, std::chrono::milliseconds(2000));
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp_action::Client<nav2_msgs::action::ComputeRoute>::SharedPtr route_client_;
  rclcpp_action::Client<nav2_msgs::action::ComputePathToPose>::SharedPtr planner_client_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;
  nav2_msgs::msg::Costmap::SharedPtr costmap_msg_;
  nav_msgs::msg::Path cached_route_;
  std::chrono::steady_clock::time_point last_route_time_{};

  bool detouring_{false};
  bool have_goal_{false};
  bool have_rejoin_{false};
  double goal_x_{0.0};
  double goal_y_{0.0};
  double rejoin_s_{0.0};
  std::string mode_{"none"};
  nav_msgs::msg::Path frozen_route_;
  nav_msgs::msg::Path last_path_;
};

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<RouteTrackingPath>("RouteTrackingPath");
}
