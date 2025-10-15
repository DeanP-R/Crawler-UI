#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"
#include "x6_state_estimation/srv/move_relative.hpp"

#include <cmath>
#include <algorithm>

class X6SlipAwarePlanner : public rclcpp::Node {
public:
  X6SlipAwarePlanner() : Node("path_planner") {
    // ------------------------------
    // Parameter declarations
    // ------------------------------
    this->declare_parameter("k_p", 0.6);
    this->declare_parameter("k_d", 0.2);
    this->declare_parameter("k_yaw", 0.8);
    this->declare_parameter("goal_tolerance", 0.05);
    this->declare_parameter("max_speed", 0.2);
    this->declare_parameter("max_yaw_rate", 0.6);
    this->declare_parameter("alpha", 0.2); // smoothing factor for velocity

    // Load parameters
    k_p_ = this->get_parameter("k_p").as_double();
    k_d_ = this->get_parameter("k_d").as_double();
    k_yaw_ = this->get_parameter("k_yaw").as_double();
    goal_tolerance_ = this->get_parameter("goal_tolerance").as_double();
    max_speed_ = this->get_parameter("max_speed").as_double();
    max_yaw_rate_ = this->get_parameter("max_yaw_rate").as_double();
    alpha_ = this->get_parameter("alpha").as_double();

    // ------------------------------
    // Publishers and subscribers
    // ------------------------------
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/planned_path", 10);
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, std::bind(&X6SlipAwarePlanner::odomCallback, this, std::placeholders::_1));

    imu_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/imu_fused", 10, std::bind(&X6SlipAwarePlanner::imuOdomCallback, this, std::placeholders::_1));

    move_srv_ = create_service<x6_state_estimation::srv::MoveRelative>(
        "/move_relative",
        std::bind(&X6SlipAwarePlanner::moveRelativeCallback, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(get_logger(), "Slip-Aware Planner initialized with tunable parameters.");
  }

private:
  using MoveRelative = x6_state_estimation::srv::MoveRelative;

  // ROS Interfaces
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_, imu_odom_sub_;
  rclcpp::Service<MoveRelative>::SharedPtr move_srv_;

  // State variables
  geometry_msgs::msg::Pose current_pose_;
  geometry_msgs::msg::Twist current_twist_;
  geometry_msgs::msg::Pose imu_pose_;
  geometry_msgs::msg::Twist imu_twist_;
  geometry_msgs::msg::Pose goal_pose_;
  bool have_goal_ = false;
  bool have_imu_odom_ = false;
  bool have_odom_ = false;

  // PID parameters (tunable)
  double k_p_, k_d_, k_yaw_;
  double goal_tolerance_;
  double max_speed_, max_yaw_rate_;
  double alpha_;

  // State for derivative
  double prev_ex_b_ = 0.0, prev_ey_b_ = 0.0;
  rclcpp::Time prev_t_{0, 0, RCL_ROS_TIME};

  // ------------------------------
  // Callbacks
  // ------------------------------
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    current_pose_ = msg->pose.pose;
    current_twist_ = msg->twist.twist;
    have_odom_ = true;
    computeControl();
  }

  void imuOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    imu_pose_ = msg->pose.pose;
    imu_twist_ = msg->twist.twist;
    have_imu_odom_ = true;
  }

  void moveRelativeCallback(
      const std::shared_ptr<MoveRelative::Request> req,
      std::shared_ptr<MoveRelative::Response> res) {

    if (!have_odom_) {
      res->success = false;
      res->message = "No odometry yet, cannot compute relative goal.";
      return;
    }

    if (std::abs(req->x) < 1e-4 && std::abs(req->y) < 1e-4) {
      res->success = false;
      res->message = "Zero move ignored.";
      return;
    }

    const double yaw = tf2::getYaw(current_pose_.orientation);
    const double gx = current_pose_.position.x + req->x * cos(yaw) - req->y * sin(yaw);
    const double gy = current_pose_.position.y + req->x * sin(yaw) + req->y * cos(yaw);

    goal_pose_.position.x = gx;
    goal_pose_.position.y = gy;
    goal_pose_.orientation.w = 1.0;
    have_goal_ = true;

    publishGoal();
    publishPath();

    res->success = true;
    res->message = "Relative goal set.";
    RCLCPP_INFO(get_logger(), "MoveRelative: (x=%.2f, y=%.2f) -> (%.2f, %.2f)", req->x, req->y, gx, gy);
  }

  // ------------------------------
  // Control logic
  // ------------------------------
  void computeControl() {
    if (!have_goal_ || !have_odom_) return;

    const double dx = goal_pose_.position.x - current_pose_.position.x;
    const double dy = goal_pose_.position.y - current_pose_.position.y;
    const double dist = std::sqrt(dx * dx + dy * dy);

    static bool goal_reached = false;
    static rclcpp::Time stop_start{0, 0, get_clock()->get_clock_type()};

    if (dist <= goal_tolerance_) {
      if (!goal_reached) {
        goal_reached = true;
        stop_start = now();
        RCLCPP_INFO(get_logger(), "Goal reached (dist=%.3f ≤ tol=%.3f). Holding stop.", dist, goal_tolerance_);
      }
      cmd_pub_->publish(geometry_msgs::msg::Twist{});
      if ((now() - stop_start).seconds() > 1.0) {
        have_goal_ = false;
        goal_reached = false;
        RCLCPP_INFO(get_logger(), "Stop hold complete — goal cleared.");
      }
      return;
    }

    // Transform error to body frame
    const double yaw = tf2::getYaw(current_pose_.orientation);
    const double ex_b = cos(yaw) * dx + sin(yaw) * dy;
    const double ey_b = -sin(yaw) * dx + cos(yaw) * dy;

    const rclcpp::Time t = now();
    const double dt = prev_t_.nanoseconds() ? (t - prev_t_).seconds() : 0.02;
    const double dex = dt > 1e-4 ? (ex_b - prev_ex_b_) / dt : 0.0;
    const double dey = dt > 1e-4 ? (ey_b - prev_ey_b_) / dt : 0.0;

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = k_p_ * ex_b + k_d_ * dex;
    cmd.linear.y = k_p_ * ey_b + k_d_ * dey;

    // Yaw correction (turn slightly toward goal)
    const double yaw_err = std::atan2(dy, dx) - yaw;
    cmd.angular.z = k_yaw_ * std::atan2(std::sin(yaw_err), std::cos(yaw_err));

    // Apply smooth limiting
    cmd.linear.x = alpha_ * cmd.linear.x + (1.0 - alpha_) * current_twist_.linear.x;
    cmd.linear.y = alpha_ * cmd.linear.y + (1.0 - alpha_) * current_twist_.linear.y;

    // Speed caps
    cmd.linear.x = std::clamp(cmd.linear.x, -max_speed_, max_speed_);
    cmd.linear.y = std::clamp(cmd.linear.y, -max_speed_, max_speed_);
    cmd.angular.z = std::clamp(cmd.angular.z, -max_yaw_rate_, max_yaw_rate_);

    cmd_pub_->publish(cmd);

    prev_t_ = t;
    prev_ex_b_ = ex_b;
    prev_ey_b_ = ey_b;

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "Pose=(%.2f,%.2f) Goal=(%.2f,%.2f) Dist=%.2f  Cmd=(%.2f,%.2f,%.2f)",
        current_pose_.position.x, current_pose_.position.y,
        goal_pose_.position.x, goal_pose_.position.y,
        dist, cmd.linear.x, cmd.linear.y, cmd.angular.z);
  }

  // ------------------------------
  // Utilities
  // ------------------------------
  void publishGoal() {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "odom";
    msg.pose = goal_pose_;
    goal_pub_->publish(msg);
  }

  void publishPath() {
    nav_msgs::msg::Path path;
    path.header.frame_id = "odom";
    path.header.stamp = now();

    for (int i = 0; i <= 10; ++i) {
      geometry_msgs::msg::PoseStamped p;
      p.header = path.header;
      p.pose.position.x = current_pose_.position.x + (i / 10.0) * (goal_pose_.position.x - current_pose_.position.x);
      p.pose.position.y = current_pose_.position.y + (i / 10.0) * (goal_pose_.position.y - current_pose_.position.y);
      p.pose.orientation.w = 1.0;
      path.poses.push_back(p);
    }
    path_pub_->publish(path);
  }
};

// -----------------------------------------
// Main
// -----------------------------------------
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<X6SlipAwarePlanner>());
  rclcpp::shutdown();
  return 0;
}
