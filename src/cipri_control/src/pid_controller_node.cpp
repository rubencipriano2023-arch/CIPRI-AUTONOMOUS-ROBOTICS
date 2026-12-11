// CIPRI Autonomous Robotics - Seguidor de trajetória com controlo PID
//
// Subscreve:  /plan (nav_msgs/Path)            -> trajetória produzida pelo planeador A*
// Publica:    /cmd_vel_nav (geometry_msgs/Twist) -> comando desejado (passa pelo filtro de segurança)
//             /navigation/goal_reached (std_msgs/Bool)
// TF:         global_frame (map) -> robot_frame (base_footprint)
//
// Estratégia: em cada ciclo procura-se o ponto da trajetória a uma distância de "lookahead"
// do robô (pure-pursuit). O erro de orientação para esse ponto alimenta o PID angular e a
// distância ao objetivo final alimenta o PID linear. Se o erro angular for grande, o robô
// roda no lugar antes de avançar.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "cipri_control/pid.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace cipri_control
{

class PidPathFollower : public rclcpp::Node
{
public:
  PidPathFollower()
  : Node("pid_controller")
  {
    lookahead_ = declare_parameter("lookahead_distance", 0.45);
    goal_tolerance_ = declare_parameter("goal_tolerance", 0.15);
    max_linear_ = declare_parameter("max_linear_speed", 0.35);
    max_angular_ = declare_parameter("max_angular_speed", 1.2);
    rotate_in_place_angle_ = declare_parameter("rotate_in_place_angle", 0.9);
    search_window_ = declare_parameter("search_window", 40);
    const double rate = declare_parameter("control_rate", 20.0);
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    robot_frame_ = declare_parameter<std::string>("robot_frame", "base_footprint");
    const auto path_topic = declare_parameter<std::string>("path_topic", "/plan");
    const auto cmd_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel_nav");

    PidGains lin;
    lin.kp = declare_parameter("linear.kp", 0.8);
    lin.ki = declare_parameter("linear.ki", 0.0);
    lin.kd = declare_parameter("linear.kd", 0.05);
    lin.integral_limit = declare_parameter("linear.integral_limit", 0.5);
    lin.output_min = 0.0;
    lin.output_max = max_linear_;

    PidGains ang;
    ang.kp = declare_parameter("angular.kp", 2.0);
    ang.ki = declare_parameter("angular.ki", 0.05);
    ang.kd = declare_parameter("angular.kd", 0.15);
    ang.integral_limit = declare_parameter("angular.integral_limit", 0.5);
    ang.derivative_filter = declare_parameter("angular.derivative_filter", 0.3);
    ang.output_min = -max_angular_;
    ang.output_max = max_angular_;

    linear_pid_.setGains(lin);
    angular_pid_.setGains(ang);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_topic, 10);
    reached_pub_ = create_publisher<std_msgs::msg::Bool>("/navigation/goal_reached", 10);
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      path_topic, 10, std::bind(&PidPathFollower::onPath, this, std::placeholders::_1));

    period_ = 1.0 / std::max(rate, 1.0);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(period_), std::bind(&PidPathFollower::onTimer, this));

    RCLCPP_INFO(
      get_logger(), "Seguidor PID pronto (lookahead=%.2f m, v_max=%.2f m/s, w_max=%.2f rad/s)",
      lookahead_, max_linear_, max_angular_);
  }

private:
  void onPath(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (msg->poses.empty()) {
      if (active_) {
        RCLCPP_INFO(get_logger(), "Trajetória vazia recebida: navegação cancelada.");
        publishStop();
      }
      active_ = false;
      path_.clear();
      return;
    }

    if (!msg->header.frame_id.empty() && msg->header.frame_id != global_frame_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Trajetória no frame '%s', esperado '%s'.", msg->header.frame_id.c_str(),
        global_frame_.c_str());
    }

    const auto & last = msg->poses.back().pose.position;
    const bool new_goal = !active_ || std::hypot(last.x - goal_x_, last.y - goal_y_) > 0.3;

    path_ = msg->poses;
    idx_ = 0;
    goal_x_ = last.x;
    goal_y_ = last.y;
    active_ = true;

    if (new_goal) {
      linear_pid_.reset();
      angular_pid_.reset();
      RCLCPP_INFO(
        get_logger(), "Novo objetivo (%.2f, %.2f) com %zu pontos.", goal_x_, goal_y_,
        path_.size());
    }
  }

  void onTimer()
  {
    if (!active_ || path_.empty()) {
      return;
    }

    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(global_frame_, robot_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Sem TF %s -> %s: %s",
        global_frame_.c_str(), robot_frame_.c_str(), ex.what());
      return;
    }

    const double rx = tf.transform.translation.x;
    const double ry = tf.transform.translation.y;
    const auto & q = tf.transform.rotation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

    // Passo de tempo (usa o relógio do nó, i.e. tempo de simulação quando use_sim_time=true)
    const rclcpp::Time now = this->now();
    double dt = period_;
    if (has_last_time_) {
      dt = (now - last_time_).seconds();
      if (dt <= 0.0 || dt > 1.0) {
        dt = period_;
      }
    }
    last_time_ = now;
    has_last_time_ = true;

    // Objetivo atingido?
    const double dist_goal = std::hypot(goal_x_ - rx, goal_y_ - ry);
    if (dist_goal < goal_tolerance_) {
      publishStop();
      active_ = false;
      path_.clear();
      std_msgs::msg::Bool reached;
      reached.data = true;
      reached_pub_->publish(reached);
      RCLCPP_INFO(get_logger(), "Objetivo atingido (erro = %.3f m).", dist_goal);
      return;
    }

    // Ponto mais próximo (procura monotónica numa janela à frente)
    const std::size_t end = std::min(path_.size(), idx_ + static_cast<std::size_t>(search_window_));
    double best = std::numeric_limits<double>::infinity();
    std::size_t closest = idx_;
    for (std::size_t i = idx_; i < end; ++i) {
      const double d = distanceTo(i, rx, ry);
      if (d < best) {
        best = d;
        closest = i;
      }
    }
    idx_ = closest;

    // Ponto de lookahead
    std::size_t target = closest;
    while (target + 1 < path_.size() && distanceTo(target, rx, ry) < lookahead_) {
      ++target;
    }
    const auto & tp = path_[target].pose.position;

    const double heading_error = normalizeAngle(std::atan2(tp.y - ry, tp.x - rx) - yaw);

    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = angular_pid_.compute(heading_error, dt);

    if (std::abs(heading_error) < rotate_in_place_angle_) {
      const double v = linear_pid_.compute(dist_goal, dt);
      cmd.linear.x = v * std::max(0.0, std::cos(heading_error));
    } else {
      cmd.linear.x = 0.0;   // rodar no lugar
    }

    cmd_pub_->publish(cmd);
  }

  double distanceTo(std::size_t i, double x, double y) const
  {
    const auto & p = path_[i].pose.position;
    return std::hypot(p.x - x, p.y - y);
  }

  void publishStop()
  {
    cmd_pub_->publish(geometry_msgs::msg::Twist());
  }

  // Parâmetros
  double lookahead_{0.45};
  double goal_tolerance_{0.15};
  double max_linear_{0.35};
  double max_angular_{1.2};
  double rotate_in_place_angle_{0.9};
  int64_t search_window_{40};
  double period_{0.05};
  std::string global_frame_;
  std::string robot_frame_;

  // Estado
  std::vector<geometry_msgs::msg::PoseStamped> path_;
  std::size_t idx_{0};
  double goal_x_{0.0};
  double goal_y_{0.0};
  bool active_{false};
  rclcpp::Time last_time_;
  bool has_last_time_{false};

  PID linear_pid_;
  PID angular_pid_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reached_pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cipri_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cipri_control::PidPathFollower>());
  rclcpp::shutdown();
  return 0;
}
