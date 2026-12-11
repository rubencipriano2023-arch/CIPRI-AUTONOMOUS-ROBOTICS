// CIPRI Autonomous Robotics - Nó de deteção e desvio de obstáculos (filtro de segurança)
//
// Fica entre o controlador e o robô:
//
//   /cmd_vel_nav (desejado) ──►  [obstacle_avoidance]  ──► /cmd_vel (seguro)  ──► Gazebo DiffDrive
//                                   ▲          ▲
//                               /scan     /vision/obstacle_detected
//
// Modos:
//   NAV      -> há comandos recentes em /cmd_vel_nav (planeador/PID ou teleop)
//   EXPLORE  -> sem comandos e explore_when_idle=true: exploração reativa (útil para SLAM)
//   IDLE     -> sem comandos: robô parado
// Em todos os modos o filtro LiDAR (CLEAR / SLOW / BLOCKED) é aplicado.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "cipri_control/avoidance.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace cipri_control
{

class ObstacleAvoidanceNode : public rclcpp::Node
{
public:
  ObstacleAvoidanceNode()
  : Node("obstacle_avoidance")
  {
    AvoidanceParams p;
    p.stop_distance = declare_parameter("stop_distance", 0.40);
    p.slow_distance = declare_parameter("slow_distance", 0.90);
    p.front_half_angle = declare_parameter("front_half_angle", 0.45);
    p.side_angle = declare_parameter("side_angle", 1.50);
    p.max_linear = declare_parameter("max_linear_speed", 0.35);
    p.max_angular = declare_parameter("max_angular_speed", 1.2);
    p.avoid_gain = declare_parameter("avoid_gain", 1.2);
    filter_.setParams(p);

    explore_ = declare_parameter("explore_when_idle", false);
    explore_speed_ = declare_parameter("explore_speed", 0.22);
    cmd_timeout_ = declare_parameter("cmd_timeout", 0.5);
    scan_timeout_ = declare_parameter("scan_timeout", 1.0);
    use_vision_ = declare_parameter("use_vision", true);
    vision_slowdown_ = declare_parameter("vision_slowdown", 0.5);
    const double rate = declare_parameter("control_rate", 20.0);

    const auto in_topic = declare_parameter<std::string>("input_cmd_topic", "/cmd_vel_nav");
    const auto out_topic = declare_parameter<std::string>("output_cmd_topic", "/cmd_vel");
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "/scan");

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(out_topic, 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("/safety/state", 10);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {
        scan_ = msg;
        last_scan_time_ = now();
        has_scan_ = true;
      });

    nav_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      in_topic, 10,
      [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        last_nav_cmd_ = *msg;
        last_nav_time_ = now();
        has_nav_ = true;
      });

    vision_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/vision/obstacle_detected", 10,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        vision_obstacle_ = msg->data;
        last_vision_time_ = now();
        has_vision_ = true;
      });

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(rate, 1.0)),
      std::bind(&ObstacleAvoidanceNode::onTimer, this));

    RCLCPP_INFO(
      get_logger(), "Filtro de segurança ativo (stop=%.2f m, slow=%.2f m, explorar=%s)",
      p.stop_distance, p.slow_distance, explore_ ? "sim" : "não");
  }

private:
  void onTimer()
  {
    const rclcpp::Time t = now();

    if (!has_scan_ || (t - last_scan_time_).seconds() > scan_timeout_) {
      cmd_pub_->publish(geometry_msgs::msg::Twist());
      publishState("NO_SCAN");
      return;
    }

    const auto sectors = computeSectors(
      scan_->ranges, scan_->angle_min, scan_->angle_increment,
      scan_->range_min, scan_->range_max,
      filter_.params().front_half_angle, filter_.params().side_angle);

    Velocity desired;
    std::string mode;
    const bool nav_active = has_nav_ && (t - last_nav_time_).seconds() < cmd_timeout_;

    if (nav_active) {
      desired.linear = last_nav_cmd_.linear.x;
      desired.angular = last_nav_cmd_.angular.z;
      mode = "NAV";
    } else if (explore_) {
      desired = filter_.explore(sectors, explore_speed_);
      mode = "EXPLORE";
    } else {
      cmd_pub_->publish(geometry_msgs::msg::Twist());
      publishState("IDLE");
      return;
    }

    // Um comando nulo vindo do planeador deve continuar nulo (sem rotações de segurança)
    const bool zero_cmd = std::abs(desired.linear) < 1e-6 && std::abs(desired.angular) < 1e-6;
    Velocity safe = zero_cmd ? desired : filter_.filter(desired, sectors);
    std::string state = zero_cmd ? "STOPPED" : toString(filter_.state());

    // Visão: abranda quando a câmara deteta um obstáculo vermelho próximo
    const bool vision_recent = has_vision_ && (t - last_vision_time_).seconds() < 1.0;
    if (use_vision_ && vision_recent && vision_obstacle_ && safe.linear > 0.0) {
      safe.linear *= vision_slowdown_;
      state += "+VISION";
    }

    geometry_msgs::msg::Twist out;
    out.linear.x = safe.linear;
    out.angular.z = safe.angular;
    cmd_pub_->publish(out);
    publishState(mode + ":" + state);
  }

  void publishState(const std::string & state)
  {
    if (state != last_state_) {
      std_msgs::msg::String msg;
      msg.data = state;
      state_pub_->publish(msg);
      RCLCPP_INFO(get_logger(), "Estado de segurança: %s", state.c_str());
      last_state_ = state;
    }
  }

  AvoidanceFilter filter_;
  bool explore_{false};
  double explore_speed_{0.22};
  double cmd_timeout_{0.5};
  double scan_timeout_{1.0};
  bool use_vision_{true};
  double vision_slowdown_{0.5};

  sensor_msgs::msg::LaserScan::SharedPtr scan_;
  geometry_msgs::msg::Twist last_nav_cmd_;
  rclcpp::Time last_scan_time_;
  rclcpp::Time last_nav_time_;
  rclcpp::Time last_vision_time_;
  bool has_scan_{false};
  bool has_nav_{false};
  bool has_vision_{false};
  bool vision_obstacle_{false};
  std::string last_state_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr vision_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cipri_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cipri_control::ObstacleAvoidanceNode>());
  rclcpp::shutdown();
  return 0;
}
