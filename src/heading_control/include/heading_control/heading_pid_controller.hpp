#ifndef HEADING_CONTROL__HEADING_PID_CONTROLLER_HPP_
#define HEADING_CONTROL__HEADING_PID_CONTROLLER_HPP_

#include <chrono>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <geometry_msgs/msg/twist_stamped.hpp>
#include "std_msgs/msg/float64.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

namespace heading_control
{

class HeadingPidController : public rclcpp::Node
{
public:
  using Clock = std::chrono::steady_clock;

  explicit HeadingPidController(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // Callbacks
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void controlLoop();
  rcl_interfaces::msg::SetParametersResult onParameters(
    const std::vector<rclcpp::Parameter> & params);

  // Lógica
  void setTarget(double yaw);
  void resetPid();

  // Utilidades
  static double wrap(double angle);
  static double yawFromQuat(const geometry_msgs::msg::Quaternion & q);
  static double secs(Clock::duration d);

  // Comunicaciones
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr target_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;

  // Parámetros
  double kp_{1.0}, ki_{0.0}, kd_{0.1};
  double linear_speed_{0.1};
  double max_angular_{1.0};
  double integral_limit_{0.5};
  double imu_timeout_{0.5};
  bool use_gyro_for_d_{true};

  // Estado
  double yaw_{0.0};
  double yaw_rate_{0.0};
  double target_yaw_{0.0};
  bool has_imu_{false};
  bool has_target_{false};
  Clock::time_point last_imu_time_;
  Clock::time_point last_control_time_;

  // PID
  double integral_{0.0};
  double prev_error_{0.0};
  bool first_iter_{true};
};

}  // namespace heading_control

#endif  // HEADING_CONTROL__HEADING_PID_CONTROLLER_HPP_
