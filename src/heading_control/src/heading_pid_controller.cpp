#include "heading_control/heading_pid_controller.hpp"

#include <algorithm>
#include <cmath>

namespace heading_control
{

HeadingPidController::HeadingPidController(const rclcpp::NodeOptions & options)
: Node("heading_pid_controller", options)
{
  // ---------- Parámetros ----------
  kp_             = declare_parameter("kp", kp_);
  ki_             = declare_parameter("ki", ki_);
  kd_             = declare_parameter("kd", kd_);
  linear_speed_   = declare_parameter("linear_speed", linear_speed_);
  max_angular_    = declare_parameter("max_angular", max_angular_);
  integral_limit_ = declare_parameter("integral_limit", integral_limit_);
  imu_timeout_    = declare_parameter("imu_timeout", imu_timeout_);
  use_gyro_for_d_ = declare_parameter("use_gyro_for_d", use_gyro_for_d_);

  const bool hold_initial = declare_parameter("hold_initial_heading", true);
  const double target     = declare_parameter("target_yaw", 0.0);
  const double rate       = declare_parameter("control_rate", 50.0);

  if (!hold_initial) {
    target_yaw_ = wrap(target);
    has_target_ = true;
  }

  // ---------- Comunicaciones ----------

  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "imu",
    rclcpp::SensorDataQoS(),
    std::bind(
      &HeadingPidController::imuCallback,
      this,
      std::placeholders::_1));

  target_sub_ = create_subscription<std_msgs::msg::Float64>(
    "target_yaw",
    10,
    [this](const std_msgs::msg::Float64::SharedPtr msg) {
      setTarget(msg->data);
      set_parameter(rclcpp::Parameter("target_yaw", target_yaw_));
    });

  cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
    "bicycle_steering_controller/reference",
    10);

  last_control_time_ = Clock::now();

  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / rate),
    std::bind(&HeadingPidController::controlLoop, this));

  param_cb_ = add_on_set_parameters_callback(
    std::bind(
      &HeadingPidController::onParameters,
      this,
      std::placeholders::_1));

  RCLCPP_INFO(
    get_logger(),
    "Heading PID listo (kp=%.3f ki=%.3f kd=%.3f)",
    kp_, ki_, kd_);
}


// ---------- Utilidades ----------

double HeadingPidController::wrap(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double HeadingPidController::yawFromQuat(
  const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double HeadingPidController::secs(Clock::duration d)
{
  return std::chrono::duration<double>(d).count();
}


// ---------- Lógica ----------

void HeadingPidController::setTarget(double yaw)
{
  target_yaw_ = wrap(yaw);
  has_target_ = true;

  resetPid();

  RCLCPP_INFO(
    get_logger(),
    "Nuevo rumbo objetivo: %.3f rad (%.1f deg)",
    target_yaw_,
    target_yaw_ * 180.0 / M_PI);
}

void HeadingPidController::resetPid()
{
  integral_ = 0.0;
  prev_error_ = 0.0;
  first_iter_ = true;
}


// ---------- Parámetros en caliente ----------

rcl_interfaces::msg::SetParametersResult
HeadingPidController::onParameters(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;

  for (const auto & p : params) {

    const auto & n = p.get_name();

    if (n == "kp") {
      kp_ = p.as_double();
    }
    else if (n == "ki") {
      ki_ = p.as_double();
    }
    else if (n == "kd") {
      kd_ = p.as_double();
    }
    else if (n == "linear_speed") {
      linear_speed_ = p.as_double();
    }
    else if (n == "max_angular") {
      max_angular_ = p.as_double();
    }
    else if (n == "integral_limit") {
      integral_limit_ = p.as_double();
    }
    else if (n == "imu_timeout") {
      imu_timeout_ = p.as_double();
    }
    else if (n == "use_gyro_for_d") {
      use_gyro_for_d_ = p.as_bool();
    }
    else if (n == "target_yaw") {
      setTarget(p.as_double());
    }
  }

  return res;
}


// ---------- IMU ----------

void HeadingPidController::imuCallback(
  const sensor_msgs::msg::Imu::SharedPtr msg)
{
  const auto t = Clock::now();

  yaw_rate_ = msg->angular_velocity.z;

  if (msg->orientation_covariance[0] < 0.0) {

    // REP-145: covarianza[0] = -1 -> sin orientación.
    // Se integra angular_velocity.z.

    RCLCPP_WARN_ONCE(
      get_logger(),
      "La IMU no publica orientación; integrando angular_velocity.z (habrá deriva).");

    if (has_imu_) {

      const double dt = secs(t - last_imu_time_);

      if (dt > 0.0 && dt < imu_timeout_) {
        yaw_ = wrap(yaw_ + yaw_rate_ * dt);
      }

    } else {
      yaw_ = 0.0;
    }

  } else {

    yaw_ = yawFromQuat(msg->orientation);

  }

  last_imu_time_ = t;
  has_imu_ = true;
}


// ---------- Lazo de control ----------

void HeadingPidController::controlLoop()
{
  const auto now = Clock::now();

  const double dt = secs(now - last_control_time_);

  last_control_time_ = now;

  // ---------- Seguridad: IMU ----------

  if (!has_imu_ || secs(now - last_imu_time_) > imu_timeout_) {

    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Sin datos de IMU, deteniendo.");

    resetPid();

    geometry_msgs::msg::TwistStamped cmd_stop;

    cmd_stop.header.stamp = get_clock()->now();

    cmd_pub_->publish(cmd_stop);

    return;
  }

  // ---------- Mantener rumbo inicial ----------

  if (!has_target_) {

    target_yaw_ = yaw_;
    has_target_ = true;
    set_parameter(rclcpp::Parameter("target_yaw", target_yaw_));

    RCLCPP_INFO(
      get_logger(),
      "Manteniendo rumbo inicial: %.3f rad",
      target_yaw_);
  }

  if (dt <= 0.0) {
    return;
  }

  // ---------- Error angular ----------

  const double error = wrap(target_yaw_ - yaw_);

  // ---------- Integral ----------

  integral_ = std::clamp(
    integral_ + error * dt,
    -integral_limit_,
    integral_limit_);

  // ---------- Derivada ----------

  double derivative = 0.0;

  if (use_gyro_for_d_) {

    derivative = -yaw_rate_;

  }
  else if (!first_iter_) {

    derivative = wrap(error - prev_error_) / dt;

  }

  prev_error_ = error;
  first_iter_ = false;

  // ---------- PID ----------

  const double u =
    kp_ * error +
    ki_ * integral_ +
    kd_ * derivative;

  // ---------- Saturación ----------

  const double u_sat = std::clamp(
    u,
    -max_angular_,
    max_angular_);

  // ---------- Anti-windup ----------

  if (u != u_sat && error * u > 0.0) {
    integral_ -= error * dt;
  }

  // ---------- Publicación ----------

  geometry_msgs::msg::TwistStamped cmd;

  cmd.header.stamp = get_clock()->now();

  cmd.twist.linear.x = linear_speed_;
  cmd.twist.angular.z = u_sat;

  cmd_pub_->publish(cmd);

  // ---------- Debug ----------

  RCLCPP_DEBUG(
    get_logger(),
    "yaw=%.3f target=%.3f err=%.3f u=%.3f",
    yaw_,
    target_yaw_,
    error,
    u_sat);
}

}  // namespace heading_control


// ---------- Main ----------

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::spin(
    std::make_shared<heading_control::HeadingPidController>());

  rclcpp::shutdown();

  return 0;
}
