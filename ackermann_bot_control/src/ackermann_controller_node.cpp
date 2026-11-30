// Four-wheel-drive Ackermann controller node: /cmd_vel -> 4 steering angles + 4 wheel speeds.
//
//   rear_steering = false : front Ackermann.
//   rear_steering = true  : dual Ackermann (rear wheels steer opposite to the front).
//
// Input   geometry_msgs/Twist on /cmd_vel     linear.x [m/s] forward speed of base_link,
//                                             angular.z [rad/s] yaw rate
// Output  std_msgs/Float64 on <gz_namespace>/steering/<wheel>/cmd_pos   steering angle [rad], + = left
//                             <gz_namespace>/wheel/<wheel>/cmd_vel      wheel speed [rad/s], + = forward
//         (bridged to Gazebo by ackermann_bot_bringup/config/bridge.yaml)
//
// Change the mode while running:  ros2 param set /ackermann_controller rear_steering true
//
// Conventions: REP-103 (SI units, x forward, y left, z up, CCW-positive yaw). Not covered by a REP:
// cmd_vel / Twist usage. An Ackermann vehicle cannot rotate on the spot: with linear.x ~ 0 the
// angular.z only pre-steers the wheels (as if driving at steer_ref_speed).
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "ackermann_bot_control/ackermann_kinematics.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace abc = ackermann_bot_control;

class AckermannControllerNode : public rclcpp::Node
{
public:
  AckermannControllerNode()
  : Node("ackermann_controller")
  {
    const abc::KinematicsParams d;
    declare_parameter("rear_steering", d.rear_steering);       // true = dual Ackermann
    declare_parameter("wheel_base", d.wheel_base);             // [m]
    declare_parameter("track", d.track);                       // [m] between wheel centres
    declare_parameter("wheel_radius", d.wheel_radius);         // [m]
    declare_parameter("max_steer", d.max_steer);               // [rad], joint limit is 0.6
    declare_parameter("max_speed", d.max_speed);               // [m/s]
    declare_parameter("max_accel", d.max_accel);               // [m/s^2]
    declare_parameter("max_decel", d.max_decel);               // [m/s^2]
    declare_parameter("steer_ref_speed", d.steer_ref_speed);   // [m/s]
    declare_parameter("cmd_timeout", 1.0);                     // [s] stop if no cmd_vel
    declare_parameter("rate", 50.0);                           // [Hz]
    declare_parameter("gz_namespace", std::string("/vehicle_blue"));

    abc::KinematicsParams p;
    p.rear_steering = get_parameter("rear_steering").as_bool();
    p.wheel_base = get_parameter("wheel_base").as_double();
    p.track = get_parameter("track").as_double();
    p.wheel_radius = get_parameter("wheel_radius").as_double();
    p.max_steer = get_parameter("max_steer").as_double();
    p.max_speed = get_parameter("max_speed").as_double();
    p.max_accel = get_parameter("max_accel").as_double();
    p.max_decel = get_parameter("max_decel").as_double();
    p.steer_ref_speed = get_parameter("steer_ref_speed").as_double();
    kin_.set_params(p);
    timeout_ = get_parameter("cmd_timeout").as_double();

    std::string ns = get_parameter("gz_namespace").as_string();
    while (!ns.empty() && ns.back() == '/') {
      ns.pop_back();
    }
    for (std::size_t i = 0; i < abc::kNumWheels; ++i) {
      const std::string name = abc::kWheelNames[i];
      steer_pub_[i] = create_publisher<std_msgs::msg::Float64>(ns + "/steering/" + name + "/cmd_pos", 10);
      wheel_pub_[i] = create_publisher<std_msgs::msg::Float64>(ns + "/wheel/" + name + "/cmd_vel", 10);
    }

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        v_cmd_ = msg->linear.x;
        w_cmd_ = msg->angular.z;
        last_cmd_ = get_clock()->now();
      });

    // node clock, so it follows /clock when use_sim_time is true
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / get_parameter("rate").as_double()),
      [this]() {tick();});

    param_cb_ = add_on_set_parameters_callback(
      std::bind(&AckermannControllerNode::on_parameters, this, std::placeholders::_1));
    log_mode();
  }

private:
  void log_mode()
  {
    const auto & p = kin_.params();
    RCLCPP_INFO(
      get_logger(), "%s: max curvature %.2f 1/m -> min turning radius %.2f m",
      p.rear_steering ? "DUAL Ackermann (rear wheels steer)" : "FRONT Ackermann",
      kin_.kappa_max(), 1.0 / kin_.kappa_max());
  }

  rcl_interfaces::msg::SetParametersResult on_parameters(const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    abc::KinematicsParams p = kin_.params();
    bool changed = false;
    double timeout = timeout_;
    for (const auto & prm : params) {
      const std::string & n = prm.get_name();
      if (n == "rear_steering") {
        p.rear_steering = prm.as_bool();
        changed = true;
      } else if (n == "cmd_timeout") {
        timeout = prm.as_double();
      } else if (n == "wheel_base" || n == "track" || n == "wheel_radius" || n == "max_steer" ||
        n == "max_speed" || n == "max_accel" || n == "max_decel" || n == "steer_ref_speed")
      {
        const double v = prm.as_double();
        if (!(v > 0.0)) {
          result.successful = false;
          result.reason = n + " must be > 0";
          return result;
        }
        if (n == "wheel_base") {p.wheel_base = v;}
        if (n == "track") {p.track = v;}
        if (n == "wheel_radius") {p.wheel_radius = v;}
        if (n == "max_steer") {
          if (v >= M_PI / 2.0) {
            result.successful = false;
            result.reason = "max_steer must be < pi/2";
            return result;
          }
          p.max_steer = v;
        }
        if (n == "max_speed") {p.max_speed = v;}
        if (n == "max_accel") {p.max_accel = v;}
        if (n == "max_decel") {p.max_decel = v;}
        if (n == "steer_ref_speed") {p.steer_ref_speed = v;}
        changed = true;
      }
    }
    timeout_ = timeout;
    if (changed) {
      kin_.set_params(p);
      log_mode();
    }
    return result;
  }

  void tick()
  {
    const rclcpp::Time now = get_clock()->now();
    if (!last_tick_) {
      last_tick_ = now;
      return;
    }
    const double dt = (now - *last_tick_).seconds();
    last_tick_ = now;
    if (dt <= 0.0) {     // simulation paused
      return;
    }
    const double age = last_cmd_ ? (now - *last_cmd_).seconds() :
      std::numeric_limits<double>::infinity();

    const auto out = kin_.update(v_cmd_, w_cmd_, dt, age, timeout_);
    for (std::size_t i = 0; i < abc::kNumWheels; ++i) {
      std_msgs::msg::Float64 steer;
      steer.data = out[i].steer;
      steer_pub_[i]->publish(steer);
      std_msgs::msg::Float64 speed;
      speed.data = out[i].speed;
      wheel_pub_[i]->publish(speed);
    }
  }

  abc::AckermannKinematics kin_;
  double timeout_{1.0};
  double v_cmd_{0.0};
  double w_cmd_{0.0};
  std::optional<rclcpp::Time> last_cmd_;
  std::optional<rclcpp::Time> last_tick_;

  std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, abc::kNumWheels> steer_pub_;
  std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, abc::kNumWheels> wheel_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AckermannControllerNode>());
  rclcpp::shutdown();
  return 0;
}
