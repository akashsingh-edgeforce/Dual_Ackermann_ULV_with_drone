// Four-wheel-drive Ackermann kinematics (no ROS dependency, unit tested).
//
//   rear_steering = false : front Ackermann. Only the front wheels steer, rear wheels stay straight.
//   rear_steering = true  : dual Ackermann. Rear wheels steer opposite to the front wheels
//                           (opposite-phase 4-wheel steering), turn centre on the line x = 0
//                           through base_link, so the minimum turning radius is much smaller.
//
// All four wheels are always driven, each with its own speed.
//
// Everything is expressed with the path curvature  kappa = angular.z / linear.x  [1/m]  of
// base_link, which fixes every steering angle independent of the speed.
// Conventions (REP-103): SI units, x forward, y left, z up, counter-clockwise positive yaw,
// steering angle positive = turn left, wheel speed positive = rolling forward.
#ifndef ACKERMANN_BOT_CONTROL__ACKERMANN_KINEMATICS_HPP_
#define ACKERMANN_BOT_CONTROL__ACKERMANN_KINEMATICS_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace ackermann_bot_control
{

enum Wheel : std::size_t { FRONT_LEFT = 0, FRONT_RIGHT = 1, REAR_LEFT = 2, REAR_RIGHT = 3 };
constexpr std::size_t kNumWheels = 4;
constexpr std::array<const char *, kNumWheels> kWheelNames = {
  "front_left", "front_right", "rear_left", "rear_right"};

constexpr double kVEps = 0.01;   // [m/s]   below this the vehicle counts as stopped
constexpr double kWEps = 1e-3;   // [rad/s] below this angular.z counts as zero

struct KinematicsParams
{
  double wheel_base{0.60};        // [m]
  double track{0.42};             // [m] between wheel centres (kingpins are in the wheel plane)
  double wheel_radius{0.14};      // [m]
  double max_steer{0.58};         // [rad] per wheel (the joints stop at 0.6)
  double max_speed{1.0};          // [m/s]
  double max_accel{1.5};          // [m/s^2]
  double max_decel{3.0};          // [m/s^2]
  double steer_ref_speed{0.5};    // [m/s] angular.z only pre-steers, as if driving at this speed
  bool rear_steering{false};      // true = dual Ackermann
};

struct WheelGeometry
{
  double angle{0.0};   // steering angle [rad]
  double ratio{1.0};   // wheel ground speed / v
};

struct WheelCommand
{
  double steer{0.0};   // steering angle [rad]
  double speed{0.0};   // wheel spin speed [rad/s]
};

class AckermannKinematics
{
public:
  explicit AckermannKinematics(const KinematicsParams & p = KinematicsParams()) : p_(p)
  {
    update_limits();
  }

  const KinematicsParams & params() const {return p_;}

  // Replaces the parameters; keeps speed and curvature state.
  void set_params(const KinematicsParams & p)
  {
    p_ = p;
    update_limits();
  }

  double speed() const {return v_;}
  double kappa() const {return kappa_;}
  double kappa_max() const {return kappa_max_;}

  std::array<std::pair<double, double>, kNumWheels> wheel_positions() const
  {
    const double hl = p_.wheel_base / 2.0;
    const double ht = p_.track / 2.0;
    return {{{hl, ht}, {hl, -ht}, {-hl, ht}, {-hl, -ht}}};
  }

  // Steering angle and speed ratio of every wheel for a curvature kappa.
  //
  // Rigid body with speed v and yaw rate w = kappa*v at base_link. base_link moves sideways by
  // vy_c: 0 for dual Ackermann (turn centre on x = 0), kappa*v*L/2 for front-only (turn centre on
  // the rear axle, so the rear wheels have no sideways motion). A wheel at (x, y) moves with
  // vx = v - w*y, vy = vy_c + w*x and is steered along that direction.
  std::array<WheelGeometry, kNumWheels> geometry(double kappa) const
  {
    const double half_l = p_.wheel_base / 2.0;
    const auto pos = wheel_positions();
    std::array<WheelGeometry, kNumWheels> out;
    for (std::size_t i = 0; i < kNumWheels; ++i) {
      const double x = pos[i].first;
      const double y = pos[i].second;
      const double ax = 1.0 - kappa * y;
      const double ay = (p_.rear_steering ? 0.0 : kappa * half_l) + kappa * x;
      double ratio = std::hypot(ax, ay);
      double angle;
      if (ax >= 0.0) {
        angle = std::atan2(ay, ax);
      } else {                       // the wheel runs backwards: steer the other way round
        angle = std::atan2(-ay, -ax);
        ratio = -ratio;
      }
      out[i] = {angle, ratio};
    }
    return out;
  }

  double max_wheel_angle(double kappa) const
  {
    double m = 0.0;
    for (const auto & g : geometry(kappa)) {
      m = std::max(m, std::fabs(g.angle));
    }
    return m;
  }

  // Largest |kappa| for which no wheel exceeds max_steer (bisection).
  void update_limits()
  {
    double lo = 0.0;
    double hi = 2.0 / p_.track * 0.999;   // the inner wheel reaches 90 deg at 2/track
    if (max_wheel_angle(hi) <= p_.max_steer) {
      kappa_max_ = hi;
    } else {
      for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (max_wheel_angle(mid) > p_.max_steer) {
          hi = mid;
        } else {
          lo = mid;
        }
      }
      kappa_max_ = lo;
    }
    kappa_ = clamp(kappa_, -kappa_max_, kappa_max_);
  }

  // One control step. cmd_age: seconds since the last cmd_vel, after `timeout` the vehicle stops
  // (the steering is held). timeout <= 0 disables this: the last command stays active.
  std::array<WheelCommand, kNumWheels> update(
    double v_cmd, double w_cmd, double dt, double cmd_age = 0.0, double timeout = 1.0)
  {
    if (timeout > 0.0 && cmd_age > timeout) {
      v_cmd = 0.0;
      w_cmd = 0.0;
    }
    v_cmd = clamp(v_cmd, -p_.max_speed, p_.max_speed);

    double v_goal = 0.0;
    if (std::fabs(v_cmd) > kVEps) {                 // driving
      kappa_ = clamp(w_cmd / v_cmd, -kappa_max_, kappa_max_);
      v_goal = v_cmd;
    } else if (std::fabs(w_cmd) > kWEps) {          // stopped: only pre-steer
      kappa_ = clamp(w_cmd / p_.steer_ref_speed, -kappa_max_, kappa_max_);
    }                                               // else: stopped, keep the steering

    const bool speeding_up = std::fabs(v_goal) >= std::fabs(v_) && v_goal * v_ >= 0.0;
    const double rate = speeding_up ? p_.max_accel : p_.max_decel;
    v_ += clamp(v_goal - v_, -rate * dt, rate * dt);

    std::array<WheelCommand, kNumWheels> out;
    const auto geo = geometry(kappa_);
    for (std::size_t i = 0; i < kNumWheels; ++i) {
      out[i] = {geo[i].angle, v_ * geo[i].ratio / p_.wheel_radius};
    }
    return out;
  }

private:
  static double clamp(double x, double lo, double hi) {return std::max(lo, std::min(hi, x));}

  KinematicsParams p_;
  double v_{0.0};          // ramped forward speed of base_link [m/s]
  double kappa_{0.0};      // current path curvature [1/m]
  double kappa_max_{0.0};
};

}  // namespace ackermann_bot_control

#endif  // ACKERMANN_BOT_CONTROL__ACKERMANN_KINEMATICS_HPP_
