#include <gtest/gtest.h>

#include <cmath>

#include "ackermann_bot_control/ackermann_kinematics.hpp"

using namespace ackermann_bot_control;  // NOLINT

static std::array<WheelCommand, kNumWheels> run(AckermannKinematics & k, double v, double w, double t)
{
  std::array<WheelCommand, kNumWheels> o{};
  for (double s = 0; s < t; s += 0.02) {o = k.update(v, w, 0.02);}
  return o;
}

TEST(Kin, Straight)
{
  AckermannKinematics k;
  auto o = run(k, 0.5, 0.0, 2.0);
  for (auto & c : o) {
    EXPECT_NEAR(c.steer, 0.0, 1e-9);
    EXPECT_NEAR(c.speed, 0.5 / 0.14, 1e-6);
  }
}

TEST(Kin, FrontAckermannClosedForm)
{
  AckermannKinematics k;
  const double kappa = 0.5;
  auto o = run(k, 0.5, 0.25, 2.0);
  EXPECT_NEAR(o[REAR_LEFT].steer, 0.0, 1e-9);
  EXPECT_NEAR(o[REAR_RIGHT].steer, 0.0, 1e-9);
  EXPECT_NEAR(o[FRONT_LEFT].steer, std::atan2(kappa * 0.6, 1 - kappa * 0.21), 1e-9);
  EXPECT_NEAR(o[FRONT_RIGHT].steer, std::atan2(kappa * 0.6, 1 + kappa * 0.21), 1e-9);
  EXPECT_GT(o[FRONT_LEFT].steer, o[FRONT_RIGHT].steer);
}

TEST(Kin, DualRearOppositeFront)
{
  KinematicsParams p;
  p.rear_steering = true;
  AckermannKinematics k(p);
  auto o = run(k, 0.5, 0.25, 2.0);
  EXPECT_NEAR(o[REAR_LEFT].steer, -o[FRONT_LEFT].steer, 1e-9);
  EXPECT_NEAR(o[REAR_RIGHT].steer, -o[FRONT_RIGHT].steer, 1e-9);
}

TEST(Kin, NoSlip)
{
  for (bool rear : {false, true}) {
    KinematicsParams p;
    p.rear_steering = rear;
    AckermannKinematics k(p);
    const double kappa = 0.8;
    const auto g = k.geometry(kappa);
    const auto pos = k.wheel_positions();
    const double vyc = rear ? 0.0 : kappa * p.wheel_base / 2;
    for (std::size_t i = 0; i < kNumWheels; ++i) {
      const double vx = 1 - kappa * pos[i].second, vy = vyc + kappa * pos[i].first;
      EXPECT_NEAR(g[i].ratio * std::cos(g[i].angle), vx, 1e-9);
      EXPECT_NEAR(g[i].ratio * std::sin(g[i].angle), vy, 1e-9);
    }
  }
}

TEST(Kin, LimitsAndMinRadius)
{
  AckermannKinematics f;
  KinematicsParams p;
  p.rear_steering = true;
  AckermannKinematics d(p);
  EXPECT_LE(f.max_wheel_angle(f.kappa_max()), 0.58 + 1e-9);
  EXPECT_LE(d.max_wheel_angle(d.kappa_max()), 0.58 + 1e-9);
  EXPECT_NEAR(1.0 / f.kappa_max(), 1.13, 0.05);
  EXPECT_NEAR(1.0 / d.kappa_max(), 0.67, 0.05);
  auto o = run(f, 0.5, 100.0, 1.0);   // way over the limit is clamped
  for (auto & c : o) {EXPECT_LE(std::fabs(c.steer), 0.58 + 1e-9);}
}

TEST(Kin, RampAndTimeout)
{
  AckermannKinematics k;
  auto o = k.update(1.0, 0.0, 0.1);
  EXPECT_NEAR(o[0].speed * 0.14, 0.15, 1e-9);        // 1.5 m/s^2 * 0.1 s
  run(k, 1.0, 0.0, 2.0);
  EXPECT_NEAR(k.speed(), 1.0, 1e-9);
  for (int i = 0; i < 100; ++i) {k.update(1.0, 0.0, 0.02, 5.0, 1.0);}  // stale command
  EXPECT_NEAR(k.speed(), 0.0, 1e-9);
}

TEST(Kin, PreSteerAndHold)
{
  AckermannKinematics k;
  auto o = run(k, 0.0, 0.2, 0.5);
  EXPECT_GT(o[FRONT_LEFT].steer, 0.1);
  EXPECT_NEAR(o[FRONT_LEFT].speed, 0.0, 1e-9);
  const double a = o[FRONT_LEFT].steer;
  o = run(k, 0.0, 0.0, 0.5);                           // hold when stopped
  EXPECT_NEAR(o[FRONT_LEFT].steer, a, 1e-9);
}

TEST(Kin, ReverseAndMirror)
{
  AckermannKinematics k;
  auto o = run(k, -0.5, 0.0, 2.0);
  for (auto & c : o) {EXPECT_NEAR(c.speed, -0.5 / 0.14, 1e-6);}
  AckermannKinematics l, r;
  auto a = run(l, 0.5, 0.3, 2.0);
  auto b = run(r, 0.5, -0.3, 2.0);
  EXPECT_NEAR(a[FRONT_LEFT].steer, -b[FRONT_RIGHT].steer, 1e-9);
  EXPECT_NEAR(a[REAR_LEFT].speed, b[REAR_RIGHT].speed, 1e-9);
}

TEST(Kin, TimeoutZeroLatches)
{
  AckermannKinematics k;
  for (int i = 0; i < 500; ++i) {k.update(0.5, 0.0, 0.02, 100.0, 0.0);}
  EXPECT_NEAR(k.speed(), 0.5, 1e-9);
}