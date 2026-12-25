#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

#include "r550_simulation/firmware_model.hpp"

namespace
{

using r550_simulation::FirmwareModel;
using r550_simulation::Velocity;

/// Runs the model, resending `command` every period as the host does.
Velocity run(FirmwareModel & model, const Velocity & command, int periods, int start = 0)
{
  Velocity target;
  for (int i = start; i < start + periods; ++i) {
    model.command(command, i * 0.01);
    target = model.step(i * 0.01);
  }
  return target;
}

TEST(FirmwareModel, RampsToTheTargetInHalfASecond)
{
  FirmwareModel model;
  const Velocity command{.vx_m_s = 0.5};
  EXPECT_LT(run(model, command, 49).vx_m_s, 0.5);
  EXPECT_NEAR(run(model, command, 2, 49).vx_m_s, 0.5, 1e-9);
}

TEST(FirmwareModel, StrafesLeftAndSpinsCounterClockwise)
{
  FirmwareModel strafe;
  run(strafe, {.vy_m_s = 0.2}, 200);
  EXPECT_NEAR(strafe.measured().vy_m_s, 0.2, 1e-9);
  EXPECT_GT(strafe.odometry().y_m, 0.3);
  EXPECT_NEAR(strafe.odometry().x_m, 0.0, 1e-3);

  FirmwareModel spin;
  run(spin, {.wz_rad_s = 1.0}, 100);
  EXPECT_NEAR(spin.odometry().yaw_rad, 0.9, 0.02);
  for (const auto count : spin.odometry().counts) {
    EXPECT_GT(count, 0);
  }
}

TEST(FirmwareModel, StopsWhenCommandsTimeOut)
{
  FirmwareModel model;
  run(model, {.vx_m_s = 0.5}, 100);
  // The last command was sent at 0.99 s.
  for (int i = 100; i < 149; ++i) {
    EXPECT_NEAR(model.step(i * 0.01).vx_m_s, 0.5, 1e-9) << i;
  }
  for (int i = 149; i < 180; ++i) {
    model.step(i * 0.01);
  }
  EXPECT_DOUBLE_EQ(model.measured().vx_m_s, 0.0);
  EXPECT_EQ(model.state(), r550_base::MotionState::kIdle);
}

TEST(FirmwareModel, DoesNotMoveWithTheSwitchOff)
{
  FirmwareModel model;
  model.set_enabled(false);
  EXPECT_DOUBLE_EQ(run(model, {.vx_m_s = 0.5}, 100).vx_m_s, 0.0);
  EXPECT_DOUBLE_EQ(model.odometry().x_m, 0.0);
  EXPECT_EQ(model.state(), r550_base::MotionState::kSwitchOff);
}

TEST(FirmwareModel, LimitsAllWheelsTogether)
{
  FirmwareModel model;
  const Velocity target = run(model, {.vx_m_s = 2.0, .vy_m_s = 1.0}, 400);
  for (const double wheel : r550_simulation::inverse(target)) {
    EXPECT_LE(std::abs(wheel), 1.0 + 1e-9);
  }
  EXPECT_NEAR(target.vy_m_s / target.vx_m_s, 0.5, 1e-9);
}

TEST(FirmwareModel, IntegratesTheMeasuredVelocity)
{
  FirmwareModel model;
  for (int i = 0; i < 100; ++i) {
    model.step(i * 0.01, Velocity{.vx_m_s = 0.1});
  }
  EXPECT_NEAR(model.odometry().x_m, 0.1, 1e-4);
}

}  // namespace
