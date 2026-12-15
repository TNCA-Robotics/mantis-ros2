#include <gtest/gtest.h>
#include <deque>
#include <limits>
#include "mantis_servo/reference.hpp"

using namespace mantis_servo;
namespace
{
Limits limits()
{Limits l; l.lower.fill(-2); l.upper.fill(2); return l;}
bool kinematics(const Joints & q, Eigen::Isometry3d & pose, Jacobian & j)
{
  // 非线性且耦合的三轴测试模型，用于区分关节插值与 TCP 直线。
  pose = Eigen::Isometry3d::Identity();
  pose.translation() = Vector(0.3 * std::sin(q[0]), 0.3 * std::sin(q[1]) + 0.05 * std::sin(q[0]), 0.3 * std::sin(q[2]) + 0.05 * std::sin(q[1]));
  pose.linear() = Eigen::AngleAxisd(q[0] + q[1], Vector::UnitZ()).toRotationMatrix();
  j << 0.3 * std::cos(q[0]), 0., 0., 0.05 * std::cos(q[0]), 0.3 * std::cos(q[1]), 0., 0., 0.05 * std::cos(q[1]), 0.3 * std::cos(q[2]);
  return true;
}
bool clear(const std::vector<Joints> &) {return true;}
void dynamics(const ReferenceState & a, const ReferenceState & b)
{
  const auto l = limits();
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_LE(std::abs(b.velocity[i]), l.velocity[i] + 1e-8);
    EXPECT_LE(std::abs(b.acceleration[i]), l.acceleration[i] + 1e-8);
    EXPECT_LE(std::abs(b.acceleration[i] - a.acceleration[i]), l.jerk[i] * 0.02 + 1e-6);
  }
}
}

TEST(Reference, CartesianAxesPreserveLineAtFiftyHzWithTwentyHzFeedback)
{
  for (int axis = 0; axis < 3; ++axis) {
    for (double sign : {-1., 1.}) {
      Reference r(limits()); Joints actual{0.2, -0.1, 0.4}; r.reset(actual, Space::cartesian, kinematics);
      Eigen::Isometry3d origin, pose; Jacobian j; kinematics(actual, origin, j);
      std::deque<Joints> delay(8, actual); auto previous = r.state(); double displacement = 0;
      for (int tick = 0; tick < 300; ++tick) {
        Vector v = Vector::Zero(); if (tick < 150) {v[axis] = sign * 0.01;}
        if (tick % 5 == 0 || tick % 5 == 3) {actual = delay.front();}
        ASSERT_NE(r.step(v, actual, kinematics, clear), StepResult::frozen) << r.reason();
        dynamics(previous, r.state()); previous = r.state();
        kinematics(r.state().position, pose, j);
        Vector delta = pose.translation() - origin.translation(); displacement = delta[axis]; delta[axis] = 0;
        EXPECT_LT(delta.norm(), 1e-8);
        delay.push_back(r.state().position); delay.pop_front();
      }
      EXPECT_GT(sign * displacement, 0.02); EXPECT_TRUE(r.stopped());
    }
  }
}

TEST(Reference, ActualDisturbanceChangesSpeedButNeverReanchorsReference)
{
  Reference a(limits()), b(limits()); Joints actual{0.2, -0.1, 0.4};
  a.reset(actual, Space::cartesian, kinematics); b.reset(actual, Space::cartesian, kinematics);
  for (int tick = 0; tick < 150; ++tick) {
    const auto normal = a.state().position; auto disturbed = normal; disturbed[1] += 0.015;
    ASSERT_EQ(a.step(Vector(0.001, 0., 0.), normal, kinematics, clear), StepResult::advanced);
    ASSERT_EQ(b.step(Vector(0.001, 0., 0.), disturbed, kinematics, clear), StepResult::advanced);
    for (size_t i = 0; i < 3; ++i) {EXPECT_NEAR(a.state().position[i], b.state().position[i], 1e-12);}
  }
}

TEST(Reference, MicroMotionAccumulatesAcrossQuantizedMeasurements)
{
  Reference r(limits()); Joints actual{}; r.reset(actual, Space::joint, kinematics);
  for (int tick = 0; tick < 500; ++tick) {ASSERT_NE(r.step(Vector(0.0001, 0., 0.), actual, kinematics, clear), StepResult::frozen);}
  EXPECT_GT(r.state().position[0], 0.00099); EXPECT_LT(r.state().position[0], 0.00101);
}

TEST(Reference, StallReservesStopDistanceAndResumesOnlyFromStoredReference)
{
  for (Space space : {Space::joint, Space::cartesian}) {
    Reference r(limits()); Joints actual{}; r.reset(actual, space, kinematics); bool limited = false;
    for (int tick = 0; tick < 600; ++tick) {
      auto result = r.step(Vector(space == Space::joint ? 0.15 : 0.02, 0., 0.), actual, kinematics, clear);
      ASSERT_NE(result, StepResult::frozen) << tick << " " << r.reason();
      limited |= result == StepResult::braking || r.scale() < 0.5;
      EXPECT_LE(std::abs(r.state().position[0]), limits().joint_hard);
    }
    EXPECT_TRUE(limited);
  }
}

TEST(Reference, ReversalStopAndLimitKeepDynamics)
{
  Reference r(limits()); Joints actual{}; r.reset(actual, Space::joint, kinematics); auto previous = r.state();
  for (int tick = 0; tick < 400; ++tick) {
    Vector v(tick < 100 ? 0.1 : (tick < 200 ? -0.1 : 0.), 0., 0.);
    ASSERT_NE(r.step(v, actual, kinematics, clear), StepResult::frozen);
    dynamics(previous, r.state()); previous = r.state(); actual = r.state().position;
  }
  EXPECT_TRUE(r.stopped());
  const auto fixed = r.state().position;
  ASSERT_NE(r.step(Vector::Zero(), actual, kinematics, clear), StepResult::frozen);
  EXPECT_EQ(fixed, r.state().position);
  auto l = limits(); l.upper[0] = 0.03; Reference bounded(l); actual = {}; bounded.reset(actual, Space::joint, kinematics);
  for (int tick = 0; tick < 300; ++tick) {
    ASSERT_NE(bounded.step(Vector(0.1, 0., 0.), actual, kinematics, clear), StepResult::frozen);
    actual = bounded.state().position; EXPECT_LE(actual[0], 0.03);
  }
}

TEST(Reference, CollisionRejectionDoesNotCommitCandidateAndVerifiedBrakeIsUsed)
{
  Reference r(limits()); Joints actual{}; r.reset(actual, Space::joint, kinematics);
  for (int tick = 0; tick < 50; ++tick) {ASSERT_EQ(r.step(Vector(0.05, 0., 0.), actual, kinematics, clear), StepResult::advanced); actual = r.state().position;}
  auto previous = r.state(); int calls = 0;
  auto reject_candidate = [&](const auto &) {return ++calls > 1;};
  EXPECT_EQ(r.step(Vector(0.1, 0., 0.), actual, kinematics, reject_candidate), StepResult::braking);
  dynamics(previous, r.state());
  const auto before = r.state().position;
  EXPECT_EQ(r.step(Vector::Zero(), actual, kinematics, [](const auto &) {return false;}), StepResult::frozen);
  EXPECT_EQ(before, r.state().position);
}

TEST(Feedback, DuplicateSamplesNeverRefreshAgeOrConfirmStationarity)
{
  Feedback f; ASSERT_TRUE(f.accept({}, {}, 10., 10.01));
  for (int i = 1; i < 25; ++i) {EXPECT_FALSE(f.accept({}, {}, 10., 10. + i * 0.02));}
  EXPECT_EQ(f.samples(), 1u);
  EXPECT_FALSE(f.fresh(10.5, 0.4)); EXPECT_FALSE(f.stationary(10.2, 0.4));
  for (int i = 1; i <= 7; ++i) {EXPECT_TRUE(f.accept({}, {}, 11. + i * 0.05, 11.01 + i * 0.05));}
  EXPECT_TRUE(f.stationary(11.36, 0.25));
}

TEST(Feedback, MotionAndGapsRestartStationaryWindow)
{
  Feedback f;
  for (int i = 0; i < 10; ++i) {f.accept({0.01 * i, 0., 0.}, {}, 1. + i * 0.05, 1.01 + i * 0.05);}
  EXPECT_FALSE(f.stationary(1.46, 0.25));
  f.accept({0.09, 0., 0.}, {}, 2., 2.01); EXPECT_FALSE(f.stationary(2.01, 0.25));
  EXPECT_FALSE(f.accept({}, {}, 2.1, 2.));
}

TEST(Feedback, SingleTickQuantizationAndDiagnosticGapPreserveStationarity)
{
  Feedback f;
  ASSERT_TRUE(f.accept({0., 0., 0.}, {0., 0., 0.}, 10.00, 10.01));
  ASSERT_TRUE(f.accept({0., 0.0015, 0.}, {0., 0.075, 0.}, 10.02, 10.03));
  ASSERT_TRUE(f.accept({0., 0., 0.}, {0., -0.075, 0.}, 10.04, 10.05));
  // 1 Hz T1041 诊断帧期间约 240 ms 间隔不应清零静止确认窗口。
  ASSERT_TRUE(f.accept({0., 0.0015, 0.}, {0., 0.006, 0.}, 10.28, 10.29));
  ASSERT_TRUE(f.accept({0., 0., 0.}, {0., -0.03, 0.}, 10.33, 10.34));
  EXPECT_TRUE(f.stationary(10.35, 0.32));
}

TEST(Reference, InvalidInputCannotChangeState)
{
  auto l = limits(); l.jerk[1] = 0; EXPECT_THROW(Reference{l}, std::invalid_argument);
  Reference r(limits()); r.reset({}, Space::joint, kinematics); const auto q = r.state().position;
  EXPECT_EQ(r.step(Vector(std::numeric_limits<double>::quiet_NaN(), 0., 0.), {}, kinematics, clear), StepResult::frozen);
  EXPECT_EQ(q, r.state().position);
}

TEST(Reference, InitializationClampsSmallMeasuredLimitExcursions)
{
  Reference r(limits());
  ASSERT_NO_THROW(r.reset({2.10, -2.10, 0.}, Space::joint, kinematics));
  EXPECT_DOUBLE_EQ(r.state().position[0], 2.);
  EXPECT_DOUBLE_EQ(r.state().position[1], -2.);
  EXPECT_THROW(r.reset({2.30, 0., 0.}, Space::joint, kinematics), std::invalid_argument);
}
TEST(Reference, CanMoveAwayFromJointLimitWithoutBeingBlocked)
{
  auto l = limits();
  Reference r(l);
  // 起点位于下限边界外一点点（自动钳位到 -2.0），向正方向脱离限位必须立刻放行。
  ASSERT_NO_THROW(r.reset({-2.08, 0., 0.}, Space::joint, kinematics));
  EXPECT_DOUBLE_EQ(r.state().position[0], -2.);
  Joints actual = r.state().position;
  for (int tick = 0; tick < 30; ++tick) {
    ASSERT_EQ(r.step(Vector(0.1, 0., 0.), actual, kinematics, clear), StepResult::advanced) << r.reason();
    actual = r.state().position;
  }
  EXPECT_GT(r.state().position[0], -1.96);
}
TEST(Reference, StaticContactDoesNotFaultAnAlreadyStoppedReference)
{
  Reference r(limits()); r.reset({}, Space::joint, kinematics);
  EXPECT_EQ(r.step(Vector::Zero(), {}, kinematics, [](const auto &) {return false;}), StepResult::braking);
  EXPECT_TRUE(r.stopped());
}
TEST(Feedback, ConfiguredAgeAllowsSchedulingJitter)
{
  Feedback f; f.maximum_age = 1.5;
  EXPECT_TRUE(f.accept({}, {}, 10., 11.));
  EXPECT_TRUE(f.fresh(11.4, 1.5));
  EXPECT_FALSE(f.accept({}, {}, 10.1, 12.));
}
