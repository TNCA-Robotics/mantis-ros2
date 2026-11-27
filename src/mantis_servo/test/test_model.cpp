#include <gtest/gtest.h>
#include <deque>
#include <Eigen/SVD>
#include "mantis_servo/servo_adapter.hpp"

using namespace mantis_servo;

TEST(Model, OfficialServoAndReferencePreserveTcpTranslationForEveryAxis)
{
  rclcpp::init(0, nullptr);
  const auto options = rclcpp::NodeOptions().arguments({"--ros-args", "--params-file", std::getenv("MANTIS_SERVO_MODEL_PARAMETERS")});
  auto node = rclcpp::Node::make_shared("servo_model_test", options);
  for (const auto & item : node->get_node_parameters_interface()->get_parameter_overrides()) {
    if (item.first.rfind("moveit_servo.", 0) != 0 && !node->has_parameter(item.first)) {node->declare_parameter(item.first, item.second);}
  }
  auto scene = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(node, "robot_description");
  ASSERT_TRUE(scene->getPlanningScene()); scene->startStateMonitor("test_reference_states");
  auto parameters = moveit_servo::ServoParameters::makeServoParameters(node); ASSERT_TRUE(parameters);
  ServoAdapter adapter(node, parameters, scene);
  const auto model = scene->getRobotModel();
  const auto group = model->getJointModelGroup(parameters->move_group_name);
  moveit::core::RobotState robot(model); robot.setToDefaultValues();
  const Kinematics fk = [&](const Joints & q, Eigen::Isometry3d & pose, Jacobian & j) {
    robot.setJointGroupPositions(group, q.data()); robot.update();
    pose = robot.getGlobalLinkTransform(parameters->planning_frame).inverse() * robot.getGlobalLinkTransform(parameters->ee_frame_name);
    j = robot.getJacobian(group).topRows<3>(); return true;
  };
  Limits limits;
  const auto names = group->getVariableNames();
  for (size_t i = 0; i < 3; ++i) {
    const auto & bound = model->getVariableBounds(names[i]);
    limits.lower[i] = bound.min_position_; limits.upper[i] = bound.max_position_;
  }
  const Joints home{0.2, -0.1, 2.3};
  for (int axis = 0; axis < 3; ++axis) {
    for (double sign : {-1., 1.}) {
      Reference reference(limits); reference.reset(home, Space::cartesian, fk);
      Eigen::Isometry3d origin, pose; Jacobian j; fk(home, origin, j);
      std::deque<Joints> delay(10, home); Joints actual = home;
      for (int tick = 0; tick < 180; ++tick) {
        Vector request = Vector::Zero(); if (tick < 100) {request[axis] = sign * 0.003;}
        fk(reference.state().position, pose, j);
        Joints velocity;
        ASSERT_TRUE(adapter.evaluate(robot, Space::cartesian, request, 1., velocity));
        const Vector mapped = j * Eigen::Map<Vector>(velocity.data());
        if (tick < 100) {EXPECT_NEAR(mapped[axis], request[axis], 1e-10);}
        if (tick % 5 == 0 || tick % 5 == 3) {actual = delay.front();}
        const auto previous = reference.state();
        ASSERT_NE(reference.step(mapped, actual, fk, [](const auto &) {return true;}), StepResult::frozen) << reference.reason();
        fk(reference.state().position, pose, j);
        Vector transverse = pose.translation() - origin.translation(); transverse[axis] = 0;
        EXPECT_LT(transverse.norm(), 1e-8);
        for (size_t i = 0; i < 3; ++i) {
          EXPECT_LE(std::abs(reference.state().velocity[i]), limits.velocity[i] + 1e-8);
          EXPECT_LE(std::abs(reference.state().acceleration[i] - previous.acceleration[i]), limits.jerk[i] * 0.02 + 1e-6);
        }
        delay.push_back(reference.state().position); delay.pop_front();
      }
      EXPECT_TRUE(reference.stopped());
      EXPECT_GT(sign * (pose.translation() - origin.translation())[axis], 0.004);
    }
  }
  // 在较高平移速度下，跟随正常时仍须连续推进并预留制动能力。
  Reference fast(limits); Joints measured{0.0311, 0.0288, 2.5823}; fast.reset(measured, Space::cartesian, fk);
  for (int tick = 0; tick < 100; ++tick) {
    Eigen::Isometry3d pose; Jacobian j; fk(fast.state().position, pose, j); Joints velocity;
    ASSERT_TRUE(adapter.evaluate(robot, Space::cartesian, Vector(0.02, 0., 0.), 1., velocity));
    if (tick % 5 == 0 || tick % 5 == 3) {measured = fast.state().position;}
    ASSERT_EQ(fast.step(j * Eigen::Map<Vector>(velocity.data()), measured, fk, [](const auto &) {return true;}), StepResult::advanced) << tick << " " << fast.reason();
  }
  // 官方碰撞缩放和关节限制仍作用于独立参考模型。
  Eigen::Isometry3d pose; Jacobian j; fk(home, pose, j); Joints velocity;
  ASSERT_TRUE(adapter.evaluate(robot, Space::joint, Vector(0.1, 0., 0.), 0.5, velocity));
  EXPECT_NEAR(velocity[0], 0.05, 1e-10);
  ASSERT_TRUE(adapter.evaluate(robot, Space::joint, Vector(0.1, 0., 0.), 0., velocity));
  EXPECT_EQ(velocity, Joints{});
  bool found_singularity = false;
  for (double shoulder = -1.4; shoulder < 1.5 && !found_singularity; shoulder += 0.1) {
    for (double elbow = -0.7; elbow < 3.1; elbow += 0.1) {
      fk({0.2, shoulder, elbow}, pose, j);
      const Eigen::JacobiSVD<Jacobian> svd(j);
      if (svd.singularValues().minCoeff() > 1e-6 && svd.singularValues().maxCoeff() / svd.singularValues().minCoeff() > 40) {
        ASSERT_TRUE(adapter.evaluate(robot, Space::cartesian, Vector(0.003, 0., 0.), 1., velocity));
        EXPECT_EQ(velocity, Joints{});
        EXPECT_EQ(adapter.status(), static_cast<int>(moveit_servo::StatusCode::HALT_FOR_SINGULARITY));
        found_singularity = true; break;
      }
    }
  }
  EXPECT_TRUE(found_singularity);
  auto near_limit = home; near_limit[0] = limits.upper[0] - 0.001; fk(near_limit, pose, j);
  ASSERT_TRUE(adapter.evaluate(robot, Space::joint, Vector(0.1, 0., 0.), 1., velocity));
  EXPECT_EQ(velocity, Joints{});
  rclcpp::shutdown();
}
