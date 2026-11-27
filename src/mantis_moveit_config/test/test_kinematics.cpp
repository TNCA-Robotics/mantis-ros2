#include <gtest/gtest.h>
#include <fstream>
#include <random>
#include <thread>
#include <Eigen/Geometry>
#include <mantis/kinematics.h>
#include <mantis_kinematics_plugin/mantis_kinematics_plugin.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <pluginlib/class_loader.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

namespace
{
using Plugin = mantis_kinematics_plugin::MantisKinematicsPlugin;
using Error = moveit_msgs::msg::MoveItErrorCodes;
using Pose = geometry_msgs::msg::Pose;

std::string read_file(const char * variable)
{
  std::ifstream input(std::getenv(variable));
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

class KinematicsTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp_initialized) {rclcpp::init(0, nullptr); rclcpp_initialized = true;}
    prefix = std::getenv("MANTIS_TEST_PREFIX");
    link3 = std::stoi(std::getenv("MANTIS_TEST_LINK3"));
    insertion = std::stod(std::getenv("MANTIS_TEST_INSERTION"));
    const auto urdf = urdf::parseURDF(read_file("MANTIS_TEST_URDF"));
    auto srdf = std::make_shared<srdf::Model>();
    ASSERT_TRUE(srdf->initString(*urdf, read_file("MANTIS_TEST_SRDF")));
    model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    group = model->getJointModelGroup(prefix + "arm");
    node = rclcpp::Node::make_shared("kinematics_test");
    node->declare_parameter("robot_description_kinematics." + prefix + "arm.link3", link3);
    node->declare_parameter("robot_description_kinematics." + prefix + "arm.link3_insertion_mm", insertion);
    node->declare_parameter("robot_description_kinematics." + prefix + "arm.prefix", prefix);
    node->declare_parameter("robot_description_kinematics." + prefix + "arm.position_only_ik", false);
    ASSERT_TRUE(initialize(plugin));
  }

  bool initialize(Plugin & solver)
  {return solver.initialize(node, *model, prefix + "arm", prefix + "base_link", {prefix + "tool_0"}, 0.005);}

  Pose fk(const std::vector<double> & q)
  {
    std::vector<Pose> poses;
    EXPECT_TRUE(plugin.getPositionFK({prefix + "tool_0"}, q, poses));
    return poses.at(0);
  }

  inline static bool rclcpp_initialized{false};
  std::string prefix;
  int link3;
  double insertion;
  moveit::core::RobotModelPtr model;
  const moveit::core::JointModelGroup * group{};
  rclcpp::Node::SharedPtr node;
  Plugin plugin;
};

TEST_F(KinematicsTest, FkMatchesRobotModelAndIkRoundTrip)
{
  std::mt19937 random(27);
  MantisKinematicsJointLimits limits{};
  ASSERT_EQ(mantis_kinematics_joint_limits(link3, &limits), 0u);
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  for (unsigned sample = 0; sample < 60; ++sample) {
    std::vector<double> q;
    for (size_t i = 0; i < 3; ++i) {q.push_back(std::uniform_real_distribution<double>(limits.lower[i], limits.upper[i])(random));}
    const auto actual = fk(q);
    state.setJointGroupPositions(group, q);
    state.update();
    const Eigen::Isometry3d expected = state.getGlobalLinkTransform(prefix + "base_link").inverse() * state.getGlobalLinkTransform(prefix + "tool_0");
    EXPECT_NEAR(actual.position.x, expected.translation().x(), 1e-10);
    EXPECT_NEAR(actual.position.y, expected.translation().y(), 1e-10);
    EXPECT_NEAR(actual.position.z, expected.translation().z(), 1e-10);
    Eigen::Quaterniond rotation(actual.orientation.w, actual.orientation.x, actual.orientation.y, actual.orientation.z);
    EXPECT_NEAR(rotation.angularDistance(Eigen::Quaterniond(expected.linear())), 0, 1e-10);
    std::vector<double> result;
    Error error;
    ASSERT_TRUE(plugin.getPositionIK(actual, q, result, error));
    EXPECT_EQ(error.val, Error::SUCCESS);
    for (size_t i = 0; i < 3; ++i) {EXPECT_NEAR(result[i], q[i], 1e-8);}
  }
}

TEST_F(KinematicsTest, PositionOnlyIsExplicitAndStrictPoseRejectsUnreachableOrientation)
{
  const std::vector<double> seed{0.2, 0.1, 1.4};
  auto pose = fk(seed);
  Eigen::Quaterniond orientation(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  orientation = orientation * Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX());
  pose.orientation.w = orientation.w(); pose.orientation.x = orientation.x();
  pose.orientation.y = orientation.y(); pose.orientation.z = orientation.z();
  std::vector<double> result{99};
  Error error;
  EXPECT_FALSE(plugin.getPositionIK(pose, seed, result, error));
  EXPECT_EQ(error.val, Error::NO_IK_SOLUTION);
  EXPECT_EQ(result, std::vector<double>{99});
  node->set_parameter(rclcpp::Parameter("robot_description_kinematics." + prefix + "arm.position_only_ik", true));
  Plugin position;
  ASSERT_TRUE(initialize(position));
  EXPECT_TRUE(position.getPositionIK(pose, seed, result, error));
}

TEST_F(KinematicsTest, CallbackConsistencyTimeoutAndInvalidInputs)
{
  const std::vector<double> seed{0.2, 0.1, 1.4};
  const auto pose = fk(seed);
  std::vector<double> solution;
  Error error;
  unsigned callbacks = 0;
  const auto reject = [&](const auto &, const auto &, auto & code) {++callbacks; code.val = Error::GOAL_IN_COLLISION;};
  EXPECT_FALSE(plugin.searchPositionIK(pose, seed, 0.05, solution, reject, error));
  EXPECT_GT(callbacks, 0u);
  const auto slow = [](const auto &, const auto &, auto &) {std::this_thread::sleep_for(std::chrono::milliseconds(5));};
  EXPECT_FALSE(plugin.searchPositionIK(pose, seed, 0.001, solution, slow, error));
  EXPECT_EQ(error.val, Error::TIMED_OUT);
  EXPECT_FALSE(plugin.searchPositionIK(pose, {0.3, 0.1, 1.4}, 0.05, {0.01, 0.01, 0.01}, solution, error));
  EXPECT_FALSE(plugin.getPositionIK(pose, {0, 0}, solution, error));
  EXPECT_EQ(error.val, Error::INVALID_ROBOT_STATE);
  auto distant = pose;
  distant.position.x = 10;
  EXPECT_FALSE(plugin.getPositionIK(distant, seed, solution, error));
  EXPECT_EQ(error.val, Error::NO_IK_SOLUTION);
  auto invalid = pose;
  invalid.orientation.w = 3;
  EXPECT_FALSE(plugin.getPositionIK(invalid, seed, solution, error));
  EXPECT_EQ(error.val, Error::INVALID_GOAL_CONSTRAINTS);
  std::vector<Pose> poses;
  EXPECT_FALSE(plugin.getPositionFK({prefix + "tcp"}, seed, poses));
}

TEST_F(KinematicsTest, NearestSeedAndCallbackSelectSdkBranches)
{
  node->set_parameter(rclcpp::Parameter("robot_description_kinematics." + prefix + "arm.position_only_ik", true));
  Plugin solver;
  ASSERT_TRUE(initialize(solver));
  const std::vector<double> seed{0.0, 0.0, 0.5};
  const auto pose = fk(seed);
  const double xyz[] = {pose.position.x, pose.position.y, pose.position.z};
  MantisKinematicsIkSolutions candidates{};
  ASSERT_EQ(mantis_kinematics_ik_all_with_insertion(link3, insertion, xyz, &candidates), 0u);
  ASSERT_GE(candidates.count, 2u);
  std::vector<double> result;
  Error error;
  double expected[3];
  ASSERT_EQ(mantis_kinematics_ik_with_insertion(link3, insertion, xyz, seed.data(), expected), 0u);
  ASSERT_TRUE(solver.getPositionIK(pose, seed, result, error));
  for (size_t i = 0; i < 3; ++i) {EXPECT_NEAR(result[i], expected[i], 1e-10);}
  unsigned calls = 0;
  const auto choose_second = [&](const auto &, const auto &, auto & code) {code.val = ++calls == 1 ? Error::GOAL_IN_COLLISION : Error::SUCCESS;};
  EXPECT_TRUE(solver.searchPositionIK(pose, seed, 0.05, result, choose_second, error));
  EXPECT_EQ(calls, 2u);
}

TEST_F(KinematicsTest, RejectsModelAndProfileMismatch)
{
  node->set_parameter(rclcpp::Parameter("robot_description_kinematics." + prefix + "arm.link3", link3 == 140 ? 200 : 140));
  Plugin wrong;
  EXPECT_FALSE(initialize(wrong));
  node->set_parameter(rclcpp::Parameter("robot_description_kinematics." + prefix + "arm.link3", link3));
  EXPECT_FALSE(wrong.initialize(node, *model, prefix + "arm", prefix + "base_link", {prefix + "tcp"}, 0.005));
  EXPECT_FALSE(plugin.supportsGroup(model->getJointModelGroup(prefix + "gripper")));
}

TEST_F(KinematicsTest, PluginlibLoadsAdapter)
{
  pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core", "kinematics::KinematicsBase");
  const auto solver = loader.createSharedInstance("mantis_kinematics_plugin/MantisKinematicsPlugin");
  EXPECT_TRUE(solver->initialize(node, *model, prefix + "arm", prefix + "base_link", {prefix + "tool_0"}, 0.005));
}

TEST_F(KinematicsTest, ReadyStateCollisionMatrix)
{
  EXPECT_EQ(group->getActiveJointModels().size(), 3u);
  EXPECT_EQ(model->getJointModelGroup(prefix + "gripper")->getActiveJointModels().size(), 1u);
  planning_scene::PlanningScene scene(model);
  auto & state = scene.getCurrentStateNonConst();
  state.setToDefaultValues();
  ASSERT_TRUE(state.setToDefaultValues(group, "ready"));
  collision_detection::CollisionRequest request;
  request.contacts = true;
  request.max_contacts = 100;
  const auto * gripper = model->getJointModelGroup(prefix + "gripper");
  for (const auto & pose : {"closed", "open"}) {
    ASSERT_TRUE(state.setToDefaultValues(gripper, pose));
    state.update();
    collision_detection::CollisionResult result;
    scene.checkSelfCollision(request, result);
    for (const auto & contact : result.contacts) {std::cerr << contact.first.first << " / " << contact.first.second << '\n';}
    EXPECT_FALSE(result.collision) << pose;
  }
  if (model->hasLinkModel(prefix + "gripper_a_base_link")) {
    // 现有 2.15 rad 端点的指根与底座接触仍由规划场景检查。
    state.setVariablePosition(prefix + "gripper_joint", 2.15);
    state.update();
    collision_detection::CollisionResult contact;
    scene.checkSelfCollision(request, contact);
    EXPECT_TRUE(contact.collision);
  }
}
}
