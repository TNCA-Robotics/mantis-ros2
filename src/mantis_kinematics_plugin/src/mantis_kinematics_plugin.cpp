/**
 * @file mantis_kinematics_plugin.cpp
 * @brief 实现基于 Mantis SDK C ABI 的 MoveIt 三关节运动学插件。
 * @details 初始化阶段交叉核对 URDF 与 SDK 模型，运行阶段使用解析 C ABI 计算 FK 和全部 IK 候选，并按 MoveIt 查询约束筛选结果。
 *
 * @brief Implements the MoveIt three-joint kinematics plugin backed by the Mantis SDK C ABI.
 * @details Initialization cross-checks the URDF and SDK models; runtime calls the analytical C ABI for FK and all IK candidates, then filters results according to MoveIt query constraints.
 */

#include "mantis_kinematics_plugin/mantis_kinematics_plugin.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>

#include <Eigen/Geometry>
#include <mantis/kinematics.h>
#include <moveit/robot_model/revolute_joint_model.h>
#include <moveit/robot_state/robot_state.h>
#include <pluginlib/class_list_macros.hpp>

namespace mantis_kinematics_plugin
{
namespace
{
using Error = moveit_msgs::msg::MoveItErrorCodes;
using Pose = geometry_msgs::msg::Pose;

Eigen::Isometry3d transform(const MantisKinematicsPose & pose)
{
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  for (size_t i = 0; i < 3; ++i) {
    result.translation()[i] = pose.position[i];
    for (size_t j = 0; j < 3; ++j) {result.linear()(i, j) = pose.rotation[i * 3 + j];}
  }
  return result;
}

Pose message(const Eigen::Isometry3d & transform)
{
  Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();
  const Eigen::Quaterniond q(transform.linear());
  pose.orientation.x = q.x(); pose.orientation.y = q.y();
  pose.orientation.z = q.z(); pose.orientation.w = q.w();
  return pose;
}
}

/**
 * @brief 初始化并验证实例化的三关节运动学组。
 * @details 读取组参数中的 Link3、插入量、实例前缀和可选 position_only_ik，验证 C ABI 版本、base_link/tool_0、关节类型与限位，并用四个探针姿态交叉核对 URDF 和 SDK FK。
 * @param node 提供参数与日志的 ROS 节点。
 * @param model 当前 MoveIt 机器人模型。
 * @param group 目标关节组名称。
 * @param base 运动学基座连杆名称，必须为实例 base_link。
 * @param tips 末端连杆列表，必须只包含实例 tool_0。
 * @param resolution 搜索离散分辨率；解析插件保存该值但不进行冗余关节离散化。
 * @return 所有配置、模型和探针校验成功时返回 true，否则记录错误并返回 false。
 *
 * @brief Initializes and validates the instance-prefixed three-joint kinematics group.
 * @details Reads Link3, insertion, instance prefix, and optional position_only_ik group parameters; validates the C ABI version, base_link/tool_0, joint types, and bounds; then cross-checks URDF and SDK FK with four probe configurations.
 * @param node ROS node providing parameters and logging.
 * @param model Current MoveIt robot model.
 * @param group Target joint-group name.
 * @param base Kinematics base-link name, which must be the instance base_link.
 * @param tips Tip-link list, which must contain only the instance tool_0.
 * @param resolution Search discretization resolution; the analytical plugin stores it but performs no redundant-joint discretization.
 * @return true when every configuration, model, and probe check succeeds; otherwise logs the error and returns false.
 */
bool MantisKinematicsPlugin::initialize(
  const rclcpp::Node::SharedPtr & node, const moveit::core::RobotModel & model,
  const std::string & group, const std::string & base, const std::vector<std::string> & tips, double resolution)
{
  initialized_ = false;
  node_ = node;
  storeValues(model, group, base, tips, resolution);
  try {
    const auto parameter = "robot_description_kinematics." + group + ".";
    // 型号必须由启动配置显式传入，不通过连杆尺寸猜测 profile。
    const int link3 = node->get_parameter(parameter + "link3").as_int();
    const auto prefix = node->get_parameter(parameter + "prefix").as_string();
    position_only_ = node->has_parameter(parameter + "position_only_ik") &&
      node->get_parameter(parameter + "position_only_ik").as_bool();
    if (mantis_kinematics_abi_version() != MANTIS_KINEMATICS_ABI_VERSION ||
      (link3 != 140 && link3 != 200) || mantis_kinematics_model_status(link3) != MANTIS_KINEMATICS_OK ||
      base != prefix + "base_link" || tips != std::vector<std::string>{prefix + "tool_0"})
    {throw std::runtime_error("Kinematics ABI, model, or base_link/tool_0 mismatch");}
    link3_ = link3;
    link3_insertion_mm_ = node->get_parameter(parameter + "link3_insertion_mm").as_double();
    joints_ = {prefix + "joint_1", prefix + "joint_2", prefix + "joint_3"};
    links_ = tips;
    const auto * jmg = model.getJointModelGroup(group);
    if (!supportsGroup(jmg)) {throw std::runtime_error("Kinematics group must be a 3-joint serial chain from joint_1 to joint_3");}
    MantisKinematicsJointLimits limits{};
    if (mantis_kinematics_joint_limits(link3_, &limits) != MANTIS_KINEMATICS_OK) {return false;}
    for (size_t i = 0; i < 3; ++i) {
      const auto * joint = model.getJointModel(joints_[i]);
      const auto & bounds = joint->getVariableBounds().front();
      if (!bounds.position_bounded_ || bounds.min_position_ < limits.lower[i] - 1e-9 ||
        bounds.max_position_ > limits.upper[i] + 1e-9)
      {throw std::runtime_error("Model joint limits exceed SDK profile bounds");}
      lower_[i] = std::max(bounds.min_position_, limits.lower[i]);
      upper_[i] = std::min(bounds.max_position_, limits.upper[i]);
    }
    // 只在初始化时用 MoveIt 模型核对 SDK profile，运行期 FK/IK 全部调用 C ABI。
    moveit::core::RobotState state(moveit::core::RobotModelConstPtr(&model, [](const auto *) {}));
    state.setToDefaultValues();
    for (size_t probe = 0; probe < 4; ++probe) {
      std::array<double, 3> q{};
      for (size_t i = 0; i < 3; ++i) {q[i] = std::clamp(probe == i + 1 ? 0.2 : 0.0, lower_[i], upper_[i]);}
      state.setJointGroupPositions(jmg, q.data());
      state.update();
      MantisKinematicsPose sdk_pose{};
      if (mantis_kinematics_fk_with_insertion(link3_, link3_insertion_mm_, q.data(), &sdk_pose) != MANTIS_KINEMATICS_OK) {return false;}
      const Eigen::Isometry3d actual = state.getGlobalLinkTransform(base).inverse() * state.getGlobalLinkTransform(tips.front());
      if (!actual.matrix().isApprox(transform(sdk_pose).matrix(), 1e-8)) {
        throw std::runtime_error("URDF geometry or joint direction does not match SDK profile");
      }
    }
    initialized_ = true;
    RCLCPP_INFO(node->get_logger(), "Mantis %u mm kinematics: %s", link3_, position_only_ ? "position-only IK" : "pose consistency check");
    return true;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "Mantis kinematics initialization failed: %s", e.what());
    return false;
  }
}

/**
 * @brief 判断关节组是否为当前实例受支持的 J1~J3 串联链。
 * @param group 待检查的 MoveIt 关节组，可为空。
 * @param error 可选错误说明输出。
 * @return 组恰含三个非 mimic 单变量旋转关节且名称顺序匹配时返回 true。
 *
 * @brief Reports whether a joint group is the supported J1~J3 serial chain for this instance.
 * @param group MoveIt joint group to inspect; may be null.
 * @param error Optional error-description output.
 * @return true when the group contains exactly three non-mimic, single-variable revolute joints in the expected name order.
 */
bool MantisKinematicsPlugin::supportsGroup(const moveit::core::JointModelGroup * group, std::string * error) const
{
  bool valid = group && group->isChain() && group->getVariableCount() == 3 && group->getActiveJointModelNames() == joints_;
  if (valid) {
    for (const auto * joint : group->getActiveJointModels()) {
      valid = valid && joint->getType() == moveit::core::JointModel::REVOLUTE && joint->getVariableCount() == 1 && !joint->getMimic();
    }
  }
  if (!valid && error) {*error = "Only supports the 3-joint serial chain (joint_1 to joint_3) for the current instance";}
  return valid;
}

/**
 * @brief 校验关节向量维度、有限性和初始化后的有效限位。
 * @param joints J1~J3 候选角度。
 * @return 三个值均有限且位于闭区间限位内时返回 true。
 *
 * @brief Validates joint-vector size, finiteness, and initialized effective bounds.
 * @param joints Candidate angles for J1~J3.
 * @return true when all three values are finite and inside their closed bounds.
 */
bool MantisKinematicsPlugin::valid_joints(const std::vector<double> & q) const
{
  if (q.size() != 3) {return false;}
  for (size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(q[i]) || q[i] < lower_[i] || q[i] > upper_[i]) {return false;}
  }
  return true;
}

/**
 * @brief 计算请求连杆的正运动学位姿。
 * @param links 请求的连杆名称；仅支持实例 base_link 和 tool_0，可重复或为空。
 * @param joints J1~J3 角度，单位为 rad。
 * @param poses 按 links 顺序输出位姿；失败时保持调用前内容不变。
 * @return 插件已初始化、关节有效且全部连杆受支持时返回 true。
 *
 * @brief Computes forward-kinematics poses for the requested links.
 * @param links Requested link names; only the instance base_link and tool_0 are supported, with duplicates or an empty list allowed.
 * @param joints J1~J3 angles in rad.
 * @param poses Output poses in links order; unchanged on failure.
 * @return true when the plugin is initialized, joints are valid, and every requested link is supported.
 */
bool MantisKinematicsPlugin::getPositionFK(
  const std::vector<std::string> & names, const std::vector<double> & q, std::vector<Pose> & poses) const
{
  if (!initialized_ || !valid_joints(q)) {return false;}
  for (const auto & name : names) {if (name != base_frame_ && name != links_.front()) {return false;}}
  MantisKinematicsPose result{};
  if (mantis_kinematics_fk_with_insertion(link3_, link3_insertion_mm_, q.data(), &result) != MANTIS_KINEMATICS_OK) {return false;}
  std::vector<Pose> output;
  for (const auto & name : names) {
    output.push_back(message(name == base_frame_ ? Eigen::Isometry3d::Identity() : transform(result)));
  }
  poses = std::move(output);
  return true;
}

/**
 * @brief 统一执行全部 IK 重载的解析候选筛选流程。
 * @param pose 目标 tool_0 位姿。
 * @param seed J1~J3 种子角。
 * @param timeout 搜索超时，单位为 s。
 * @param consistency 可选逐关节一致性窗口。
 * @param solution 输出被接受的解。
 * @param callback 可选 MoveIt 候选过滤回调。
 * @param error 输出 MoveIt 错误码。
 * @param options 查询离散化选项。
 * @return 找到满足全部条件的候选时返回 true。
 *
 * @brief Executes the shared analytical-candidate filtering path for every IK overload.
 * @param pose Target tool_0 pose.
 * @param seed Seed angles for J1~J3.
 * @param timeout Search timeout in s.
 * @param consistency Optional per-joint consistency windows.
 * @param solution Output accepted solution.
 * @param callback Optional MoveIt candidate-filter callback.
 * @param error Output MoveIt error code.
 * @param options Query discretization options.
 * @return true when a candidate satisfying every condition is found.
 */
bool MantisKinematicsPlugin::solve(
  const Pose & pose, const std::vector<double> & seed, double timeout, const std::vector<double> & consistency,
  std::vector<double> & solution, const IKCallbackFn & callback, Error & error,
  const kinematics::KinematicsQueryOptions & options) const
{
  error.val = Error::NO_IK_SOLUTION;
  if (!initialized_) {error.val = Error::FAILURE; return false;}
  if (!valid_joints(seed)) {error.val = Error::INVALID_ROBOT_STATE; return false;}
  const double xyz[3] = {pose.position.x, pose.position.y, pose.position.z};
  Eigen::Quaterniond orientation(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  if (!std::all_of(xyz, xyz + 3, [](double v) {return std::isfinite(v);}) ||
    !std::isfinite(timeout) || timeout < 0 ||
    options.discretization_method != kinematics::DiscretizationMethods::NO_DISCRETIZATION ||
    (!consistency.empty() && (consistency.size() != 3 ||
    !std::all_of(consistency.begin(), consistency.end(), [](double v) {return std::isfinite(v) && v >= 0;}))) ||
    (!position_only_ && (!orientation.coeffs().allFinite() || std::abs(orientation.norm() - 1.0) > 1e-6)))
  {error.val = Error::INVALID_GOAL_CONSTRAINTS; return false;}
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
  MantisKinematicsIkSolutions candidates{};
  if (mantis_kinematics_ik_all_with_insertion(link3_, link3_insertion_mm_, xyz, &candidates) != MANTIS_KINEMATICS_OK) {return false;}
  std::array<unsigned, MANTIS_KINEMATICS_MAX_IK_SOLUTIONS> order{};
  std::iota(order.begin(), order.end(), 0);
  const auto distance = [&](unsigned i) {
      double sum = 0;
      for (size_t j = 0; j < 3; ++j) {sum += std::pow(candidates.joints[i][j] - seed[j], 2);}
      return sum;
    };
  // 有限位关节按实际角差排序，不跨越 ±pi 端点绕回。
  std::stable_sort(order.begin(), order.begin() + candidates.count, [&](unsigned a, unsigned b) {return distance(a) < distance(b);});
  for (size_t n = 0; n < candidates.count; ++n) {
    if (timeout > 0 && std::chrono::steady_clock::now() >= end) {error.val = Error::TIMED_OUT; return false;}
    const auto * q = candidates.joints[order[n]];
    std::vector<double> candidate(q, q + 3);
    if (!valid_joints(candidate)) {continue;}
    bool consistent = true;
    for (size_t i = 0; i < consistency.size(); ++i) {consistent &= std::abs(q[i] - seed[i]) <= consistency[i];}
    if (!consistent) {continue;}
    if (!position_only_) {
      MantisKinematicsPose actual{};
      if (mantis_kinematics_fk_with_insertion(link3_, link3_insertion_mm_, q, &actual) != MANTIS_KINEMATICS_OK ||
        orientation.angularDistance(Eigen::Quaterniond(transform(actual).linear())) > 1e-5) {continue;}
    }
    error.val = Error::SUCCESS;
    if (callback) {callback(pose, candidate, error);}
    if (timeout > 0 && std::chrono::steady_clock::now() >= end) {error.val = Error::TIMED_OUT; return false;}
    if (error.val == Error::SUCCESS) {solution = std::move(candidate); return true;}
  }
  return false;
}

/**
 * @brief 返回目标位姿最接近种子的解析逆解。
 * @param pose base_link 坐标系下的目标 tool_0 位姿，位置单位为 m。
 * @param seed J1~J3 种子角，单位为 rad。
 * @param solution 输出选择的 J1~J3 解。
 * @param error 输出 MoveIt 错误码。
 * @param options 查询选项；仅支持 NO_DISCRETIZATION。
 * @return 找到满足限位与姿态约束的解时返回 true。
 *
 * @brief Returns the analytical inverse solution nearest to the seed for a target pose.
 * @param pose Target tool_0 pose in the base_link frame, with position in m.
 * @param seed Seed angles for J1~J3 in rad.
 * @param solution Output selected J1~J3 solution.
 * @param error Output MoveIt error code.
 * @param options Query options; only NO_DISCRETIZATION is supported.
 * @return true when a solution satisfying bounds and orientation constraints is found.
 */
bool MantisKinematicsPlugin::getPositionIK(const Pose & pose, const std::vector<double> & seed,
  std::vector<double> & solution, Error & error, const kinematics::KinematicsQueryOptions & options) const
{return solve(pose, seed, 0, {}, solution, {}, error, options);}

/**
 * @brief 在超时窗口内搜索最接近种子的解析逆解。
 * @param pose base_link 坐标系下的目标 tool_0 位姿。
 * @param seed J1~J3 种子角，单位为 rad。
 * @param timeout 搜索超时，单位为 s；0 表示不启用时钟截止检查。
 * @param solution 输出选择的 J1~J3 解。
 * @param error 输出 MoveIt 错误码。
 * @param options 查询选项；仅支持 NO_DISCRETIZATION。
 * @return 超时前找到有效解时返回 true。
 *
 * @brief Searches for the analytical inverse solution nearest to the seed within a timeout.
 * @param pose Target tool_0 pose in the base_link frame.
 * @param seed Seed angles for J1~J3 in rad.
 * @param timeout Search timeout in s; zero disables clock-deadline checks.
 * @param solution Output selected J1~J3 solution.
 * @param error Output MoveIt error code.
 * @param options Query options; only NO_DISCRETIZATION is supported.
 * @return true when a valid solution is found before timeout.
 */
bool MantisKinematicsPlugin::searchPositionIK(const Pose & pose, const std::vector<double> & seed, double timeout,
  std::vector<double> & solution, Error & error, const kinematics::KinematicsQueryOptions & options) const
{return solve(pose, seed, timeout, {}, solution, {}, error, options);}

/**
 * @brief 在逐关节一致性窗口和超时内搜索解析逆解。
 * @param pose base_link 坐标系下的目标 tool_0 位姿。
 * @param seed J1~J3 种子角，单位为 rad。
 * @param timeout 搜索超时，单位为 s。
 * @param consistency J1~J3 相对种子的最大绝对角差，单位为 rad；空数组表示不限制。
 * @param solution 输出选择的 J1~J3 解。
 * @param error 输出 MoveIt 错误码。
 * @param options 查询选项；仅支持 NO_DISCRETIZATION。
 * @return 超时前找到满足一致性窗口的有效解时返回 true。
 *
 * @brief Searches for an analytical inverse solution within per-joint consistency windows and a timeout.
 * @param pose Target tool_0 pose in the base_link frame.
 * @param seed Seed angles for J1~J3 in rad.
 * @param timeout Search timeout in s.
 * @param consistency Maximum absolute angular differences from the seed for J1~J3 in rad; an empty vector disables the restriction.
 * @param solution Output selected J1~J3 solution.
 * @param error Output MoveIt error code.
 * @param options Query options; only NO_DISCRETIZATION is supported.
 * @return true when a valid solution inside the consistency windows is found before timeout.
 */
bool MantisKinematicsPlugin::searchPositionIK(const Pose & pose, const std::vector<double> & seed, double timeout,
  const std::vector<double> & consistency, std::vector<double> & solution, Error & error,
  const kinematics::KinematicsQueryOptions & options) const
{return solve(pose, seed, timeout, consistency, solution, {}, error, options);}

/**
 * @brief 在超时内搜索并通过 MoveIt 回调过滤解析逆解。
 * @param pose base_link 坐标系下的目标 tool_0 位姿。
 * @param seed J1~J3 种子角，单位为 rad。
 * @param timeout 搜索超时，单位为 s。
 * @param solution 输出首个被回调接受的 J1~J3 解。
 * @param callback 对每个候选执行额外约束检查的 MoveIt 回调。
 * @param error 输出 MoveIt 错误码。
 * @param options 查询选项；仅支持 NO_DISCRETIZATION。
 * @return 超时前回调接受一个有效解时返回 true。
 *
 * @brief Searches within a timeout and filters analytical inverse solutions through a MoveIt callback.
 * @param pose Target tool_0 pose in the base_link frame.
 * @param seed Seed angles for J1~J3 in rad.
 * @param timeout Search timeout in s.
 * @param solution Output first J1~J3 solution accepted by the callback.
 * @param callback MoveIt callback that applies additional constraints to each candidate.
 * @param error Output MoveIt error code.
 * @param options Query options; only NO_DISCRETIZATION is supported.
 * @return true when the callback accepts a valid solution before timeout.
 */
bool MantisKinematicsPlugin::searchPositionIK(const Pose & pose, const std::vector<double> & seed, double timeout,
  std::vector<double> & solution, const IKCallbackFn & callback, Error & error,
  const kinematics::KinematicsQueryOptions & options) const
{return solve(pose, seed, timeout, {}, solution, callback, error, options);}

/**
 * @brief 在一致性窗口和超时内搜索并通过 MoveIt 回调过滤解析逆解。
 * @param pose base_link 坐标系下的目标 tool_0 位姿。
 * @param seed J1~J3 种子角，单位为 rad。
 * @param timeout 搜索超时，单位为 s。
 * @param consistency J1~J3 相对种子的最大绝对角差，单位为 rad。
 * @param solution 输出首个被回调接受的 J1~J3 解。
 * @param callback 对每个候选执行额外约束检查的 MoveIt 回调。
 * @param error 输出 MoveIt 错误码。
 * @param options 查询选项；仅支持 NO_DISCRETIZATION。
 * @return 超时前找到同时满足一致性窗口和回调约束的解时返回 true。
 *
 * @brief Searches within consistency windows and a timeout while filtering analytical inverse solutions through a MoveIt callback.
 * @param pose Target tool_0 pose in the base_link frame.
 * @param seed Seed angles for J1~J3 in rad.
 * @param timeout Search timeout in s.
 * @param consistency Maximum absolute angular differences from the seed for J1~J3 in rad.
 * @param solution Output first J1~J3 solution accepted by the callback.
 * @param callback MoveIt callback that applies additional constraints to each candidate.
 * @param error Output MoveIt error code.
 * @param options Query options; only NO_DISCRETIZATION is supported.
 * @return true when a solution satisfying both consistency windows and callback constraints is found before timeout.
 */
bool MantisKinematicsPlugin::searchPositionIK(const Pose & pose, const std::vector<double> & seed, double timeout,
  const std::vector<double> & consistency, std::vector<double> & solution, const IKCallbackFn & callback,
  Error & error, const kinematics::KinematicsQueryOptions & options) const
{return solve(pose, seed, timeout, consistency, solution, callback, error, options);}
}

PLUGINLIB_EXPORT_CLASS(mantis_kinematics_plugin::MantisKinematicsPlugin, kinematics::KinematicsBase)
