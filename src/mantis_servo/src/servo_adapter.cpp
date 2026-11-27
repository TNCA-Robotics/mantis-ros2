/**
 * @file servo_adapter.cpp
 * @brief 实现对 MoveIt Servo 官方计算路径的受控适配器。
 * @details 本文件只负责从显式参考状态得到安全缩放后的瞬时速度，参考积分、制动轨迹和场景路径验证由上层 Reference 与 ReferenceNode 完成。
 *
 * @brief Implements the controlled adapter for the official MoveIt Servo calculation path.
 * @details This file only derives a safety-scaled instantaneous velocity from an explicit reference state; upper-layer Reference and ReferenceNode components perform reference integration, braking trajectories, and planning-scene path validation.
 */

#include "mantis_servo/servo_adapter.hpp"

#include <Eigen/SVD>

namespace mantis_servo
{
/**
 * @brief 构造并校验三关节 Servo 计算适配器。
 * @details 要求末端为配置的 TCP、启用逆 Jacobian、发布周期为 20 ms 且奇异性阈值对称；构造后关闭官方订阅和运行期控制服务，由外层参考节点独占输入管理。
 * @param node 拥有参数、日志和 ROS 接口的参考控制节点。
 * @param parameters 已校验的 MoveIt Servo 参数。
 * @param scene 提供机器人模型与规划场景的监视器。
 * @throws std::invalid_argument Servo 组、末端、计算模式、周期或奇异性配置不满足约束时抛出。
 *
 * @brief Constructs and validates the three-joint Servo calculation adapter.
 * @details The configured TCP must be the tip, inverse-Jacobian mode must be enabled, the publish period must be 20 ms, and singularity thresholds must be symmetric. Official subscriptions and runtime control services are disabled after construction so the outer reference node exclusively manages inputs.
 * @param node Reference-control node that owns parameters, logging, and ROS interfaces.
 * @param parameters Validated MoveIt Servo parameters.
 * @param scene Monitor that provides the robot model and planning scene.
 * @throws std::invalid_argument Thrown when the Servo group, tip, calculation mode, period, or singularity configuration violates the constraints.
 */
ServoAdapter::ServoAdapter(const rclcpp::Node::SharedPtr & node,
  const moveit_servo::ServoParameters::SharedConstPtr & parameters,
  const planning_scene_monitor::PlanningSceneMonitorPtr & scene)
: ServoCalcs(node, parameters, scene)
{
  if (num_joints_ != 3 || joint_model_group_->getLinkModelNames().back() != parameters->ee_frame_name ||
    !use_inv_jacobian_ || std::abs(parameters->publish_period - 0.02) > 1e-9 ||
    parameters->leaving_singularity_threshold_multiplier != 1.)
  {throw std::invalid_argument("Servo requires a 3-joint TCP group, inverse Jacobian mode, 0.02 s period, and symmetric singularity threshold");}
  // 公共输入由会话节点校验，固定配置不能经官方旁路服务或订阅修改。
  twist_stamped_sub_.reset(); joint_cmd_sub_.reset(); collision_velocity_scale_sub_.reset();
  drift_dimensions_server_.reset(); control_dimensions_server_.reset(); reset_servo_status_.reset();
  drift_dimensions_ = {false, false, false, true, true, true};
  control_dimensions_ = {true, true, true, false, false, false};
}

/**
 * @brief 计算一次经过官方 Servo 安全缩放的三关节速度。
 * @details 使用传入参考状态作为唯一计算起点；关节空间命令调用 jointServoCalcs，笛卡尔线速度命令调用 cartesianServoCalcs。检测到不可逆位置 Jacobian 时返回零速度并保留 HALT_FOR_SINGULARITY 状态。
 * @param reference 当前已提交的三关节参考 RobotState。
 * @param space 命令所在的关节空间或笛卡尔空间。
 * @param command 三维关节速度或基座/TCP 线速度命令，单位分别为 rad/s 或 m/s。
 * @param collision_scale 规划场景碰撞检查给出的速度比例，范围为 [0, 1]。
 * @param velocity 输出三关节速度，单位为 rad/s；失败时保持为零。
 * @return 生成结构有效的三关节输出或安全识别奇异性时返回 true；输入或官方输出无效时返回 false。
 *
 * @brief Computes one three-joint velocity sample after official Servo safety scaling.
 * @details The supplied reference state is the sole calculation origin. Joint-space commands use jointServoCalcs, while Cartesian linear-velocity commands use cartesianServoCalcs. A non-invertible positional Jacobian produces zero velocity and retains HALT_FOR_SINGULARITY status.
 * @param reference Current committed three-joint reference RobotState.
 * @param space Joint or Cartesian command space.
 * @param command Three-dimensional joint velocity or base/TCP linear-velocity command, in rad/s or m/s respectively.
 * @param collision_scale Velocity scale from planning-scene collision checking, in [0, 1].
 * @param velocity Output joint velocities in rad/s; remains zero on failure.
 * @return true when a structurally valid three-joint output is produced or a singularity is safely identified; false for invalid input or official output.
 */
bool ServoAdapter::evaluate(const moveit::core::RobotState & reference, Space space,
  const Vector & command, double collision_scale, Joints & velocity)
{
  velocity = {};
  status_ = moveit_servo::StatusCode::NO_WARNING;
  if (!command.allFinite() || !std::isfinite(collision_scale) || collision_scale < 0 || collision_scale > 1) {return false;}
  // 参考状态显式按值注入；官方奇异性前瞻会修改其局部 RobotState，因此不能共享外层对象。
  *current_state_ = reference;
  current_state_->update();
  original_joint_state_.name = joint_model_group_->getActiveJointModelNames();
  reference.copyJointGroupPositions(joint_model_group_, original_joint_state_.position);
  original_joint_state_.velocity.assign(3, 0.);
  internal_joint_state_ = original_joint_state_;
  resetLowPassFilters(original_joint_state_);
  collision_velocity_scale_ = collision_scale;
  tf_moveit_to_ee_frame_ = current_state_->getGlobalLinkTransform(parameters_->planning_frame).inverse() *
    current_state_->getGlobalLinkTransform(parameters_->ee_frame_name);
  tf_moveit_to_robot_cmd_frame_ = Eigen::Isometry3d::Identity();
  trajectory_msgs::msg::JointTrajectory output;
  bool success;
  if (space == Space::cartesian) {
    const Jacobian j = current_state_->getJacobian(joint_model_group_).topRows<3>();
    const Eigen::JacobiSVD<Jacobian> svd(j);
    if (!j.allFinite() || svd.singularValues().minCoeff() < 1e-7) {
      status_ = moveit_servo::StatusCode::HALT_FOR_SINGULARITY;
      return true;
    }
    geometry_msgs::msg::TwistStamped message;
    message.header.frame_id = parameters_->planning_frame;
    message.twist.linear.x = command.x(); message.twist.linear.y = command.y(); message.twist.linear.z = command.z();
    success = cartesianServoCalcs(message, output);
  } else {
    control_msgs::msg::JointJog message;
    message.joint_names = original_joint_state_.name;
    message.velocities = {command.x(), command.y(), command.z()};
    success = jointServoCalcs(message, output);
  }
  if (!success || output.points.size() != 1 || output.points[0].velocities.size() != 3) {return false;}
  for (size_t i = 0; i < 3; ++i) {
    velocity[i] = output.points[0].velocities[i];
    if (!std::isfinite(velocity[i])) {velocity = {}; return false;}
  }
  return true;
}
}
