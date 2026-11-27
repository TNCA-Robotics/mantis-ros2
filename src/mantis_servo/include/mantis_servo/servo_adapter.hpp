/**
 * @file servo_adapter.hpp
 * @brief 声明对 MoveIt Servo 官方计算路径的受控适配器。
 * @details 适配器在调用线程中按给定参考状态计算三关节速度，不创建第二个积分线程，并禁用会绕过参考层状态机的动态输入入口。
 *
 * @brief Declares a controlled adapter for the official MoveIt Servo calculation path.
 * @details The adapter computes three-joint velocities from an explicit reference state on the calling thread, creates no second integration thread, and disables dynamic input paths that would bypass the reference-layer state machine.
 */

#pragma once

#include "mantis_servo/reference.hpp"
#include <moveit_servo/servo_calcs.h>

namespace mantis_servo
{
/**
 * @class ServoAdapter
 * @brief 复用 MoveIt Servo Humble 2.5 受保护计算接口的单线程适配器。
 * @details 每次计算显式注入参考 RobotState，并复用官方关节点动、笛卡尔点动、奇异性和碰撞速度缩放逻辑；Ruckig 连续性与最终路径验证由 Reference 层统一负责。
 * @note 对象由参考控制节点的互斥回调组串行调用，不提供内部并发保护。
 *
 * @brief Single-threaded adapter over the protected MoveIt Servo Humble 2.5 calculation interface.
 * @details Each evaluation explicitly injects a reference RobotState and reuses the official joint-jog, Cartesian-jog, singularity, and collision-velocity-scaling logic. The Reference layer remains responsible for Ruckig continuity and final path validation.
 * @note The reference-control node calls the object serially from a mutually exclusive callback group; the object provides no internal concurrency protection.
 */
class ServoAdapter : private moveit_servo::ServoCalcs
{
public:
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
  ServoAdapter(const rclcpp::Node::SharedPtr &, const moveit_servo::ServoParameters::SharedConstPtr &,
    const planning_scene_monitor::PlanningSceneMonitorPtr &);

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
  bool evaluate(const moveit::core::RobotState & reference, Space space, const Vector & command,
    double collision_scale, Joints & velocity);

  /// 返回最近一次计算的 MoveIt Servo 状态码。<br> Returns the MoveIt Servo status code from the latest evaluation.
  int status() const {return static_cast<int>(status_);}
};
}
