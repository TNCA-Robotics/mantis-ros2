/**
 * @file mantis_kinematics_plugin.hpp
 * @brief 声明基于 Mantis SDK C ABI 的 MoveIt 三关节运动学插件。
 * @details 插件为实例化的 J1~J3 串联组提供 base_link 到 tool_0 的正逆运动学，并在初始化时交叉核对 SDK 模型、URDF 几何、关节方向和限位。
 *
 * @brief Declares the MoveIt three-joint kinematics plugin backed by the Mantis SDK C ABI.
 * @details The plugin provides base_link-to-tool_0 forward and inverse kinematics for an instance-prefixed J1~J3 serial group and cross-checks the SDK model, URDF geometry, joint directions, and limits during initialization.
 */

#pragma once

#include <array>
#include <moveit/kinematics_base/kinematics_base.h>

namespace mantis_kinematics_plugin
{
/**
 * @class MantisKinematicsPlugin
 * @brief 将 Mantis 解析运动学接入 MoveIt KinematicsBase。
 * @details 运行期 FK 与 IK 全部调用 `libmantis_kinematics` C ABI；IK 枚举全部解析解，按与种子的有限位实际角差排序，并可应用一致性窗口和 MoveIt 回调过滤。
 * @note 公共关节向量顺序固定为 J1、J2、J3，角度单位为 rad；位置单位为 m，Link3 与插入量配置单位为 mm。
 *
 * @brief Integrates Mantis analytical kinematics with MoveIt KinematicsBase.
 * @details Runtime FK and IK calls use the `libmantis_kinematics` C ABI exclusively. IK enumerates all analytical solutions, orders them by bounded physical angular distance from the seed, and optionally applies consistency windows and a MoveIt callback filter.
 * @note Public joint vectors are always ordered J1, J2, J3 with angles in rad; positions are in m, while Link3 and insertion configuration values are in mm.
 */
class MantisKinematicsPlugin : public kinematics::KinematicsBase
{
public:
  /// 保留 KinematicsBase 的其他 getPositionIK 重载。<br> Keeps the other KinematicsBase getPositionIK overloads visible.
  using KinematicsBase::getPositionIK;
  /// 保留 KinematicsBase 的其他 searchPositionIK 重载。<br> Keeps the other KinematicsBase searchPositionIK overloads visible.
  using KinematicsBase::searchPositionIK;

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
  bool initialize(const rclcpp::Node::SharedPtr &, const moveit::core::RobotModel &,
                  const std::string &, const std::string &, const std::vector<std::string> &, double) override;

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
  bool supportsGroup(const moveit::core::JointModelGroup *, std::string * = nullptr) const override;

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
  bool getPositionFK(const std::vector<std::string> &, const std::vector<double> &,
                     std::vector<geometry_msgs::msg::Pose> &) const override;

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
  bool getPositionIK(const geometry_msgs::msg::Pose &, const std::vector<double> &, std::vector<double> &,
                     moveit_msgs::msg::MoveItErrorCodes &, const kinematics::KinematicsQueryOptions & = {}) const override;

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
  bool searchPositionIK(const geometry_msgs::msg::Pose &, const std::vector<double> &, double,
                        std::vector<double> &, moveit_msgs::msg::MoveItErrorCodes &,
                        const kinematics::KinematicsQueryOptions & = {}) const override;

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
  bool searchPositionIK(const geometry_msgs::msg::Pose &, const std::vector<double> &, double,
                        const std::vector<double> &, std::vector<double> &, moveit_msgs::msg::MoveItErrorCodes &,
                        const kinematics::KinematicsQueryOptions & = {}) const override;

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
  bool searchPositionIK(const geometry_msgs::msg::Pose &, const std::vector<double> &, double,
                        std::vector<double> &, const IKCallbackFn &, moveit_msgs::msg::MoveItErrorCodes &,
                        const kinematics::KinematicsQueryOptions & = {}) const override;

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
  bool searchPositionIK(const geometry_msgs::msg::Pose &, const std::vector<double> &, double,
                        const std::vector<double> &, std::vector<double> &, const IKCallbackFn &,
                        moveit_msgs::msg::MoveItErrorCodes &, const kinematics::KinematicsQueryOptions & = {}) const override;
  /// 返回插件关节名称顺序（J1~J3）。<br> Returns the plugin joint-name order (J1~J3).
  const std::vector<std::string> & getJointNames() const override {return joints_;}

  /// 返回插件末端连杆名称列表（仅实例 tool_0）。<br> Returns the tip-link list (instance tool_0 only).
  const std::vector<std::string> & getLinkNames() const override {return links_;}

private:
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
  bool solve(const geometry_msgs::msg::Pose &, const std::vector<double> &, double,
             const std::vector<double> &, std::vector<double> &, const IKCallbackFn &,
             moveit_msgs::msg::MoveItErrorCodes &, const kinematics::KinematicsQueryOptions &) const;

  /**
   * @brief 校验关节向量维度、有限性和初始化后的有效限位。
   * @param joints J1~J3 候选角度。
   * @return 三个值均有限且位于闭区间限位内时返回 true。
   *
   * @brief Validates joint-vector size, finiteness, and initialized effective bounds.
   * @param joints Candidate angles for J1~J3.
   * @return true when all three values are finite and inside their closed bounds.
   */
  bool valid_joints(const std::vector<double> &) const;
  uint32_t link3_{0};                         ///< SDK Link3 型号长度，单位为 mm。<br> SDK Link3 model length in mm.
  double link3_insertion_mm_{0.0};            ///< Link3 管子插入量，单位为 mm。<br> Link3 tube insertion in mm.
  bool initialized_{false};                   ///< 全部模型交叉校验是否成功。<br> Whether all model cross-checks succeeded.
  bool position_only_{false};                 ///< 是否忽略目标姿态，仅约束 TCP 位置。<br> Whether target orientation is ignored and only TCP position is constrained.
  std::vector<std::string> joints_;           ///< 实例化 J1~J3 名称。<br> Instance-prefixed names for J1~J3.
  std::vector<std::string> links_;            ///< 受支持的末端连杆列表。<br> Supported tip-link list.
  std::array<double, 3> lower_{};              ///< URDF 与 SDK 交集后的关节下限，单位为 rad。<br> Joint lower bounds from the URDF/SDK intersection in rad.
  std::array<double, 3> upper_{};              ///< URDF 与 SDK 交集后的关节上限，单位为 rad。<br> Joint upper bounds from the URDF/SDK intersection in rad.
};
}
