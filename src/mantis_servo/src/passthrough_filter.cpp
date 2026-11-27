/**
 * @file passthrough_filter.cpp
 * @brief 实现供 MoveIt Servo 使用的有限值透传平滑插件。
 * @details 官方 Servo 计算器只负责速度和安全缩放；Ruckig 连续性由 Mantis 参考层统一管理，因此本插件只验证三维向量结构与有限性。
 *
 * @brief Implements the finite-value pass-through smoothing plugin used by MoveIt Servo.
 * @details The official Servo calculator supplies velocity and safety scaling, while the Mantis reference layer centrally manages Ruckig continuity; this plugin therefore validates only vector shape and finiteness.
 */

#include <algorithm>
#include <cmath>
#include <moveit/online_signal_smoothing/smoothing_base_class.h>
#include <pluginlib/class_list_macros.hpp>

namespace mantis_servo
{
/**
 * @class PassthroughFilter
 * @brief 不改变数值、只拒绝维度或有限性错误的 Servo 平滑插件。
 *
 * @brief Servo smoothing plugin that leaves values unchanged and rejects only size or finiteness errors.
 */
class PassthroughFilter : public online_signal_smoothing::SmoothingBaseClass
{
public:
  /**
   * @brief 记录期望向量维度并要求三关节配置。
   * @param node Servo 节点；透传插件不使用。
   * @param model 机器人模型；透传插件不使用。
   * @param size 命令向量维度。
   * @return size 等于 3 时返回 true。
   *
   * @brief Records the expected vector size and requires a three-joint configuration.
   * @param node Servo node; unused by the pass-through plugin.
   * @param model Robot model; unused by the pass-through plugin.
   * @param size Command-vector dimension.
   * @return true when size equals 3.
   */
  bool initialize(rclcpp::Node::SharedPtr, moveit::core::RobotModelConstPtr, size_t size) override
  {size_ = size; return size == 3;}
  /**
   * @brief 验证输入后原样保留速度值。
   * @param values 待验证的三关节速度向量。
   * @return 维度匹配且全部值有限时返回 true。
   *
   * @brief Validates input while preserving velocity values unchanged.
   * @param values Three-joint velocity vector to validate.
   * @return true when the size matches and every value is finite.
   */
  bool doSmoothing(std::vector<double> & values) override {return valid(values);}
  /**
   * @brief 验证重置值而不保存额外滤波状态。
   * @param values 待验证的三关节值。
   * @return 维度匹配且全部值有限时返回 true。
   *
   * @brief Validates reset values without storing additional filter state.
   * @param values Three-joint values to validate.
   * @return true when the size matches and every value is finite.
   */
  bool reset(const std::vector<double> & values) override {return valid(values);}
private:
  /**
   * @brief 检查向量维度和全部元素有限性。
   * @param values 待检查向量。
   * @return 满足初始化维度且无 NaN/Inf 时返回 true。
   *
   * @brief Checks vector size and finiteness of every element.
   * @param values Vector to inspect.
   * @return true when it matches the initialized size and contains no NaN or infinity.
   */
  bool valid(const std::vector<double> & values) const
  {return values.size() == size_ && std::all_of(values.begin(), values.end(), [](double x) {return std::isfinite(x);});}
  size_t size_{};  ///< initialize() 记录的期望向量维度。<br> Expected vector size recorded by initialize().
};
}
PLUGINLIB_EXPORT_CLASS(mantis_servo::PassthroughFilter, online_signal_smoothing::SmoothingBaseClass)
