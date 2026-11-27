/**
 * @file measured_joint_state_broadcaster.cpp
 * @brief 实现以 hardwared 实测采样时间发布关节状态的广播器插件。
 * @details 插件复用标准 JointStateBroadcaster，只在四关节共享元数据有效且样本身份变化时发布，并把夹爪速度限制话题转发到硬件写入斜坡。
 *
 * @brief Implements a broadcaster plugin that publishes joint state at the hardwared measured-sample time.
 * @details The plugin reuses the standard JointStateBroadcaster, publishes only when shared four-joint metadata is valid and the sample identity changes, and forwards the gripper velocity-limit topic to the hardware write ramp.
 */

#include <cmath>
#include <joint_state_broadcaster/joint_state_broadcaster.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <std_msgs/msg/float64.hpp>

#include "mantis_hardware_interface/mantis_system.hpp"

namespace mantis_hardware_interface
{
/**
 * @class MeasuredJointStateBroadcaster
 * @brief 使用设备实测时间戳且去重发布快照的 JointStateBroadcaster。
 * @details `sample_mono_seconds` 仅用于样本身份去重，消息时间戳由无精度损失拆分的 `sample_time_sec` 和 `sample_time_nanosec` 重建；无效或重复快照不发布。
 *
 * @brief JointStateBroadcaster that deduplicates snapshots and uses the device's measured timestamp.
 * @details `sample_mono_seconds` is used only as the sample identity, while the message timestamp is reconstructed from precision-preserving `sample_time_sec` and `sample_time_nanosec` fields. Invalid or duplicate snapshots are not published.
 */
class MeasuredJointStateBroadcaster : public joint_state_broadcaster::JointStateBroadcaster
{
public:
  /**
   * @brief 激活广播器并建立夹爪速度限制订阅。
   * @param state 当前控制器生命周期状态。
   * @return 标准 JointStateBroadcaster 激活结果。
   * @note 每次激活重置样本去重身份；订阅只创建一次。
   *
   * @brief Activates the broadcaster and creates the gripper velocity-limit subscription.
   * @param state Current controller lifecycle state.
   * @return Activation result from the standard JointStateBroadcaster.
   * @note Each activation resets the deduplication identity; the subscription is created only once.
   */
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    last_sample_ = -1;
    if (!gripper_speed_sub_) {
      gripper_speed_sub_ = get_node()->create_subscription<std_msgs::msg::Float64>(
        "gripper_speed_limit", rclcpp::QoS(1),
        [](const std_msgs::msg::Float64::ConstSharedPtr msg) {
          set_gripper_max_speed(msg->data);
        });
    }
    return JointStateBroadcaster::on_activate(state);
  }

  /**
   * @brief 验证共享元数据并以实测系统时间发布一个唯一关节快照。
   * @param time 控制器管理器时间；发布时由设备采样时间替代。
   * @param period 当前控制周期，转交标准广播器。
   * @return 元数据无效或样本重复时返回 OK 且不发布，否则返回标准广播器结果。
   *
   * @brief Validates shared metadata and publishes one unique joint snapshot at measured system time.
   * @param time Controller-manager time; replaced by the device sample time for publication.
   * @param period Current control period forwarded to the standard broadcaster.
   * @return OK without publication for invalid metadata or a duplicate sample; otherwise the standard broadcaster result.
   */
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    double seconds = -1, nanoseconds = -1, sample = -1;
    bool valid = false;
    for (const auto & interface : state_interfaces_) {
      const auto & name = interface.get_interface_name();
      const auto value = interface.get_value();
      if (name == "state_valid") {
        if (value != 1.0) {return controller_interface::return_type::OK;}
        valid = true;
      } else if (name == "sample_time_sec") {seconds = value;}
      else if (name == "sample_time_nanosec") {nanoseconds = value;}
      else if (name == "sample_mono_seconds") {sample = value;}
    }
    if (!valid || !std::isfinite(seconds) || !std::isfinite(nanoseconds) || !std::isfinite(sample) ||
      seconds < 0 || seconds > 2147483647 || nanoseconds < 0 || nanoseconds >= 1e9 ||
      sample <= 0 || sample == last_sample_)
    {return controller_interface::return_type::OK;}
    last_sample_ = sample;
    return JointStateBroadcaster::update(
      rclcpp::Time(static_cast<int32_t>(seconds), static_cast<uint32_t>(nanoseconds), RCL_SYSTEM_TIME), period);
  }

private:
  double last_sample_{-1};  ///< 最近发布的单调样本身份，单位为 s。<br> Monotonic identity of the latest published sample in s.
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr gripper_speed_sub_;  ///< 夹爪斜坡速度限制订阅。<br> Subscription for the gripper ramp velocity limit.
};
}

PLUGINLIB_EXPORT_CLASS(mantis_hardware_interface::MeasuredJointStateBroadcaster, controller_interface::ControllerInterface)
