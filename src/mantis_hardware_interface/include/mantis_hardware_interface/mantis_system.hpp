/**
 * @file mantis_system.hpp
 * @brief 声明连接 Mantis hardwared 的 ros2_control SystemInterface 插件。
 * @details 插件验证统一硬件身份，导出 J1~J3 与夹爪的状态/命令接口，管理独占控制会话、模式切换、单调时间有效期、HOLD 确认和故障恢复。
 *
 * @brief Declares the ros2_control SystemInterface plugin that connects to Mantis hardwared.
 * @details The plugin validates the shared hardware identity, exports state and command interfaces for J1~J3 and the gripper, and manages the exclusive control session, mode switching, monotonic deadlines, HOLD confirmation, and fault recovery.
 */

#pragma once

#include <array>
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>

#include <hardware_interface/system_interface.hpp>
#include <mantis/device.hpp>

namespace mantis_hardware_interface
{
/**
 * @brief 更新夹爪位置命令的进程内最大斜坡速度。
 * @details 有限输入会钳制到 [0, 2] rad/s；非有限输入被忽略。该原子值供广播器订阅回调与硬件写线程并发共享。
 * @param rad_per_sec 夹爪最大角速度，单位为 rad/s；0 表示冻结当前斜坡位置。
 *
 * @brief Updates the process-local maximum ramp velocity for gripper position commands.
 * @details A finite input is clamped to [0, 2] rad/s, while a non-finite input is ignored. The atomic value is shared concurrently by the broadcaster subscription callback and hardware write thread.
 * @param rad_per_sec Maximum gripper angular velocity in rad/s; zero freezes the current ramp position.
 */
void set_gripper_max_speed(double rad_per_sec);

/**
 * @class MantisSystem
 * @brief 将 hardwared 的安全设备状态机适配为 ros2_control 四关节系统。
 * @details J1~J3 同时支持 trajectory `position` 和 Servo `servo_position` 命令，夹爪仅支持 `position`；所有角度和速度分别使用 rad 与 rad/s。插件保持单个独占 hardwared 写会话，后台线程按 TTL 续期并监督控制周期，实时 read()/write() 只读取缓存和提交单槽目标。
 * @note ros2_control 按生命周期串行调用配置与模式切换回调；keepalive 工作线程仅通过原子量、条件变量和 submit_mutex_ 与控制循环协调。
 *
 * @brief Adapts the hardwared safety state machine as a four-joint ros2_control system.
 * @details J1~J3 support both trajectory `position` and Servo `servo_position` commands, while the gripper supports `position` only; angles and velocities use rad and rad/s respectively. The plugin owns one exclusive hardwared write session, renews its TTL and supervises control-cycle liveness in a worker thread, and limits real-time read()/write() to cached state access and single-slot target submission.
 * @note ros2_control serializes lifecycle and mode-switch callbacks; the keepalive worker coordinates with the control loop only through atomics, a condition variable, and submit_mutex_.
 */
class MantisSystem : public hardware_interface::SystemInterface
{
public:
  /**
   * @brief 停止后台续期并尽力将活动会话置于 HOLD 后释放资源。
   *
   * @brief Stops background renewal and best-effort places any active session in HOLD before releasing resources.
   */
  ~MantisSystem() override;

  /**
   * @brief 校验 ros2_control 硬件描述并初始化静态配置。
   * @details 要求四个指定关节、匹配的状态/命令接口、合法实例前缀、明确 Link3/夹爪/相机组合及有效的 TTL 和超时；相机支持 `orbbec_astra_stereo_s_u3` 与 `realsense_d405`。
   * @param info 由 URDF ros2_control 块解析的硬件信息。
   * @return 配置完整且接口一致时返回 SUCCESS，否则记录错误并返回 ERROR。
   *
   * @brief Validates the ros2_control hardware description and initializes static configuration.
   * @details Requires four named joints, matching state/command interfaces, a valid instance prefix, explicit Link3/gripper/camera selection, and valid TTLs and timeouts. Supported cameras are `orbbec_astra_stereo_s_u3` and `realsense_d405`.
   * @param info Hardware information parsed from the URDF ros2_control block.
   * @return SUCCESS when configuration is complete and interfaces match; otherwise logs the error and returns ERROR.
   */
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &) override;

  /**
   * @brief 连接 hardwared、核对设备身份并取得一份新鲜的 READY 或已确认 HOLD 状态。
   * @param previous_state 调用前的 ROS 生命周期状态；本实现不依赖其值。
   * @return 设备可用且配置匹配时返回 SUCCESS，连接或验证失败时返回 FAILURE。
   *
   * @brief Connects to hardwared, validates device identity, and obtains a fresh READY or confirmed-HOLD state.
   * @param previous_state Previous ROS lifecycle state; this implementation does not inspect its value.
   * @return SUCCESS when the device is available and configuration matches, or FAILURE on connection or validation error.
   */
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;

  /**
   * @brief 获取独占轨迹会话并恢复到可控状态。
   * @details 以实测位置初始化命令，必要时先确认 HOLD、启用扭矩和清除可恢复故障；只有缓存确认 session、mode 和 CONTROLLED 状态后才完成激活。会话 TTL 不会因写目标自动续约，由后台线程显式 keep_alive。
   * @param previous_state 调用前的 ROS 生命周期状态；本实现不依赖其值。
   * @return 会话和状态确认成功时返回 SUCCESS，否则安全停止并返回 FAILURE。
   *
   * @brief Acquires an exclusive trajectory session and recovers the device to a controllable state.
   * @details Initializes commands from measured positions and, when necessary, first confirms HOLD, enables torque, and clears recoverable faults. Activation completes only after the cache confirms the session, mode, and CONTROLLED phase. Target writes do not renew the session TTL; the worker explicitly calls keep_alive.
   * @param previous_state Previous ROS lifecycle state; this implementation does not inspect its value.
   * @return SUCCESS after session and state confirmation; otherwise stops safely and returns FAILURE.
   */
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;

  /**
   * @brief 将活动会话置于 HOLD、可选关闭扭矩并释放会话。
   * @param previous_state 调用前的 ROS 生命周期状态；本实现不依赖其值。
   * @return 完整停止成功时返回 SUCCESS，任一安全停止操作失败时返回 ERROR。
   *
   * @brief Places the active session in HOLD, optionally disables torque, and releases the session.
   * @param previous_state Previous ROS lifecycle state; this implementation does not inspect its value.
   * @return SUCCESS when the full stop succeeds, or ERROR when any safe-stop operation fails.
   */
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;

  /**
   * @brief 停止会话、断开设备对象并使导出状态失效。
   * @param previous_state 调用前的 ROS 生命周期状态；本实现不依赖其值。
   * @return 清理完整时返回 SUCCESS，否则返回 ERROR。
   *
   * @brief Stops the session, disconnects the device object, and invalidates exported state.
   * @param previous_state Previous ROS lifecycle state; this implementation does not inspect its value.
   * @return SUCCESS when cleanup completes, otherwise ERROR.
   */
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;

  /**
   * @brief 按 cleanup 路径执行生命周期关闭。
   * @param previous_state 调用前的 ROS 生命周期状态。
   * @return on_cleanup() 的结果。
   *
   * @brief Performs lifecycle shutdown through the cleanup path.
   * @param previous_state Previous ROS lifecycle state.
   * @return Result from on_cleanup().
   */
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;

  /**
   * @brief 标记故障并清理会话和设备资源。
   * @param previous_state 调用前的 ROS 生命周期状态。
   * @return 完成故障清理后返回 SUCCESS。
   *
   * @brief Marks the system faulted and cleans up session and device resources.
   * @param previous_state Previous ROS lifecycle state.
   * @return SUCCESS after fault cleanup completes.
   */
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;

  /**
   * @brief 导出四个关节的位置、速度和共享设备元数据状态接口。
   * @return 每个关节各含 position、velocity 和十个元数据接口的列表。
   *
   * @brief Exports position, velocity, and shared device-metadata state interfaces for four joints.
   * @return List containing position, velocity, and ten metadata interfaces for each joint.
   */
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  /**
   * @brief 导出轨迹和 Servo 命令接口。
   * @return J1~J3 的 position/servo_position 与夹爪 position 接口列表。
   *
   * @brief Exports trajectory and Servo command interfaces.
   * @return List containing position/servo_position for J1~J3 and position for the gripper.
   */
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  /**
   * @brief 将 hardwared 最新缓存快照复制到 ros2_control 状态接口。
   * @details 校验单调采样年龄、发布年龄、诊断、在线掩码、会话、模式和阶段。可恢复故障期间保持返回 OK 以允许控制器管理器继续调用并由后台线程重建会话。
   * @param time 当前 ROS 时间；设备新鲜度只使用单调时钟，本参数不参与判断。
   * @param period 控制周期；本实现不依赖其值。
   * @return 设备对象不存在时返回 ERROR，其余情况返回 OK 并通过 state_valid 元数据表示样本有效性。
   *
   * @brief Copies the latest cached hardwared snapshot into ros2_control state interfaces.
   * @details Validates monotonic sample age, publication age, diagnostics, online mask, session, mode, and phase. During recoverable faults it continues returning OK so controller_manager keeps cycling while the worker rebuilds the session.
   * @param time Current ROS time; device freshness uses only the monotonic clock and does not inspect this value.
   * @param period Control period; this implementation does not inspect its value.
   * @return ERROR when no device object exists; otherwise OK, with state_valid metadata representing sample validity.
   */
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;

  /**
   * @brief 根据当前接口所有权向 hardwared 单槽写入 J1~J3 与夹爪目标。
   * @details 目标按 J1、J2、J3、夹爪顺序使用 rad；Servo 与轨迹命令互斥。每次写入设置不晚于会话到期的单调 deadline，夹爪以进程内速度限制按 20 ms 步长斜坡推进。写入不会自动续约 TTL。
   * @param time 当前 ROS 时间；底层目标期限使用主机单调时钟。
   * @param period 控制周期；夹爪斜坡按固定 20 ms 控制约定计算。
   * @return 未激活或可恢复故障时返回 OK；提交异常会标记故障并返回 OK 以保留恢复循环。
   *
   * @brief Writes J1~J3 and gripper targets to the hardwared single slot according to current interface ownership.
   * @details Targets use J1, J2, J3, gripper order in rad; Servo and trajectory commands are mutually exclusive. Each write carries a monotonic deadline no later than session expiry, and the gripper advances in 20 ms ramp steps under the process-local velocity limit. Writes do not renew the TTL automatically.
   * @param time Current ROS time; the device target deadline uses the host monotonic clock.
   * @param period Control period; the gripper ramp follows the fixed 20 ms control convention.
   * @return OK while inactive or in recoverable fault handling; submission errors mark a fault and still return OK to preserve the recovery loop.
   */
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

  /**
   * @brief 在非实时阶段验证并准备控制器命令模式切换。
   * @details 机械臂三个关节必须整体切换且 trajectory/Servo 接口互斥；优先在静止 CONTROLLED 状态直接切换模式，必要时通过实测 HOLD、模式设置和故障复位完成交接。
   * @param start 本次请求启用的完整接口键列表。
   * @param stop 本次请求停用的完整接口键列表。
   * @return 设备事实已准备好供实时阶段提交时返回 OK，否则返回 ERROR。
   *
   * @brief Validates and prepares a controller command-mode switch in the non-real-time phase.
   * @details All three arm joints must switch together and trajectory/Servo interfaces are mutually exclusive. The method prefers a direct mode change from a stationary CONTROLLED state and otherwise completes handover through measured HOLD, mode setting, and fault reset.
   * @param start Full interface keys requested for activation.
   * @param stop Full interface keys requested for deactivation.
   * @return OK when device facts are prepared for real-time commit, otherwise ERROR.
   */
  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> &, const std::vector<std::string> &) override;

  /**
   * @brief 在实时阶段核对已准备事实并提交接口所有权切换。
   * @details 不执行阻塞 RPC；仅验证 session、mode、CONTROLLED 或已确认 HOLD，并在 Servo 与轨迹之间继承安全目标以避免纯 P 保持回落。
   * @param start 本次请求启用的完整接口键列表。
   * @param stop 本次请求停用的完整接口键列表。
   * @return 已准备状态一致并成功提交时返回 OK，否则标记故障并返回 ERROR。
   *
   * @brief Verifies prepared facts and commits interface ownership in the real-time phase.
   * @details Performs no blocking RPC; it only verifies the session, mode, and CONTROLLED or confirmed-HOLD state, then preserves a safe target across Servo/trajectory transitions to avoid pure-P holding sag.
   * @param start Full interface keys requested for activation.
   * @param stop Full interface keys requested for deactivation.
   * @return OK when prepared state matches and commit succeeds; otherwise marks a fault and returns ERROR.
   */
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> &, const std::vector<std::string> &) override;

private:
  /// 四个关节的接口占用编码：0 未占用、1 trajectory position、2 Servo position。<br> Four-joint interface-claim encoding: 0 unclaimed, 1 trajectory position, 2 Servo position.
  using Claims = std::array<unsigned, 4>;

  /**
   * @brief 核对 hardwared 配置、固件身份、启动状态和设备限位。
   * @details 要求 schema 1、Mantis/json-v1/mantis-urdf-v1、串口来源、完成 host init，并将 URDF 与设备限位取交集。
   * @throws std::runtime_error 任一身份、配置、关节数、速度参数或限位不兼容时抛出。
   *
   * @brief Validates hardwared configuration, firmware identity, startup state, and device limits.
   * @details Requires schema 1, Mantis/json-v1/mantis-urdf-v1, serial source, and completed host initialization, then intersects URDF and device limits.
   * @throws std::runtime_error Thrown when identity, configuration, joint count, native speed parameters, or limits are incompatible.
   */
  void validate_device();

  /**
   * @brief 判断设备快照是否适合作为本控制实例的实测状态。
   * @param state 待检查的 hardwared 状态快照。
   * @return 数据有效且新鲜、四轴在线、时间单调、配置与诊断匹配且无故障时返回 true。
   *
   * @brief Reports whether a device snapshot is suitable as measured state for this control instance.
   * @param state hardwared state snapshot to inspect.
   * @return true when data is valid and fresh, all four axes are online, times are monotonic, configuration and diagnostics match, and no fault is present.
   */
  bool valid_sample(const mantis::ipc::State &) const;

  /**
   * @brief 将已验证快照复制到位置、速度和元数据状态接口。
   * @param state 已通过 valid_sample() 的 hardwared 快照。
   * @note 系统时间拆分为整数秒和纳秒后分别存入 double，避免直接存储 Unix 纳秒损失精度。
   *
   * @brief Copies a validated snapshot into position, velocity, and metadata state interfaces.
   * @param state hardwared snapshot that has passed valid_sample().
   * @note System time is split into integer seconds and nanoseconds before storage as doubles to avoid precision loss from storing Unix nanoseconds directly.
   */
  void copy_sample(const mantis::ipc::State &);

  /**
   * @brief 从实测位置初始化 trajectory、Servo 和夹爪命令。
   * @param state 含四个有限关节位置的已验证快照。
   * @throws std::runtime_error 实测位置超出可初始化限位容差 0.05 rad 时抛出。
   *
   * @brief Initializes trajectory, Servo, and gripper commands from measured positions.
   * @param state Validated snapshot containing four finite joint positions.
   * @throws std::runtime_error Thrown when a measured position exceeds the 0.05 rad initializable-limit tolerance.
   */
  void initialize_commands(const mantis::ipc::State &);

  /**
   * @brief 将导出的位置、速度和 state_valid 标记设为无效。
   *
   * @brief Invalidates exported positions, velocities, and the state_valid flag.
   */
  void invalidate();

  /**
   * @brief 原子标记故障、撤销恢复就绪并唤醒后台线程。
   * @param message 首次进入故障时记录的诊断信息。
   *
   * @brief Atomically marks a fault, clears recovery readiness, and wakes the worker thread.
   * @param message Diagnostic text logged on the first transition into fault.
   */
  void fail(const std::string &);

  /**
   * @brief 安全停止当前会话和续期线程。
   * @details 正常路径在后台仍续期时确认 HOLD，并按配置关闭扭矩，再停止线程并释放会话；故障路径先回收工作线程再尽力停止。
   * @return HOLD、可选扭矩关闭和 release 均成功时返回 true。
   *
   * @brief Safely stops the current session and renewal thread.
   * @details The normal path confirms HOLD while background renewal remains active, optionally disables torque, then stops the thread and releases the session. The fault path joins the worker first and then performs best-effort stopping.
   * @return true when HOLD, optional torque disable, and release all succeed.
   */
  bool stop_session();

  /**
   * @brief 周期续期控制会话并在故障后重建 HOLD 到 CONTROLLED 的恢复链。
   * @details 线程以不超过 TTL/4 或 250 ms 的间隔运行；目标写入不续约会话。控制周期中断、会话变化或 RPC 异常会触发 fail()，恢复仅在新鲜诊断和持续控制周期下完成。
   *
   * @brief Periodically renews the control session and rebuilds the HOLD-to-CONTROLLED recovery chain after faults.
   * @details The thread runs at intervals no greater than TTL/4 or 250 ms; target writes do not renew the session. An interrupted control cycle, session change, or RPC error triggers fail(), and recovery completes only with fresh diagnostics and a live control cycle.
   */
  void keepalive_loop();

  /**
   * @brief 等待缓存确认当前会话的 CONTROLLED 或已确认 HOLD 状态。
   * @param held 为 true 时等待 HOLD 且 hold_confirmed，否则等待 CONTROLLED。
   * @return 与当前 session 和 mode 一致的有效状态快照。
   * @throws std::runtime_error 设备故障、断开或在 RPC 超时内未确认目标状态时抛出。
   *
   * @brief Waits for the cache to confirm CONTROLLED or confirmed-HOLD state for the current session.
   * @param held When true, waits for HOLD with hold_confirmed; otherwise waits for CONTROLLED.
   * @return Valid state snapshot matching the current session and mode.
   * @throws std::runtime_error Thrown when the device faults, disconnects, or fails to confirm the target state before the RPC timeout.
   */
  mantis::ipc::State wait_control_state(bool held = false);

  /**
   * @brief 在不修改当前所有权的情况下计算命令模式切换后的占用数组。
   * @param start 请求启用的接口键。
   * @param stop 请求停用的接口键。
   * @return 通过重复项、支持性、互斥性和三关节整体性校验后的占用数组。
   * @throws std::runtime_error 接口键无效、重复、所有权不一致或只切换部分机械臂关节时抛出。
   *
   * @brief Computes the post-switch claim array without modifying current ownership.
   * @param start Interface keys requested for activation.
   * @param stop Interface keys requested for deactivation.
   * @return Claim array after duplicate, support, exclusivity, and all-three-joints validation.
   * @throws std::runtime_error Thrown for invalid or duplicate keys, ownership mismatch, or a partial arm-joint switch.
   */
  Claims next_claims(const std::vector<std::string> &, const std::vector<std::string> &) const;

  std::unique_ptr<mantis::Device> device_;       ///< 当前 hardwared 客户端；configure 后独占。<br> Current hardwared client, exclusively owned after configure.
  mantis::OpenOptions options_;                  ///< ConnectOnly 套接字路径与 RPC 超时。<br> ConnectOnly socket path and RPC timeout.
  std::array<std::string, 4> names_;             ///< J1、J2、J3、夹爪的实例化关节名。<br> Instance-prefixed joint names for J1, J2, J3, and the gripper.
  std::array<double, 4> position_;               ///< 四关节实测位置，单位为 rad。<br> Measured positions for four joints in rad.
  std::array<double, 4> velocity_;               ///< 四关节实测速度，单位为 rad/s。<br> Measured velocities for four joints in rad/s.
  std::array<double, 4> commanded_position_;     ///< 当前有效保持中的四关节指令目标（无效时为 NaN），单位为 rad。<br> Actively held four-joint commanded targets (NaN when unavailable), in rad.
  std::array<double, 4> command_;                ///< trajectory position 命令，单位为 rad。<br> Trajectory position commands in rad.
  std::array<double, 4> servo_command_;          ///< Servo position 命令；前三项有效，单位为 rad。<br> Servo position commands; first three entries are used, in rad.
  std::array<double, 4> lower_;                  ///< URDF 与设备交集后的关节下限，单位为 rad。<br> Joint lower bounds from the URDF/device intersection in rad.
  std::array<double, 4> upper_;                  ///< URDF 与设备交集后的关节上限，单位为 rad。<br> Joint upper bounds from the URDF/device intersection in rad.
  std::array<double, 4> held_target_{};          ///< Servo 退出后供轨迹保持继承的目标。<br> Target inherited by trajectory holding after Servo exit.
  std::array<double, 4> hold_anchor_{};          ///< 判断轨迹控制器是否接管旧保持目标的命令锚点。<br> Command anchor used to detect trajectory takeover from an inherited hold target.
  std::array<double, 4> startup_anchor_{};       ///< 首次控制器激活前的实测启动锚点。<br> Measured startup anchor before the first controller activation.
  std::array<double, 3> arm_startup_hold_{};     ///< 仅夹爪先动时锁存的臂部最新实测保持位。<br> Latched fresh arm hold position when only the gripper moves first after startup.
  double gripper_startup_hold_{0.0};             ///< 仅臂部先动时锁存的夹爪最新实测保持位。<br> Latched fresh gripper hold position when only the arm moves first after startup.
  std::array<double, 3> arm_recovery_anchor_{};  ///< 故障恢复后屏蔽臂部控制器残留旧目标的锚点。<br> Anchor used after fault recovery to suppress stale arm controller targets.
  std::array<double, 3> arm_recovery_hold_{};    ///< 故障恢复瞬间记录的臂部实测保持位。<br> Measured arm hold position captured upon fault recovery.
  double gripper_recovery_anchor_{0.0};          ///< 故障恢复后屏蔽夹爪控制器残留旧目标的锚点。<br> Anchor used after fault recovery to suppress stale gripper controller targets.
  double gripper_recovery_hold_{0.0};            ///< 故障恢复瞬间记录的夹爪实测保持位。<br> Measured gripper hold position captured upon fault recovery.
  bool hold_latched_{false};                     ///< 是否继续输出继承的机械臂保持目标。<br> Whether the inherited arm hold target remains latched.
  bool arm_startup_idle_{false};                 ///< 启动后臂部是否在等待首次真实运动意图。<br> Whether the arm group is waiting for its first real motion intent after startup.
  bool arm_startup_hold_latched_{false};         ///< 启动空闲期间是否已锁存臂部静态保持目标。<br> Whether the arm startup hold target has been latched.
  bool gripper_startup_idle_{false};             ///< 启动后夹爪是否在等待首次真实运动意图。<br> Whether the gripper is waiting for its first real motion intent after startup.
  bool gripper_startup_hold_latched_{false};     ///< 启动空闲期间是否已锁存夹爪静态保持目标。<br> Whether the gripper startup hold target has been latched.
  bool arm_recovery_idle_{false};                ///< 故障恢复后臂部是否在等待真正的新命令。<br> Whether the arm group is awaiting a genuinely new command after recovery.
  bool arm_recovery_anchor_captured_{false};     ///< 是否已捕获故障恢复后臂部控制器的残留旧目标。<br> Whether the stale post-recovery arm command has been captured.
  bool gripper_recovery_idle_{false};            ///< 故障恢复后夹爪是否在等待真正的新命令。<br> Whether the gripper is awaiting a genuinely new command after recovery.
  bool gripper_recovery_anchor_captured_{false}; ///< 是否已捕获故障恢复后夹爪控制器的残留旧目标。<br> Whether the stale post-recovery gripper command has been captured.
  double gripper_cmd_{0.0};                      ///< 当前已斜坡化夹爪命令，单位为 rad。<br> Current ramped gripper command in rad.
  double last_gripper_desired_{0.0};             ///< 上周期控制器请求的夹爪终态，单位为 rad。<br> Gripper endpoint requested by the controller in the previous cycle, in rad.
  double gripper_hold_anchor_{0.0};              ///< 夹爪取消/冻结识别锚点，单位为 rad。<br> Gripper cancellation/freeze detection anchor in rad.
  bool gripper_cmd_initialized_{false};           ///< 夹爪斜坡状态是否已有有效起点。<br> Whether the gripper ramp state has a valid origin.
  bool gripper_hold_latched_{false};              ///< 是否冻结夹爪斜坡输出。<br> Whether gripper ramp output is frozen.
  std::array<double, 10> metadata_{};             ///< 拆分时间戳、样本号、有效性、阶段、模式、故障等共享状态。<br> Shared split timestamp, sample number, validity, phase, mode, fault, and related state.
  std::string prefix_;                            ///< 以单个下划线结尾的实例前缀。<br> Instance prefix ending in one underscore.
  std::string gripper_profile_;                   ///< 期望且已激活的固件夹爪 profile 名。<br> Expected and active firmware gripper profile name.
  std::string camera_;                            ///< 已选择的受支持相机型号。<br> Selected supported camera model.
  unsigned link3_{};                              ///< Link3 型号长度，单位为 mm。<br> Link3 model length in mm.
  unsigned ttl_ms_{3000};                         ///< 独占写会话 TTL，单位为 ms。<br> Exclusive write-session TTL in ms.
  unsigned command_timeout_ms_{500};              ///< 单槽目标单调有效期，单位为 ms。<br> Monotonic validity duration for a single-slot target in ms.
  unsigned state_timeout_ms_{1000};               ///< 实测/发布快照最大年龄，单位为 ms。<br> Maximum measured/publication snapshot age in ms.
  unsigned speed_{600};                           ///< 发送给固件的原生速度参数。<br> Native speed parameter sent to firmware.
  unsigned acceleration_{20};                     ///< 发送给固件的原生加速度参数。<br> Native acceleration parameter sent to firmware.
  bool simulation_{false};                        ///< 模型是否要求 hardwared 仿真源。<br> Whether the model requires the hardwared simulation source.
  bool disable_torque_{false};                    ///< 停用并确认 HOLD 后是否关闭扭矩。<br> Whether to disable torque after deactivation and confirmed HOLD.
  std::atomic<bool> active_{false};                ///< 生命周期是否已激活控制会话。<br> Whether the lifecycle has activated a control session.
  std::atomic<bool> parked_{false};                ///< 无运动接口所有者时是否保持确认 HOLD。<br> Whether confirmed HOLD is retained while no motion interface owns the arm.
  std::atomic<bool> failed_{false};                ///< 是否进入需后台恢复的故障状态。<br> Whether the system is in a fault state requiring worker recovery.
  std::atomic<bool> switching_{false};             ///< 是否正在进行命令模式交接。<br> Whether a command-mode handover is in progress.
  std::atomic<bool> stop_worker_{true};            ///< 后台线程停止请求。<br> Worker-thread stop request.
  std::atomic<bool> recovery_ready_{false};        ///< 后台是否已重建可由 read() 提交的 CONTROLLED 状态。<br> Whether the worker rebuilt a CONTROLLED state ready for read() commit.
  std::atomic<uint64_t> session_{0};               ///< 当前 hardwared 独占会话标识。<br> Current hardwared exclusive session identifier.
  std::atomic<uint64_t> last_cycle_{0};            ///< 最近 read/write 控制周期的单调纳秒时刻。<br> Monotonic nanosecond time of the latest read/write control cycle.
  std::atomic<uint64_t> operation_deadline_{0};    ///< 生命周期或切换操作允许阻塞的单调截止时刻。<br> Monotonic deadline allowing lifecycle or switch operations to block.
  std::atomic<int> mode_{mantis::ipc::TRAJECTORY}; ///< 当前确认的 hardwared 控制模式。<br> Currently confirmed hardwared control mode.
  std::thread worker_;                             ///< TTL 续期、周期监督和恢复工作线程。<br> TTL-renewal, cycle-supervision, and recovery worker thread.
  std::mutex wake_mutex_;                         ///< 条件变量等待互斥量。<br> Mutex for condition-variable waiting.
  std::mutex submit_mutex_;                       ///< 单槽写入与非实时 HOLD/切换的顺序互斥量。<br> Ordering mutex between single-slot writes and non-real-time HOLD/switch operations.
  std::condition_variable wake_;                  ///< 后台续期间隔等待与停止唤醒。<br> Worker renewal wait and stop wakeup condition.
  Claims claims_{};                               ///< 当前已提交的命令接口所有权。<br> Currently committed command-interface ownership.
  Claims prepared_claims_{};                      ///< prepare 阶段验证完成的下一所有权。<br> Next ownership validated by the prepare phase.
  bool prepared_{false};                          ///< 是否存在可由 perform 阶段提交的准备结果。<br> Whether a prepared result is available for the perform phase.
};
}
