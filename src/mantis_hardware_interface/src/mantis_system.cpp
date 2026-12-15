/**
 * @file mantis_system.cpp
 * @brief 实现连接 Mantis hardwared 的 ros2_control SystemInterface 插件。
 * @details 本文件实现配置一致性校验、控制会话生命周期、TTL 续期、单槽目标提交、HOLD 安全交接以及可恢复故障后的会话重建。
 *
 * @brief Implements the ros2_control SystemInterface plugin that connects to Mantis hardwared.
 * @details This file implements configuration-consistency checks, control-session lifecycle, TTL renewal, single-slot target submission, safe HOLD handover, and session reconstruction after recoverable faults.
 */

#include "mantis_hardware_interface/mantis_system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <regex>
#include <set>
#include <stdexcept>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

namespace mantis_hardware_interface
{
namespace
{
namespace ipc = mantis::ipc;
using Callback = hardware_interface::CallbackReturn;
using Return = hardware_interface::return_type;
constexpr uint64_t MS = 1000000;
constexpr double NAN_VALUE = std::numeric_limits<double>::quiet_NaN();
const auto LOGGER = rclcpp::get_logger("mantis_hardware_interface");
std::atomic<double> g_gripper_max_speed{0.8};
const std::array<std::string, 10> META_NAMES = {
  "sample_time_sec", "sample_time_nanosec", "sample_number", "state_valid", "device_phase",
  "device_mode", "fault_code", "simulation", "sample_mono_seconds", "hold_confirmed"};

void require(bool condition, const std::string & message)
{
  if (!condition) {throw std::runtime_error(message);}
}

unsigned number(const std::string & value)
{
  require(!value.empty() && value.find_first_not_of("0123456789") == std::string::npos,
    "Parameter must be a non-negative integer: " + value);
  const auto n = std::stoul(value);
  require(n <= std::numeric_limits<unsigned>::max(), "Integer parameter overflow");
  return static_cast<unsigned>(n);
}

bool boolean(const std::string & value)
{
  require(value == "true" || value == "false", "Boolean parameter must be true or false");
  return value == "true";
}

bool all_torque_enabled(const ipc::State & s)
{
  const auto & torque = s.diagnostic().torque_enabled();
  return torque.size() == 4 &&
    std::all_of(torque.begin(), torque.end(), [](int32_t v) {return v == 1;});
}

bool recoverable(ipc::Code code)
{
  return code == ipc::OK || code == ipc::STALE_COMMAND || code == ipc::STALE_STATE ||
    code == ipc::TIMEOUT || code == ipc::NOT_READY || code == ipc::BUSY ||
    code == ipc::IO_ERROR || code == ipc::INVALID_SESSION || code == ipc::MODE_MISMATCH;
}

template<typename Operation>
void retry_busy(Operation operation, std::chrono::milliseconds timeout)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  for (;;) {
    try {operation(); return;} catch (const mantis::Error & e) {
      // hardwared 的低频串口事务串行化；BUSY 表示本次操作尚未执行。
      if (e.result().code() != ipc::BUSY || std::chrono::steady_clock::now() >= end) {throw;}
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

void retry_reset_fault(mantis::Device & device, std::chrono::milliseconds timeout)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  for (;;) {
    ipc::Request request;
    request.mutable_get_state();
    const auto s = device.call(request).state();
    require(recoverable(s.fault().code()) && s.phase() != ipc::DISCONNECTED,
      "Device fault during control recovery: " + s.fault().message());
    try {
      device.reset_fault(s.fault_nonce());
      return;
    } catch (const mantis::Error & e) {
      const auto code = e.result().code();
      if ((code != ipc::BUSY && code != ipc::NOT_READY && code != ipc::STALE_COMMAND) || std::chrono::steady_clock::now() >= end) {
        throw;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
}
}

/**
 * @brief 更新夹爪位置命令的进程内最大斜坡速度。
 * @details 有限输入会钳制到 [0, 2] rad/s；非有限输入被忽略。该原子值供广播器订阅回调与硬件写线程并发共享。
 * @param rad_per_sec 夹爪最大角速度，单位为 rad/s；0 表示冻结当前斜坡位置。
 *
 * @brief Updates the process-local maximum ramp velocity for gripper position commands.
 * @details A finite input is clamped to [0, 2] rad/s, while a non-finite input is ignored. The atomic value is shared concurrently by the broadcaster subscription callback and hardware write thread.
 * @param rad_per_sec Maximum gripper angular velocity in rad/s; zero freezes the current ramp position.
 */
void set_gripper_max_speed(double rad_per_sec)
{
  if (std::isfinite(rad_per_sec)) {
    g_gripper_max_speed.store(std::clamp(rad_per_sec, 0.0, 2.0));
  }
}

/**
 * @brief 停止后台续期并尽力将活动会话置于 HOLD 后释放资源。
 *
 * @brief Stops background renewal and best-effort places any active session in HOLD before releasing resources.
 */
MantisSystem::~MantisSystem() {stop_session();}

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
Callback MantisSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != Callback::SUCCESS) {return Callback::ERROR;}
  try {
    const auto & p = info_.hardware_parameters;
    const auto optional = [&p](const std::string & key, const std::string & fallback) {
        const auto it = p.find(key);
        return it == p.end() ? fallback : it->second;
      };
    prefix_ = optional("prefix", "mantis_");
    require(std::regex_match(prefix_, std::regex("[a-z][a-z0-9_]{0,31}_")), "Invalid instance prefix");
    link3_ = number(p.at("link3"));
    require(link3_ == 140 || link3_ == 200, "link3 must be 140 or 200");
    const auto gripper = p.at("gripper");
    require(gripper == "gripper_a" || gripper == "legacy_gripper", "Invalid gripper model");
    gripper_profile_ = gripper == "gripper_a" ? "GRIPPER_A_V1" : "LEGACY_GRIPPER_V1";
    camera_ = p.at("camera");
    require(camera_ == "orbbec_astra_stereo_s_u3" || camera_ == "realsense_d405", "Invalid camera model");
    simulation_ = boolean(optional("simulation", "false"));
    disable_torque_ = boolean(optional("disable_torque_on_deactivate", "false"));
    options_.socket_path = p.at("socket_path");
    require(!options_.socket_path.empty() && options_.socket_path.front() == '/' &&
      options_.socket_path.size() < 108, "UDS socket path must be a valid absolute path");
    options_.policy = mantis::OpenPolicy::ConnectOnly;
    options_.timeout = std::chrono::milliseconds(number(optional("rpc_timeout_ms", "3000")));
    require(options_.timeout.count() >= 100 && options_.timeout.count() <= 10000, "RPC timeout must be in the range 100..10000 ms");
    ttl_ms_ = number(optional("session_ttl_ms", "3000"));
    command_timeout_ms_ = number(optional("command_timeout_ms", "500"));
    state_timeout_ms_ = number(optional("state_timeout_ms", "1000"));
    require(ttl_ms_ >= 300 && ttl_ms_ <= 5000 && command_timeout_ms_ >= 20 &&
      command_timeout_ms_ < ttl_ms_ && state_timeout_ms_ >= 20 && state_timeout_ms_ <= 5000,
      "Invalid session TTL, command timeout, or state timeout");
    speed_ = number(optional("speed_native", "2000"));
    acceleration_ = number(optional("acceleration_native", "150"));
    require(info_.joints.size() == 4 && info_.sensors.empty() && info_.gpios.empty(), "Exactly four active joints must be declared");
    names_ = {prefix_ + "joint_1", prefix_ + "joint_2", prefix_ + "joint_3", prefix_ + "gripper_joint"};
    std::set<std::string> seen;
    for (const auto & joint : info_.joints) {
      const auto it = std::find(names_.begin(), names_.end(), joint.name);
      require(it != names_.end() && seen.insert(joint.name).second, "Mismatched or duplicate joint name: " + joint.name);
      const auto i = std::distance(names_.begin(), it);
      std::set<std::string> commands, states;
      for (const auto & interface : joint.command_interfaces) {
        require(commands.insert(interface.name).second, "Duplicate command interface");
        const auto lo = std::stod(interface.min), hi = std::stod(interface.max);
        require(std::isfinite(lo) && std::isfinite(hi) && lo < hi, "Invalid joint command limits");
        if (commands.size() > 1) {require(lo == lower_[i] && hi == upper_[i], "Limits for both command modes must match");}
        lower_[i] = lo;
        upper_[i] = hi;
      }
      const std::set<std::string> expected_commands = i < 3 ?
        std::set<std::string>{"position", "servo_position"} : std::set<std::string>{"position"};
      require(commands == expected_commands, "Command interface mismatch for joint: " + joint.name);
      for (const auto & interface : joint.state_interfaces) {
        require(states.insert(interface.name).second, "Duplicate state interface");
      }
      std::set<std::string> expected_states(META_NAMES.begin(), META_NAMES.end());
      expected_states.insert("position");
      expected_states.insert("velocity");
      expected_states.insert("commanded_position");
      require(states == expected_states, "State interface mismatch for joint: " + joint.name);
    }
    command_.fill(NAN_VALUE);
    servo_command_.fill(NAN_VALUE);
    invalidate();
    return Callback::SUCCESS;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(LOGGER, "Initialization failed: %s", e.what());
    return Callback::ERROR;
  }
}

/**
 * @brief 导出四个关节的位置、速度和共享设备元数据状态接口。
 * @return 每个关节各含 position、velocity 和十个元数据接口的列表。
 *
 * @brief Exports position, velocity, and shared device-metadata state interfaces for four joints.
 * @return List containing position, velocity, and ten metadata interfaces for each joint.
 */
std::vector<hardware_interface::StateInterface> MantisSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> result;
  for (size_t i = 0; i < 4; ++i) {
    result.emplace_back(names_[i], "position", &position_[i]);
    result.emplace_back(names_[i], "velocity", &velocity_[i]);
    for (size_t j = 0; j < META_NAMES.size(); ++j) {
      result.emplace_back(names_[i], META_NAMES[j], &metadata_[j]);
    }
    result.emplace_back(names_[i], "commanded_position", &commanded_position_[i]);
  }
  return result;
}

/**
 * @brief 导出轨迹和 Servo 命令接口。
 * @return J1~J3 的 position/servo_position 与夹爪 position 接口列表。
 *
 * @brief Exports trajectory and Servo command interfaces.
 * @return List containing position/servo_position for J1~J3 and position for the gripper.
 */
std::vector<hardware_interface::CommandInterface> MantisSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> result;
  for (size_t i = 0; i < 4; ++i) {
    result.emplace_back(names_[i], "position", &command_[i]);
    if (i < 3) {result.emplace_back(names_[i], "servo_position", &servo_command_[i]);}
  }
  return result;
}

/**
 * @brief 核对 hardwared 配置、固件身份、启动状态和设备限位。
 * @details 要求 schema 1、Mantis/json-v1/mantis-urdf-v1、串口来源、完成 host init，并将 URDF 与设备限位取交集。
 * @throws std::runtime_error 任一身份、配置、关节数、速度参数或限位不兼容时抛出。
 *
 * @brief Validates hardwared configuration, firmware identity, startup state, and device limits.
 * @details Requires schema 1, Mantis/json-v1/mantis-urdf-v1, serial source, and completed host initialization, then intersects URDF and device limits.
 * @throws std::runtime_error Thrown when identity, configuration, joint count, native speed parameters, or limits are incompatible.
 */
void MantisSystem::validate_device()
{
  const auto info = device_->info();
  const auto config = device_->configuration();
  require(config.schema_version() == 1 && config.matches() && config.link3() == link3_ &&
    config.camera() == camera_ && config.simulation() == simulation_ &&
    config.expected_gripper_profile() == gripper_profile_ && config.active_gripper_profile() == gripper_profile_,
    "hardwared hardware configuration does not match robot_description");
  require(info.product() == "Mantis" && info.protocol() == "json-v1" && info.mapping() == "mantis-urdf-v1" &&
    info.active_gripper_profile() == gripper_profile_ && info.startup() == 2 && !info.restart_required() &&
    !info.host_init_pending() && info.source() == "serial", "Incompatible device identity, mapping, or startup state");
  require(info.joint_limits_size() == 4 && speed_ <= info.speed_max() && acceleration_ <= info.acc_max(),
    "Incompatible device joint count or native speed parameters");
  for (size_t i = 0; i < 4; ++i) {
    const auto & limit = info.joint_limits(i);
    require(std::isfinite(limit.min()) && std::isfinite(limit.max()) && limit.min() < limit.max() &&
      lower_[i] >= limit.min() - 1e-9 && upper_[i] <= limit.max() + 1e-9, "URDF joint limits exceed device bounds");
    lower_[i] = std::max(lower_[i], limit.min());
    upper_[i] = std::min(upper_[i], limit.max());
  }
}

/**
 * @brief 判断设备快照是否适合作为本控制实例的实测状态。
 * @param state 待检查的 hardwared 状态快照。
 * @return 数据有效且新鲜、四轴在线、时间单调、配置与诊断匹配且无故障时返回 true。
 *
 * @brief Reports whether a device snapshot is suitable as measured state for this control instance.
 * @param state hardwared state snapshot to inspect.
 * @return true when data is valid and fresh, all four axes are online, times are monotonic, configuration and diagnostics match, and no fault is present.
 */
bool MantisSystem::valid_sample(const ipc::State & s) const
{
  const auto now = mantis::monotonic_ns();
  if (!s.valid() || !s.fresh() || !s.diagnostics_fresh() || s.online_mask() != 31 ||
    s.position_size() != 4 || s.velocity_size() != 4 || s.sample_mono_ns() == 0 ||
    now < s.sample_mono_ns() ||
    now - s.sample_mono_ns() > state_timeout_ms_ * MS || now < s.published_mono_ns() ||
    now - s.published_mono_ns() > state_timeout_ms_ * MS || s.simulation() != simulation_ ||
    s.fault().code() != ipc::OK || s.diagnostic().active_gripper_profile() != gripper_profile_)
  {return false;}
  for (size_t i = 0; i < 4; ++i) {
    if (!std::isfinite(s.position(i)) || !std::isfinite(s.velocity(i))) {return false;}
  }
  return true;
}

/**
 * @brief 将已验证快照复制到位置、速度和元数据状态接口。
 * @param state 已通过 valid_sample() 的 hardwared 快照。
 * @note 系统时间拆分为整数秒和纳秒后分别存入 double，避免直接存储 Unix 纳秒损失精度。
 *
 * @brief Copies a validated snapshot into position, velocity, and metadata state interfaces.
 * @param state hardwared snapshot that has passed valid_sample().
 * @note System time is split into integer seconds and nanoseconds before storage as doubles to avoid precision loss from storing Unix nanoseconds directly.
 */
void MantisSystem::copy_sample(const ipc::State & s)
{
  const bool has_cmd = s.commanded_position_size() == 4 && all_torque_enabled(s) &&
    (s.phase() == ipc::READY || s.phase() == ipc::CONTROLLED);
  for (size_t i = 0; i < 4; ++i) {
    position_[i] = s.position(i);
    velocity_[i] = s.velocity(i);
    if (has_cmd && std::isfinite(s.commanded_position(i)) &&
      s.commanded_position(i) >= lower_[i] - 1e-6 && s.commanded_position(i) <= upper_[i] + 1e-6)
    {
      commanded_position_[i] = std::clamp(s.commanded_position(i), lower_[i], upper_[i]);
    } else {
      commanded_position_[i] = NAN_VALUE;
    }
  }
  metadata_ = {static_cast<double>(s.sample_system_ns() / 1000000000ULL),
    static_cast<double>(s.sample_system_ns() % 1000000000ULL), static_cast<double>(s.sample_number()),
    1.0, static_cast<double>(s.phase()), static_cast<double>(s.mode()), static_cast<double>(s.fault().code()),
    s.simulation() ? 1.0 : 0.0, static_cast<double>(s.sample_mono_ns()) / 1e9, s.hold_confirmed() ? 1.0 : 0.0};
}

/**
 * @brief 从实测位置初始化 trajectory、Servo 和夹爪命令。
 * @param state 含四个有限关节位置的已验证快照。
 * @throws std::runtime_error 实测位置超出可初始化限位容差 0.05 rad 时抛出。
 *
 * @brief Initializes trajectory, Servo, and gripper commands from measured positions.
 * @param state Validated snapshot containing four finite joint positions.
 * @throws std::runtime_error Thrown when a measured position exceeds the 0.05 rad initializable-limit tolerance.
 */
void MantisSystem::initialize_commands(const ipc::State & s)
{
  for (size_t i = 0; i < 4; ++i) {
    // 实测状态保留原值；教学级舵机在收起位或受力偏移时可能略超软限位，放宽至 0.35 rad 并钳制到合法命令范围，防止进得去退不出来。
    require(std::isfinite(s.position(i)) && s.position(i) >= lower_[i] - 0.35 && s.position(i) <= upper_[i] + 0.35,
      "Measured position is outside the initializable command range");
    if (s.position(i) < lower_[i] - 0.05 || s.position(i) > upper_[i] + 0.05) {
      RCLCPP_WARN(LOGGER, "Clamping measured %s position %.4f rad into [%.4f, %.4f]",
        names_[i].c_str(), s.position(i), lower_[i], upper_[i]);
    }
    command_[i] = std::clamp(s.position(i), lower_[i], upper_[i]);
    servo_command_[i] = command_[i];
  }
  gripper_cmd_ = command_[3];
  last_gripper_desired_ = command_[3];
  gripper_cmd_initialized_ = true;
  gripper_hold_latched_ = false;
}

/**
 * @brief 将导出的位置、速度和 state_valid 标记设为无效。
 *
 * @brief Invalidates exported positions, velocities, and the state_valid flag.
 */
void MantisSystem::invalidate()
{
  position_.fill(NAN_VALUE);
  velocity_.fill(NAN_VALUE);
  commanded_position_.fill(NAN_VALUE);
  metadata_[3] = 0;
}

/**
 * @brief 原子标记故障、撤销恢复就绪并唤醒后台线程。
 * @param message 首次进入故障时记录的诊断信息。
 *
 * @brief Atomically marks a fault, clears recovery readiness, and wakes the worker thread.
 * @param message Diagnostic text logged on the first transition into fault.
 */
void MantisSystem::fail(const std::string & message)
{
  if (!failed_.exchange(true)) {
    recovery_ready_ = false;
    RCLCPP_WARN(LOGGER, "%s; waiting for feedback and session recovery", message.c_str());
  }
  wake_.notify_all();
}

/**
 * @brief 连接 hardwared、核对设备身份并取得一份新鲜的 READY 或已确认 HOLD 状态。
 * @param previous_state 调用前的 ROS 生命周期状态；本实现不依赖其值。
 * @return 设备可用且配置匹配时返回 SUCCESS，连接或验证失败时返回 FAILURE。
 *
 * @brief Connects to hardwared, validates device identity, and obtains a fresh READY or confirmed-HOLD state.
 * @param previous_state Previous ROS lifecycle state; this implementation does not inspect its value.
 * @return SUCCESS when the device is available and configuration matches, or FAILURE on connection or validation error.
 */
Callback MantisSystem::on_configure(const rclcpp_lifecycle::State &)
{
  stop_session();
  device_.reset();
  try {
    device_ = std::make_unique<mantis::Device>(mantis::Device::open(options_));
    validate_device();
    const auto s = device_->state();
    const bool ready_or_held = s.phase() == ipc::READY || (s.phase() == ipc::HOLD && s.hold_confirmed());
    require(valid_sample(s) && ready_or_held, "Device has not provided a ready and fresh measured state");
    copy_sample(s);
    failed_ = false;
    return Callback::SUCCESS;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(LOGGER, "Configuration failed: %s", e.what());
    device_.reset();
    invalidate();
    return Callback::FAILURE;
  }
}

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
ipc::State MantisSystem::wait_control_state(bool held)
{
  const auto end = mantis::monotonic_ns() + options_.timeout.count() * MS;
  do {
    const auto s = device_->state();
    require(!failed_ && s.fault().code() == ipc::OK && s.phase() != ipc::DISCONNECTED && s.phase() != ipc::FAULT,
      "Device faulted while confirming control state");
    if (valid_sample(s) && (held ? s.phase() == ipc::HOLD && s.hold_confirmed() : s.phase() == ipc::CONTROLLED) && s.session() == session_ && s.mode() == mode_) {return s;}
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  } while (mantis::monotonic_ns() < end);
  throw std::runtime_error("Timed out waiting for device control state");
}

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
Callback MantisSystem::on_activate(const rclcpp_lifecycle::State &)
{
  try {
    require(device_ && !failed_, "Device must be reconfigured before activation");
    validate_device();
    auto s = device_->state();
    const bool was_ready = s.phase() == ipc::READY;
    const bool was_clean_hold = s.phase() == ipc::HOLD && s.hold_confirmed();
    require(valid_sample(s) && (was_ready || was_clean_hold), "Activation requires a fresh measured state in READY or confirmed HOLD");
    const bool torque_ready = all_torque_enabled(s);
    initialize_commands(s);
    mode_ = ipc::TRAJECTORY;
    session_ = device_->acquire(prefix_ + "ros2_control", ipc::TRAJECTORY, ttl_ms_);
    last_cycle_ = mantis::monotonic_ns();
    operation_deadline_ = last_cycle_ + 4 * options_.timeout.count() * MS;
    active_ = true;
    stop_worker_ = false;
    worker_ = std::thread(&MantisSystem::keepalive_loop, this);
    if (!was_ready || !torque_ready) {
      // 仅在需要从 HOLD 恢复或使能力矩时执行 HOLD 与恢复流程，避免已就绪保持态下重复 T0 引发下沉。
      if (was_ready || !s.hold_confirmed()) {
        device_->hold();
      }
      ipc::Request request;
      request.mutable_get_state();
      s = device_->call(request).state();
      require(valid_sample(s) && s.hold_confirmed() && s.phase() == ipc::HOLD && s.session() == session_,
        "Measured-position HOLD was not confirmed before activation");
      initialize_commands(s);
      if (!torque_ready) {
        retry_busy([this] {device_->set_torque(true);}, options_.timeout);
      }
      retry_reset_fault(*device_, options_.timeout);
    }
    s = wait_control_state();
    initialize_commands(s);
    copy_sample(s);
    claims_.fill(0);
    hold_latched_ = false;
    startup_anchor_ = command_;
    arm_startup_idle_ = true;
    arm_startup_hold_latched_ = false;
    gripper_startup_idle_ = true;
    gripper_startup_hold_latched_ = false;
    arm_recovery_idle_ = false;
    arm_recovery_anchor_captured_ = false;
    gripper_recovery_idle_ = false;
    gripper_recovery_anchor_captured_ = false;
    parked_ = false;
    prepared_ = false;
    switching_ = false;
    last_cycle_ = mantis::monotonic_ns();
    operation_deadline_ = 0;
    return Callback::SUCCESS;
  } catch (const std::exception & e) {
    fail(std::string("Activation failed: ") + e.what());
    stop_session();
    invalidate();
    return Callback::FAILURE;
  }
}

/**
 * @brief 周期续期控制会话并在故障后重建 HOLD 到 CONTROLLED 的恢复链。
 * @details 线程以不超过 TTL/4 或 250 ms 的间隔运行；目标写入不续约会话。控制周期中断、会话变化或 RPC 异常会触发 fail()，恢复仅在新鲜诊断和持续控制周期下完成。
 *
 * @brief Periodically renews the control session and rebuilds the HOLD-to-CONTROLLED recovery chain after faults.
 * @details The thread runs at intervals no greater than TTL/4 or 250 ms; target writes do not renew the session. An interrupted control cycle, session change, or RPC error triggers fail(), and recovery completes only with fresh diagnostics and a live control cycle.
 */
void MantisSystem::keepalive_loop()
{
  bool resumed = false;
  while (!stop_worker_) {
    const auto now = mantis::monotonic_ns();
    if (active_ && !switching_ && now > operation_deadline_ && now - last_cycle_ > state_timeout_ms_ * MS) {
      fail("Control cycle interrupted");
    }
    try {
      if (failed_ && active_ && !switching_) {
        auto s = device_->state();
        if (s.session() != session_) { resumed = false; recovery_ready_ = false; }
        const bool cycle_live = now <= operation_deadline_ || now - last_cycle_ <= state_timeout_ms_ * MS;
        if (s.session() == session_ && session_ != 0) {
          if (cycle_live || !s.hold_confirmed()) {device_->keep_alive();}
          if (!resumed && !s.hold_confirmed()) {device_->hold();}
        }
        if (cycle_live && !resumed && s.fresh() && s.diagnostics_fresh() && s.valid() && recoverable(s.fault().code()) &&
          s.phase() != ipc::DISCONNECTED && (s.session() == 0 || s.session() == session_)) {
          validate_device();
          const bool was_ready = s.phase() == ipc::READY && s.session() == 0;
          const bool torque_ready = all_torque_enabled(s);
          if (!s.session()) {
            session_ = device_->acquire(prefix_ + "ros2_control", static_cast<ipc::ControlMode>(mode_.load()), ttl_ms_);
          }
          if (!was_ready || !torque_ready) {
            device_->hold();
            ipc::Request q; q.mutable_get_state(); s = device_->call(q).state();
            if (s.mode() != mode_) {device_->set_mode(s.mode(), static_cast<ipc::ControlMode>(mode_.load()));}
            retry_reset_fault(*device_, options_.timeout);
          }
          resumed = true;
        }
        s = device_->state();
        if (resumed && valid_sample(s) && s.session() == session_ && s.mode() == mode_ && s.phase() == ipc::CONTROLLED) {
          recovery_ready_ = true;
        }
      } else {
        resumed = false;
        device_->keep_alive();
      }
    } catch (const std::exception & e) {
      resumed = false;
      recovery_ready_ = false;
      fail(e.what());
    }
    std::unique_lock<std::mutex> lock(wake_mutex_);
    wake_.wait_for(lock, std::chrono::milliseconds(std::min(ttl_ms_ / 4, 250u)), [this] {return stop_worker_.load();});
  }
}

/**
 * @brief 安全停止当前会话和续期线程。
 * @details 正常路径在后台仍续期时确认 HOLD，并按配置关闭扭矩，再停止线程并释放会话；故障路径先回收工作线程再尽力停止。
 * @return HOLD、可选扭矩关闭和 release 均成功时返回 true。
 *
 * @brief Safely stops the current session and renewal thread.
 * @details The normal path confirms HOLD while background renewal remains active, optionally disables torque, then stops the thread and releases the session. The fault path joins the worker first and then performs best-effort stopping.
 * @return true when HOLD, optional torque disable, and release all succeed.
 */
bool MantisSystem::stop_session()
{
  active_ = false;
  switching_ = true;
  operation_deadline_ = mantis::monotonic_ns() + 3 * options_.timeout.count() * MS;
  const auto stop_worker = [this] {
      stop_worker_ = true;
      wake_.notify_all();
      if (worker_.joinable()) {worker_.join();}
    };
  // 正常停用期间继续续期，直到实测 HOLD 和可选力矩关闭完成；故障停止先回收工作线程。
  if (failed_) {stop_worker();}
  bool ok = true;
  if (device_ && session_ != 0) {
    try {device_->hold();} catch (const std::exception & e) {RCLCPP_ERROR(LOGGER, "Stop confirmation failed: %s", e.what()); ok = false;}
    if (ok && disable_torque_) {
      try {retry_busy([this] {device_->set_torque(false);}, options_.timeout);} catch (const std::exception & e) {RCLCPP_ERROR(LOGGER, "Failed to disable torque: %s", e.what()); ok = false;}
    }
    stop_worker();
    try {device_->release();} catch (const std::exception & e) {RCLCPP_ERROR(LOGGER, "Failed to release session: %s", e.what()); ok = false;}
  }
  stop_worker();
  session_ = 0;
  claims_.fill(0);
  prepared_ = false;
  return ok;
}

/**
 * @brief 将活动会话置于 HOLD、可选关闭扭矩并释放会话。
 * @param previous_state 调用前的 ROS 生命周期状态；本实现不依赖其值。
 * @return 完整停止成功时返回 SUCCESS，任一安全停止操作失败时返回 ERROR。
 *
 * @brief Places the active session in HOLD, optionally disables torque, and releases the session.
 * @param previous_state Previous ROS lifecycle state; this implementation does not inspect its value.
 * @return SUCCESS when the full stop succeeds, or ERROR when any safe-stop operation fails.
 */
Callback MantisSystem::on_deactivate(const rclcpp_lifecycle::State &)
{return stop_session() ? Callback::SUCCESS : Callback::ERROR;}

/**
 * @brief 停止会话、断开设备对象并使导出状态失效。
 * @param previous_state 调用前的 ROS 生命周期状态；本实现不依赖其值。
 * @return 清理完整时返回 SUCCESS，否则返回 ERROR。
 *
 * @brief Stops the session, disconnects the device object, and invalidates exported state.
 * @param previous_state Previous ROS lifecycle state; this implementation does not inspect its value.
 * @return SUCCESS when cleanup completes, otherwise ERROR.
 */
Callback MantisSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  const bool ok = stop_session();
  device_.reset();
  invalidate();
  return ok ? Callback::SUCCESS : Callback::ERROR;
}

/**
 * @brief 按 cleanup 路径执行生命周期关闭。
 * @param previous_state 调用前的 ROS 生命周期状态。
 * @return on_cleanup() 的结果。
 *
 * @brief Performs lifecycle shutdown through the cleanup path.
 * @param previous_state Previous ROS lifecycle state.
 * @return Result from on_cleanup().
 */
Callback MantisSystem::on_shutdown(const rclcpp_lifecycle::State & s) {return on_cleanup(s);}
/**
 * @brief 标记故障并清理会话和设备资源。
 * @param previous_state 调用前的 ROS 生命周期状态。
 * @return 完成故障清理后返回 SUCCESS。
 *
 * @brief Marks the system faulted and cleans up session and device resources.
 * @param previous_state Previous ROS lifecycle state.
 * @return SUCCESS after fault cleanup completes.
 */
Callback MantisSystem::on_error(const rclcpp_lifecycle::State & s)
{
  failed_ = true;
  on_cleanup(s);
  return Callback::SUCCESS;
}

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
Return MantisSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!device_) {invalidate(); return Return::ERROR;}
  const auto s = device_->state();
  if (failed_ && recovery_ready_ && valid_sample(s) && s.session() == session_ && s.mode() == mode_ && s.phase() == ipc::CONTROLLED) {
    try {
      initialize_commands(s);
      hold_latched_ = false; arm_startup_idle_ = false; gripper_startup_idle_ = false; parked_ = false;
      // 故障恢复后分别对臂部与夹爪启用独立旧目标屏蔽：任一组收到新命令不会连带放出另一组残留保持目标。
      arm_recovery_idle_ = true; arm_recovery_anchor_captured_ = false;
      arm_recovery_hold_ = {command_[0], command_[1], command_[2]};
      gripper_recovery_idle_ = true; gripper_recovery_anchor_captured_ = false;
      gripper_recovery_hold_ = command_[3];
      prepared_ = false; operation_deadline_ = 0; last_cycle_ = mantis::monotonic_ns();
      recovery_ready_ = false; failed_ = false;
      RCLCPP_INFO(LOGGER, "Hardware feedback and control session recovered");
    } catch (const std::exception & e) {recovery_ready_ = false; fail(e.what());}
  }
  const bool phase_ok = active_ ?
    (s.session() == session_ && (switching_ || ((s.phase() == ipc::CONTROLLED || (parked_ && s.phase() == ipc::HOLD && s.hold_confirmed())) && s.mode() == mode_))) :
    (s.phase() == ipc::READY || s.phase() == ipc::HOLD);
  if (failed_ || !valid_sample(s) || !phase_ok) {
    metadata_[3] = 0;
    const auto now = mantis::monotonic_ns();
    fail("Invalid measured state or control session: phase=" + ipc::DevicePhase_Name(s.phase()) +
      ", mode=" + ipc::ControlMode_Name(s.mode()) + ", fault=" + ipc::Code_Name(s.fault().code()) +
      ", valid=" + std::to_string(s.valid()) + ", fresh=" + std::to_string(s.fresh()) +
      ", diag_fresh=" + std::to_string(s.diagnostics_fresh()) + ", vel=" + std::to_string(s.velocity_size()) +
      ", age_ms=" + std::to_string(now >= s.sample_mono_ns() ? (now - s.sample_mono_ns()) / MS : 0) +
      ", source=" + s.fault().source() + ", detail=" + s.fault().message());
    return Return::OK;
  }
  copy_sample(s);
  return Return::OK;
}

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
Return MantisSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_) {return Return::OK;}
  last_cycle_ = mantis::monotonic_ns();
  if (failed_) {return Return::OK;}
  // 与非实时 prepare 中的 HOLD 建立顺序，锁只覆盖单槽目标提交。
  std::lock_guard<std::mutex> lock(submit_mutex_);
  if (switching_) {return Return::OK;}
  try {
    const auto s = device_->state();
    require(valid_sample(s) && s.session() == session_ && s.mode() == mode_ && (s.phase() == ipc::CONTROLLED || (parked_ && s.phase() == ipc::HOLD && s.hold_confirmed())),
      "Device state or session does not allow writing targets");
    const auto result = device_->last_write_result();
    require(result.code() == ipc::OK, "Target rejected asynchronously: " + ipc::Code_Name(result.code()) + " " + result.message());
    if (std::all_of(claims_.begin(), claims_.end(), [](unsigned c) {return c == 0;})) {return Return::OK;}
    if (arm_startup_idle_) {
      if (claims_[0] == 2) {
        arm_startup_idle_ = false;
        arm_startup_hold_latched_ = false;
      } else if (claims_[0] == 1) {
        for (size_t i = 0; i < 3; ++i) {
          if (std::abs(command_[i] - startup_anchor_[i]) > 1e-4) {
            arm_startup_idle_ = false;
            arm_startup_hold_latched_ = false;
            break;
          }
        }
      }
    }
    if (gripper_startup_idle_ && claims_[3] == 1 && std::abs(command_[3] - startup_anchor_[3]) > 1e-4) {
      gripper_startup_idle_ = false;
      gripper_startup_hold_latched_ = false;
    }
    if (arm_recovery_idle_) {
      if (claims_[0] == 2) {
        arm_recovery_idle_ = false;
        arm_recovery_anchor_captured_ = false;
      } else if (claims_[0] == 1) {
        if (!arm_recovery_anchor_captured_) {
          arm_recovery_anchor_ = {command_[0], command_[1], command_[2]};
          arm_recovery_anchor_captured_ = true;
        } else {
          for (size_t i = 0; i < 3; ++i) {
            if (std::abs(command_[i] - arm_recovery_anchor_[i]) > 1e-4) {
              arm_recovery_idle_ = false;
              arm_recovery_anchor_captured_ = false;
              break;
            }
          }
        }
      }
    }
    if (gripper_recovery_idle_ && claims_[3] == 1) {
      if (!gripper_recovery_anchor_captured_) {
        gripper_recovery_anchor_ = command_[3];
        gripper_recovery_anchor_captured_ = true;
      } else if (std::abs(command_[3] - gripper_recovery_anchor_) > 1e-4) {
        gripper_recovery_idle_ = false;
        gripper_recovery_anchor_captured_ = false;
      }
    }
    const bool arm_suppressed = claims_[0] == 0 || arm_startup_idle_ || arm_recovery_idle_;
    const bool gripper_suppressed = claims_[3] == 0 || gripper_startup_idle_ || gripper_recovery_idle_;
    if (arm_suppressed && gripper_suppressed) {return Return::OK;}
    if (hold_latched_) {
      for (size_t i = 0; i < 3; ++i) {
        if (claims_[i] != 1 || std::abs(command_[i] - hold_anchor_[i]) > 1e-4) {
          hold_latched_ = false;
          break;
        }
      }
    }
    std::array<double, 4> target;
    constexpr double MAX_GRAVITY_SAG_RAD = 0.15;
    if (arm_startup_idle_ && !arm_startup_hold_latched_) {
      bool use_cmd = s.commanded_position_size() == 4 && all_torque_enabled(s);
      for (size_t i = 0; use_cmd && i < 3; ++i) {
        const double c = s.commanded_position(i);
        if (!std::isfinite(c) || c < lower_[i] - 1e-6 || c > upper_[i] + 1e-6 ||
          std::abs(c - s.position(i)) > MAX_GRAVITY_SAG_RAD)
        {
          use_cmd = false;
        }
      }
      for (size_t i = 0; i < 3; ++i) {
        arm_startup_hold_[i] = std::clamp(use_cmd ? s.commanded_position(i) : s.position(i), lower_[i], upper_[i]);
      }
      arm_startup_hold_latched_ = true;
    }
    if (gripper_startup_idle_ && !gripper_startup_hold_latched_) {
      const bool use_cmd = s.commanded_position_size() == 4 && all_torque_enabled(s) &&
        std::isfinite(s.commanded_position(3)) &&
        s.commanded_position(3) >= lower_[3] - 1e-6 && s.commanded_position(3) <= upper_[3] + 1e-6 &&
        std::abs(s.commanded_position(3) - s.position(3)) <= MAX_GRAVITY_SAG_RAD;
      gripper_startup_hold_ = std::clamp(use_cmd ? s.commanded_position(3) : s.position(3), lower_[3], upper_[3]);
      gripper_startup_hold_latched_ = true;
    }
    for (size_t i = 0; i < 3; ++i) {
      if (arm_startup_idle_) {
        target[i] = arm_startup_hold_[i];
      } else if (arm_recovery_idle_) {
        target[i] = arm_recovery_hold_[i];
      } else {
        target[i] = claims_[i] == 2 ? servo_command_[i] : (hold_latched_ ? held_target_[i] : command_[i]);
      }
      require(std::isfinite(target[i]) && target[i] >= lower_[i] && target[i] <= upper_[i], "Invalid or out-of-bounds joint target");
    }
    if (gripper_startup_idle_) {
      target[3] = gripper_startup_hold_;
    } else if (gripper_recovery_idle_) {
      target[3] = gripper_recovery_hold_;
    } else {
      target[3] = command_[3];
    }
    require(std::isfinite(target[3]) && target[3] >= lower_[3] && target[3] <= upper_[3], "Invalid or out-of-bounds joint target");
    // 夹爪由 GripperActionController 直接写终态位置，在 50 Hz 周期内按前端/任务速度平滑斜坡推进，
    // 并在松手取消（set_hold_position 骤拉回滞后实测位）时冻结在当前斜坡位置，彻底消除顿挫与回弹。
    const double desired = target[3];
    if (!gripper_cmd_initialized_ || !std::isfinite(gripper_cmd_)) {
      gripper_cmd_ = desired;
      last_gripper_desired_ = desired;
      gripper_cmd_initialized_ = true;
      gripper_hold_latched_ = false;
    } else {
      const double speed = std::clamp(g_gripper_max_speed.load(), 0.0, 2.0);
      if (speed <= 1e-6) {
        // 松手瞬间收到 0 速信号：立刻冻结在当前斜坡位置，零前冲也零回弹；同时记录随后 CancelGoal 写入的锚点。
        gripper_hold_latched_ = true;
        gripper_hold_anchor_ = desired;
        last_gripper_desired_ = desired;
      } else {
        if (gripper_hold_latched_ && std::abs(desired - gripper_hold_anchor_) > 1e-4) {
          gripper_hold_latched_ = false;
        } else if (!gripper_hold_latched_ &&
          std::abs(desired - last_gripper_desired_) > 1e-4 &&
          std::abs(desired - position_[3]) < 0.15 &&
          std::abs(last_gripper_desired_ - gripper_cmd_) > 0.02 &&
          (desired - gripper_cmd_) * (last_gripper_desired_ - gripper_cmd_) <= 0.0)
        {
          gripper_hold_latched_ = true;
          gripper_hold_anchor_ = desired;
        }
        last_gripper_desired_ = desired;
        if (!gripper_hold_latched_) {
          const double max_step = speed * 0.02;
          const double diff = desired - gripper_cmd_;
          if (std::abs(diff) <= max_step) {gripper_cmd_ = desired;}
          else {gripper_cmd_ += std::copysign(max_step, diff);}
        }
      }
      target[3] = std::clamp(gripper_cmd_, lower_[3], upper_[3]);
    }
    const auto now = mantis::monotonic_ns();
    const auto deadline = std::min(now + command_timeout_ms_ * MS, s.session_expires_mono_ns());
    require(deadline > now, "Control session expired");
    device_->write(target, deadline, speed_, acceleration_);
    return Return::OK;
  } catch (const std::exception & e) {
    fail(e.what());
    metadata_[3] = 0;
    return Return::OK;
  }
}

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
MantisSystem::Claims MantisSystem::next_claims(
  const std::vector<std::string> & start, const std::vector<std::string> & stop) const
{
  Claims next = claims_;
  const auto apply = [&](const std::vector<std::string> & keys, bool starting) {
      std::set<std::string> seen;
      for (const auto & key : keys) {
        for (size_t i = 0; i < 4; ++i) {
          if (key.compare(0, names_[i].size() + 1, names_[i] + "/") != 0) {continue;}
          require(seen.insert(key).second, "Duplicate interface in mode switch list");
          const auto interface = key.substr(names_[i].size() + 1);
          const unsigned claim = interface == "position" ? 1 : (interface == "servo_position" && i < 3 ? 2 : 0);
          require(claim != 0, "Unsupported command interface: " + key);
          require(starting ? next[i] == 0 : next[i] == claim, "Trajectory and Servo interfaces are mutually exclusive, or stopped interface is not claimed");
          next[i] = starting ? claim : 0;
        }
      }
    };
  apply(stop, false);
  apply(start, true);
  require(next[0] == next[1] && next[1] == next[2], "All three arm joints must be switched together");
  return next;
}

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
Return MantisSystem::prepare_command_mode_switch(
  const std::vector<std::string> & start, const std::vector<std::string> & stop)
{
  try {
    const auto next = next_claims(start, stop);
    if (next == claims_) {return Return::OK;}
    require(active_ && !failed_, "Device is not active");
    {
      std::lock_guard<std::mutex> lock(submit_mutex_);
      switching_ = true;
    }
    prepared_ = false;
    operation_deadline_ = mantis::monotonic_ns() + 4 * options_.timeout.count() * MS;
    auto s = device_->state();
    require(valid_sample(s) && s.session() == session_ && s.fault().code() == ipc::OK, "Invalid device state before mode switch");
    const auto target_mode = next[0] == 2 ? ipc::SERVO : ipc::TRAJECTORY;
    const bool unclaimed_before = std::all_of(claims_.begin(), claims_.end(), [](unsigned c) {return c == 0;});
    const bool claiming_after = std::any_of(next.begin(), next.end(), [](unsigned c) {return c != 0;});
    if (unclaimed_before && claiming_after && !parked_ && s.phase() == ipc::CONTROLLED && target_mode == mode_) {
      prepared_claims_ = next;
      prepared_ = true;
      return Return::OK;
    }
    if (claiming_after && !parked_ && s.phase() == ipc::CONTROLLED) {
      // 静止状态下直接切换控制模式，避免每次 TRAJECTORY <-> SERVO 都发送 T0 触发纯 P 舵机下沉。
      try {
        device_->set_mode(static_cast<ipc::ControlMode>(mode_.load()), target_mode);
        mode_ = target_mode;
        wait_control_state();
        prepared_claims_ = next;
        prepared_ = true;
        return Return::OK;
      } catch (const mantis::Error & e) {
        if (e.result().code() != ipc::NOT_READY && e.result().code() != ipc::MODE_MISMATCH) {throw;}
      }
    }
    device_->hold();
    s = device_->state();
    // HOLD 的 RPC 已确认实测停止；以查询响应取得对应的最新 nonce 和模式。
    ipc::Request request;
    request.mutable_get_state();
    s = device_->call(request).state();
    require(valid_sample(s) && s.hold_confirmed() && s.phase() == ipc::HOLD && s.session() == session_, "HOLD not yet confirmed");
    device_->set_mode(static_cast<ipc::ControlMode>(mode_.load()), target_mode);
    mode_ = target_mode;
    // 无运动接口所有者时保持已确认 HOLD；新任务激活控制器时才恢复目标执行。
    if (claiming_after) {
      retry_reset_fault(*device_, options_.timeout);
      wait_control_state();
    } else {
      // RPC 的 HOLD 确认与状态推送分开到达；非实时准备阶段等待缓存一致，实时 perform 只核对事实。
      wait_control_state(true);
    }
    prepared_claims_ = next;
    prepared_ = true;
    return Return::OK;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(LOGGER, "Failed to prepare controller mode switch: %s", e.what());
    if (switching_) {fail(e.what());}
    switching_ = false;
    return Return::ERROR;
  }
}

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
Return MantisSystem::perform_command_mode_switch(
  const std::vector<std::string> & start, const std::vector<std::string> & stop)
{
  try {
    const auto next = next_claims(start, stop);
    if (next == claims_) {return Return::OK;}
    require(prepared_ && next == prepared_claims_ && !failed_, "Device mode switch was not prepared");
    const auto s = device_->state();
    const bool parked = std::all_of(next.begin(), next.end(), [](unsigned c) {return c == 0;});
    require(valid_sample(s) && (parked ? s.phase() == ipc::HOLD && s.hold_confirmed() : s.phase() == ipc::CONTROLLED) && s.session() == session_ && s.mode() == mode_,
      "Failed to confirm device mode: phase=" + ipc::DevicePhase_Name(s.phase()) + ", hold_confirmed=" + std::to_string(s.hold_confirmed()) + ", mode=" + ipc::ControlMode_Name(s.mode()));
    const bool from_servo_to_traj = claims_[0] == 2 && next[0] == 1 && !parked;
    const bool from_traj_to_servo = claims_[0] == 1 && next[0] == 2 && !parked;
    std::array<double, 4> prev_target{};
    bool prev_valid = false;
    if (from_servo_to_traj) {
      prev_valid = true;
      for (size_t i = 0; i < 3; ++i) {
        if (!std::isfinite(servo_command_[i]) || std::abs(servo_command_[i] - s.position(i)) > 0.25) {prev_valid = false;}
        else {prev_target[i] = std::clamp(servo_command_[i], lower_[i], upper_[i]);}
      }
    } else if (from_traj_to_servo && hold_latched_) {
      prev_valid = true;
      prev_target = held_target_;
    }
    const bool was_unclaimed = std::all_of(claims_.begin(), claims_.end(), [](unsigned c) {return c == 0;});
    initialize_commands(s);
    if (next[0] != claims_[0] || next[0] == 2 || was_unclaimed) {
      arm_recovery_idle_ = false;
      arm_recovery_anchor_captured_ = false;
    }
    if (next[3] != claims_[3] || was_unclaimed) {
      gripper_recovery_idle_ = false;
      gripper_recovery_anchor_captured_ = false;
    }
    if (arm_startup_idle_ && claims_[0] == 0 && !parked && next[0] == 1) {
      // 首次激活臂部轨迹控制器时记录独立的臂部启动锚点，不受夹爪控制器先后激活顺序影响。
      for (size_t i = 0; i < 3; ++i) {startup_anchor_[i] = command_[i];}
      arm_startup_hold_latched_ = false;
    } else if (next[0] != claims_[0] || next[0] == 2 || parked) {
      arm_startup_idle_ = false;
      arm_startup_hold_latched_ = false;
    }
    if (gripper_startup_idle_ && claims_[3] == 0 && !parked && next[3] == 1) {
      startup_anchor_[3] = command_[3];
      gripper_startup_hold_latched_ = false;
    } else if (next[3] != claims_[3] || parked) {
      gripper_startup_idle_ = false;
      gripper_startup_hold_latched_ = false;
    }
    if (from_servo_to_traj && prev_valid) {
      // 退出 Servo 回到轨迹控制器空闲保持时保留原目标，避免被纯 P 重力下垂实测值覆盖引起回落。
      held_target_ = prev_target;
      hold_anchor_ = command_;
      hold_latched_ = true;
    } else if (from_traj_to_servo && prev_valid) {
      for (size_t i = 0; i < 3; ++i) {servo_command_[i] = prev_target[i];}
      hold_latched_ = false;
    } else {
      hold_latched_ = false;
    }
    claims_ = next;
    parked_ = parked;
    prepared_ = false;
    last_cycle_ = mantis::monotonic_ns();
    operation_deadline_ = 0;
    switching_ = false;
    return Return::OK;
  } catch (const std::exception & e) {
    fail(e.what());
    switching_ = false;
    return Return::ERROR;
  }
}
}

PLUGINLIB_EXPORT_CLASS(mantis_hardware_interface::MantisSystem, hardware_interface::SystemInterface)
