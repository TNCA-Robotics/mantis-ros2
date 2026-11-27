/**
 * @file reference.hpp
 * @brief 声明 Mantis Servo 的有界参考生成器、制动轨迹与实测反馈判定器。
 * @details 参考层以 20 ms 周期生成三关节或 TCP 平移参考，使用 Ruckig 保证速度、加速度和 jerk 连续性，并在提交前验证跟随误差、完整制动路径与规划场景边界。
 *
 * @brief Declares the bounded reference generator, braking trajectory, and measured-feedback classifier for Mantis Servo.
 * @details The reference layer generates three-joint or TCP-translation references at a 20 ms period, uses Ruckig for velocity, acceleration, and jerk continuity, and validates following error, the complete braking path, and planning-scene boundaries before committing a sample.
 */

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include <Eigen/Geometry>
#include <ruckig/ruckig.hpp>

namespace mantis_servo
{
/// 三个主动机械臂关节按 J1、J2、J3 顺序排列的数值数组。<br> Numeric array for the three active arm joints in J1, J2, J3 order.
using Joints = std::array<double, 3>;
/// 三维关节或笛卡尔向量。<br> Three-dimensional joint or Cartesian vector.
using Vector = Eigen::Vector3d;
/// TCP 平移对 J1~J3 的 3×3 位置 Jacobian。<br> 3×3 positional Jacobian of TCP translation with respect to J1~J3.
using Jacobian = Eigen::Matrix3d;
/// 正运动学回调；输入 J1~J3 角度，输出基座到 TCP 的位姿和位置 Jacobian。<br> Forward-kinematics callback that maps J1~J3 angles to the base-to-TCP pose and positional Jacobian.
using Kinematics = std::function<bool(const Joints &, Eigen::Isometry3d &, Jacobian &)>;
/// 路径安全回调；只有整个离散关节路径均满足场景和包络约束时返回 true。<br> Path-safety callback that returns true only when the complete discretized joint path satisfies scene and envelope constraints.
using PathCheck = std::function<bool(const std::vector<Joints> &)>;

/**
 * @struct Limits
 * @brief 定义参考生成器的关节动态、周期和跟随误差边界。
 * @details 关节角单位为 rad，速度为 rad/s，加速度为 rad/s²，jerk 为 rad/s³；笛卡尔距离单位为 m，周期单位为 s。
 *
 * @brief Defines joint dynamics, cycle timing, and following-error boundaries for the reference generator.
 * @details Joint position is in rad, velocity in rad/s, acceleration in rad/s², and jerk in rad/s³; Cartesian distances are in m and periods are in s.
 */
struct Limits
{
  Joints lower{};                                ///< J1~J3 位置下限，单位为 rad。<br> Lower position limits for J1~J3 in rad.
  Joints upper{};                                ///< J1~J3 位置上限，单位为 rad。<br> Upper position limits for J1~J3 in rad.
  Joints velocity{0.15, 0.15, 0.15};            ///< J1~J3 速度绝对上限，单位为 rad/s。<br> Absolute velocity limits for J1~J3 in rad/s.
  Joints acceleration{0.6, 0.6, 0.6};           ///< J1~J3 加速度绝对上限，单位为 rad/s²。<br> Absolute acceleration limits for J1~J3 in rad/s².
  Joints jerk{3., 3., 3.};                      ///< J1~J3 jerk 绝对上限，单位为 rad/s³。<br> Absolute jerk limits for J1~J3 in rad/s³.
  double period{0.02};                           ///< 固定参考更新周期，单位为 s。<br> Fixed reference update period in s.
  double maximum_step{0.004};                    ///< 单周期最大关节位置增量，单位为 rad。<br> Maximum joint-position increment per cycle in rad.
  double joint_soft{0.08};                       ///< 开始缩放的关节跟随误差，单位为 rad。<br> Joint following error at which scaling begins, in rad.
  double joint_hard{0.18};                       ///< 禁止推进的关节跟随误差，单位为 rad。<br> Joint following error at which advance is prohibited, in rad.
  double cartesian_soft{0.025};                  ///< 开始缩放的 TCP 跟随误差，单位为 m。<br> TCP following error at which scaling begins, in m.
  double cartesian_hard{0.06};                   ///< 禁止推进的 TCP 跟随误差，单位为 m。<br> TCP following error at which advance is prohibited, in m.
  double linear_speed{0.02};                     ///< TCP 平移速度绝对上限，单位为 m/s。<br> Absolute TCP translational-speed limit in m/s.
};

/**
 * @struct ReferenceState
 * @brief 保存已提交的 J1~J3 参考位置及其一、二阶导数。
 *
 * @brief Stores committed reference positions for J1~J3 and their first and second derivatives.
 */
struct ReferenceState
{
  Joints position{};      ///< 参考关节角，单位为 rad。<br> Reference joint angles in rad.
  Joints velocity{};      ///< 参考关节速度，单位为 rad/s。<br> Reference joint velocities in rad/s.
  Joints acceleration{};  ///< 参考关节加速度，单位为 rad/s²。<br> Reference joint accelerations in rad/s².
};

/// 输入命令与内部 Ruckig 坐标所在的空间。<br> Space containing the input command and internal Ruckig coordinates.
enum class Space {
  joint,      ///< J1~J3 关节速度空间，单位为 rad/s。<br> J1~J3 joint-velocity space in rad/s.
  cartesian,  ///< TCP 平移速度空间，单位为 m/s，不控制角速度。<br> TCP translational-velocity space in m/s; angular velocity is not controlled.
};

/// 一次参考更新的安全结果。<br> Safety outcome of one reference update.
enum class StepResult {
  advanced,  ///< 已接受新的运动参考，并保存其完整制动计划。<br> A new moving reference was accepted and its complete braking plan was stored.
  braking,   ///< 未接受推进请求，已沿既有验证路径制动或保持静止。<br> The advance request was not accepted; braking or stationary holding followed the existing verified path.
  frozen,    ///< 当前状态或制动路径无法验证，输出不得继续更新。<br> The current state or braking path could not be verified, so output must not advance.
};

/**
 * @class Reference
 * @brief 生成可随时沿已验证路径停止的三关节参考状态。
 * @details 状态只在显式 reset() 或候选通过动态、跟随误差和 PathCheck 验证后改变。实测位置只参与速度缩放和包络检查，不直接覆盖已提交参考。
 * @note 同一对象必须由单线程按固定 limits.period 周期调用；类本身不提供并发保护。
 *
 * @brief Generates three-joint reference states that can stop at any time along a prevalidated path.
 * @details State changes only through an explicit reset() or after a candidate passes dynamic, following-error, and PathCheck validation. Measured positions participate only in speed scaling and envelope checks and never overwrite the committed reference directly.
 * @note One thread must call each object at the fixed limits.period cadence; the class provides no concurrency protection.
 */
class Reference
{
public:
  /**
   * @brief 构造参考生成器并校验全部限制参数。
   * @param limits 关节位置、动态、周期、步长和跟随误差限制。
   * @throws std::invalid_argument 任一限制非有限、非正、上下界倒置或软阈值不小于硬阈值时抛出。
   *
   * @brief Constructs a reference generator and validates every limit.
   * @param limits Joint-position, dynamic, period, step, and following-error limits.
   * @throws std::invalid_argument Thrown when any limit is non-finite or non-positive, bounds are reversed, or a soft threshold is not below its hard threshold.
   */
  explicit Reference(Limits limits);

  /**
   * @brief 从指定关节位置初始化参考并选择输入空间。
   * @details 初始位置允许在限位外最多 0.05 rad 以容纳实测偏差，提交前会钳制到限位；同时验证正运动学并清空速度、加速度和旧制动计划。
   * @param position J1~J3 初始位置，单位为 rad。
   * @param space 后续输入使用的关节或笛卡尔空间。
   * @param fk 正运动学与位置 Jacobian 回调。
   * @throws std::invalid_argument 输入非有限、越过可初始化范围或运动学无效时抛出。
   *
   * @brief Initializes the reference from a joint position and selects the input space.
   * @details The initial position may be at most 0.05 rad outside a limit to accommodate measured offset and is clamped before commit. Forward kinematics is validated, and velocity, acceleration, and the previous braking plan are cleared.
   * @param position Initial J1~J3 positions in rad.
   * @param space Joint or Cartesian space used by subsequent inputs.
   * @param fk Forward-kinematics and positional-Jacobian callback.
   * @throws std::invalid_argument Thrown for non-finite input, a position outside the initializable range, or invalid kinematics.
   */
  void reset(const Joints & position, Space space, const Kinematics & fk);

  /**
   * @brief 推进一个固定周期，或沿最近一次已验证的制动轨迹减速。
   * @details 候选参考必须满足关节限位、动态上限、最大步长、实测跟随包络及完整路径检查；任何推进候选都同时生成可停止轨迹后才提交。
   * @param velocity 三维关节速度或 TCP 平移速度请求，单位由当前 space() 决定。
   * @param actual J1~J3 实测位置，单位为 rad。
   * @param fk 正运动学与位置 Jacobian 回调。
   * @param check 完整候选与制动路径的安全检查回调。
   * @return advanced 表示推进成功，braking 表示沿安全制动路径更新，frozen 表示不能安全更新。
   *
   * @brief Advances one fixed cycle or decelerates along the most recently validated braking trajectory.
   * @details A candidate must satisfy joint bounds, dynamic limits, maximum step, the measured following envelope, and complete path checks. Every advancing candidate also creates a stoppable trajectory before it is committed.
   * @param velocity Three-dimensional joint velocity or TCP translational-velocity request, with units determined by the current space().
   * @param actual Measured J1~J3 positions in rad.
   * @param fk Forward-kinematics and positional-Jacobian callback.
   * @param check Safety callback for the complete candidate and braking path.
   * @return advanced for a successful advance, braking for an update along the safe braking path, or frozen when no safe update is possible.
   */
  StepResult step(const Vector & velocity, const Joints & actual, const Kinematics & fk, const PathCheck & check);
  /// 返回最近一次提交的参考状态。<br> Returns the latest committed reference state.
  const ReferenceState & state() const {return state_;}

  /// 返回当前输入空间。<br> Returns the active input space.
  Space space() const {return space_;}

  /**
   * @brief 判断参考速度和加速度是否均已收敛到零。
   * @return 已初始化且速度范数小于 1e-9、加速度范数小于 1e-8 时返回 true。
   *
   * @brief Reports whether reference velocity and acceleration have both converged to zero.
   * @return true when initialized and the velocity norm is below 1e-9 and acceleration norm below 1e-8.
   */
  bool stopped() const;

  /// 返回最近一次推进采用的速度缩放比例 [0, 1]。<br> Returns the velocity scale [0, 1] used by the latest advance.
  double scale() const {return scale_;}

  /// 返回最近一次安全决策的诊断原因。<br> Returns the diagnostic reason for the latest safety decision.
  const std::string & reason() const {return reason_;}

  /**
   * @brief 返回从当前参考点开始尚未执行的制动关节路径。
   * @return 以当前参考位置开头、按时间递增排列的 J1~J3 离散路径。
   *
   * @brief Returns the unexecuted braking joint path beginning at the current reference point.
   * @return Time-ordered discrete J1~J3 path beginning with the current reference position.
   */
  std::vector<Joints> stopping_path() const;

private:
  /// 同时保存 Ruckig 坐标样本及其映射后的关节状态。<br> Stores a Ruckig coordinate sample together with its mapped joint state.
  struct Sample
  {
    ReferenceState joints;    ///< 映射后的 J1~J3 参考状态。<br> Mapped J1~J3 reference state.
    Joints coordinate{};      ///< 当前 Ruckig 坐标，单位由 Space 决定。<br> Current Ruckig coordinate, with units determined by Space.
    Joints velocity{};        ///< Ruckig 坐标速度。<br> Ruckig coordinate velocity.
    Joints acceleration{};    ///< Ruckig 坐标加速度。<br> Ruckig coordinate acceleration.
  };
  /// 已验证制动轨迹、离散关节路径与执行进度。<br> Validated braking trajectory, discretized joint path, and execution progress.
  struct Stop
  {
    ruckig::Trajectory<3> trajectory;                 ///< Ruckig 三轴制动轨迹。<br> Three-axis Ruckig braking trajectory.
    std::vector<std::pair<double, Joints>> path;      ///< 以秒和关节位置组成的离散制动路径。<br> Discrete braking path of seconds and joint positions.
    double elapsed{0};                               ///< 已执行的制动时间，单位为 s。<br> Executed braking time in s.
    bool valid{false};                               ///< 轨迹与完整路径是否已通过验证。<br> Whether the trajectory and complete path have been validated.
  };

  /**
   * @brief 从当前内部状态构造速度控制 Ruckig 输入。
   * @param target 目标关节速度或 TCP 平移速度。
   * @param inverse 当前位置 Jacobian 的逆；关节空间中使用单位阵。
   * @return 带有当前状态、目标速度和动态限制的三轴输入参数。
   *
   * @brief Builds velocity-control Ruckig input from the current internal state.
   * @param target Target joint velocity or TCP translational velocity.
   * @param inverse Inverse of the current positional Jacobian; identity in joint space.
   * @return Three-axis input parameters containing current state, target velocity, and dynamic limits.
   */
  ruckig::InputParameter<3> input(const Vector & target, const Jacobian & inverse) const;

  /**
   * @brief 在指定时刻采样 Ruckig 轨迹并映射为关节状态。
   * @param trajectory 待采样轨迹。
   * @param time 自轨迹起点起的时间，单位为 s。
   * @param seed 笛卡尔局部逆解使用的 J1~J3 种子。
   * @param fk 正运动学与位置 Jacobian 回调。
   * @param output 输出坐标与关节样本。
   * @return 所有数值、局部逆解和动态映射均有效时返回 true。
   *
   * @brief Samples a Ruckig trajectory at the requested time and maps it to joint state.
   * @param trajectory Trajectory to sample.
   * @param time Time from the trajectory origin in s.
   * @param seed J1~J3 seed for Cartesian local inverse kinematics.
   * @param fk Forward-kinematics and positional-Jacobian callback.
   * @param output Output coordinate and joint sample.
   * @return true when every numeric value, local inverse solution, and dynamic mapping is valid.
   */
  bool sample(const ruckig::Trajectory<3> &, double, const Joints &, const Kinematics &, Sample &);

  /**
   * @brief 检查一个关节样本相对前一状态和实测位置是否可执行。
   * @param next 候选关节状态。
   * @param previous 前一已提交或已验证状态。
   * @param actual J1~J3 实测位置。
   * @param duration 两样本间隔，单位为 s。
   * @return 候选满足数值、限位、动态、步长和跟随误差约束时返回 true。
   *
   * @brief Checks whether a joint sample is executable relative to the previous state and measured position.
   * @param next Candidate joint state.
   * @param previous Previously committed or validated state.
   * @param actual Measured J1~J3 positions.
   * @param duration Interval between samples in s.
   * @return true when the candidate satisfies numeric, bound, dynamic, step, and following-error constraints.
   */
  bool allowed(const ReferenceState &, const ReferenceState &, const Joints &, double) const;

  /**
   * @brief 为候选样本生成并逐点验证停止轨迹。
   * @param start 制动起点样本。
   * @param input 生成候选时使用的 Ruckig 输入副本。
   * @param actual J1~J3 实测位置。
   * @param fk 正运动学与位置 Jacobian 回调。
   * @param plan 输出的制动计划。
   * @return 轨迹可在 2 s 内停止且全部 10 ms 样本满足动态和位置余量时返回 true。
   *
   * @brief Generates and pointwise validates a stopping trajectory for a candidate sample.
   * @param start Braking-origin sample.
   * @param input Copy of the Ruckig input used to generate the candidate.
   * @param actual Measured J1~J3 positions.
   * @param fk Forward-kinematics and positional-Jacobian callback.
   * @param plan Output braking plan.
   * @return true when the trajectory stops within 2 s and every 10 ms sample satisfies dynamics and positional margin.
   */
  bool make_stop(const Sample &, ruckig::InputParameter<3>, const Joints &, const Kinematics &, Stop &);

  /**
   * @brief 沿已保存制动轨迹推进一个周期。
   * @param actual J1~J3 实测位置。
   * @param fk 正运动学与位置 Jacobian 回调。
   * @param check 本周期路径安全检查回调。
   * @return braking 表示成功制动或静止保持，frozen 表示本周期无法验证。
   *
   * @brief Advances one cycle along the stored braking trajectory.
   * @param actual Measured J1~J3 positions.
   * @param fk Forward-kinematics and positional-Jacobian callback.
   * @param check Safety callback for this cycle's path.
   * @return braking for successful braking or stationary holding, or frozen when this cycle cannot be validated.
   */
  StepResult brake(const Joints &, const Kinematics &, const PathCheck &);

  /**
   * @brief 原子式提交一个已验证样本到全部内部参考字段。
   * @param sample 已验证的坐标与关节样本。
   *
   * @brief Atomically commits a validated sample to all internal reference fields.
   * @param sample Validated coordinate and joint sample.
   */
  void accept(const Sample &);
  Limits limits_;                   ///< 构造时冻结的参考与安全限制。<br> Reference and safety limits fixed at construction.
  ReferenceState state_;            ///< 最近一次提交的 J1~J3 参考状态。<br> Latest committed J1~J3 reference state.
  Joints coordinate_{};             ///< 当前 Ruckig 坐标。<br> Current Ruckig coordinate.
  Joints velocity_{};               ///< 当前 Ruckig 坐标速度。<br> Current Ruckig coordinate velocity.
  Joints acceleration_{};           ///< 当前 Ruckig 坐标加速度。<br> Current Ruckig coordinate acceleration.
  Space space_{Space::joint};        ///< 当前输入和 Ruckig 坐标空间。<br> Current input and Ruckig coordinate space.
  Stop stop_;                        ///< 最近一次候选附带的已验证制动计划。<br> Validated braking plan attached to the latest candidate.
  double scale_{1};                  ///< 最近一次速度推进使用的无量纲缩放值。<br> Dimensionless scale used by the latest velocity advance.
  bool initialized_{false};          ///< reset() 是否已成功完成。<br> Whether reset() has completed successfully.
  std::string reason_;               ///< 最近一次安全决策的诊断原因。<br> Diagnostic reason for the latest safety decision.
};

/**
 * @class Feedback
 * @brief 按 hardwared 单调采样时刻跟踪反馈新鲜度与实测静止状态。
 * @details 仅接受时间戳严格递增且未过期的有限样本；重复快照不会增加样本计数，也不会推进静止确认窗口。
 * @note sample_time 与 now 必须来自同一单调时钟域，单位均为 s。
 *
 * @brief Tracks feedback freshness and measured stationarity using hardwared monotonic sample times.
 * @details Only finite, unexpired samples with strictly increasing timestamps are accepted. Repeated snapshots neither increment the sample count nor advance the stationarity confirmation window.
 * @note sample_time and now must use the same monotonic clock domain and are both expressed in s.
 */
class Feedback
{
public:
  /**
   * @brief 接受一份新的实测位置和速度样本。
   * @param position J1~J3 实测位置，单位为 rad。
   * @param velocity J1~J3 实测速度，单位为 rad/s。
   * @param sample_time hardwared 单调采样时刻，单位为 s。
   * @param now 当前主机单调时刻，单位为 s。
   * @return 样本有限、时间递增、不来自未来且年龄不超过 maximum_age 时返回 true。
   *
   * @brief Accepts a new measured position and velocity sample.
   * @param position Measured J1~J3 positions in rad.
   * @param velocity Measured J1~J3 velocities in rad/s.
   * @param sample_time hardwared monotonic sample time in s.
   * @param now Current host monotonic time in s.
   * @return true when the sample is finite, newer, not from the future, and no older than maximum_age.
   */
  bool accept(const Joints & position, const Joints & velocity, double sample_time, double now);

  /**
   * @brief 判断最近样本是否仍在给定年龄窗口内。
   * @param now 当前单调时刻，单位为 s。
   * @param timeout 最大允许年龄，单位为 s。
   * @return 已接受样本且年龄位于 [0, timeout] 时返回 true。
   *
   * @brief Reports whether the latest sample remains within the requested age window.
   * @param now Current monotonic time in s.
   * @param timeout Maximum allowed age in s.
   * @return true when a sample has been accepted and its age is within [0, timeout].
   */
  bool fresh(double now, double timeout) const;

  /**
   * @brief 判断反馈是否新鲜且已满足连续静止确认条件。
   * @param now 当前单调时刻，单位为 s。
   * @param timeout 最大允许样本年龄，单位为 s。
   * @return 至少四个连续静止样本覆盖 stationary_duration 且反馈新鲜时返回 true。
   *
   * @brief Reports whether feedback is fresh and the continuous stationarity confirmation criteria are met.
   * @param now Current monotonic time in s.
   * @param timeout Maximum allowed sample age in s.
   * @return true when at least four consecutive stationary samples span stationary_duration and feedback is fresh.
   */
  bool stationary(double now, double timeout) const;
  /// 返回最近接受样本的单调时刻（s，无样本时为 0）。<br> Returns the monotonic time (s) of the latest sample, or 0 if none.
  double sample_time() const {return sample_time_;}

  /// 返回已接受的唯一反馈样本累计数。<br> Returns the count of unique feedback samples accepted.
  uint64_t samples() const {return samples_;}

  /// 返回最近接受的 J1~J3 实测位置（rad）。<br> Returns the latest accepted J1~J3 positions (rad).
  const Joints & position() const {return position_;}
  double stationary_velocity{0.035};  ///< 静止速度阈值，单位为 rad/s。<br> Stationary velocity threshold in rad/s.
  double stationary_position{0.003};  ///< 相对静止锚点的最大偏移，单位为 rad。<br> Maximum displacement from the stationary anchor in rad.
  double stationary_duration{0.25};   ///< 连续静止确认时长，单位为 s。<br> Continuous stationarity confirmation duration in s.
  double maximum_age{1.5};            ///< accept() 接受的最大样本年龄，单位为 s。<br> Maximum sample age accepted by accept(), in s.
private:
  Joints position_{};                 ///< 最近接受的 J1~J3 位置。<br> Latest accepted J1~J3 positions.
  Joints stationary_origin_{};        ///< 当前静止观察窗口的锚点。<br> Anchor of the current stationarity observation window.
  double sample_time_{0};             ///< 最近接受的单调采样时刻，单位为 s。<br> Latest accepted monotonic sample time in s.
  double stationary_since_{0};        ///< 当前静止窗口的起始采样时刻，单位为 s。<br> Sample time at which the current stationary window began, in s.
  unsigned stationary_samples_{0};    ///< 锚点范围内的连续后续样本数。<br> Number of consecutive subsequent samples within the anchor envelope.
  uint64_t samples_{0};               ///< 已接受的唯一样本累计数。<br> Cumulative count of unique accepted samples.
};
}
