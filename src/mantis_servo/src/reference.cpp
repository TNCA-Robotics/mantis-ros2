/**
 * @file reference.cpp
 * @brief 实现 Mantis Servo 的有界参考生成、制动验证和反馈静止判定。
 * @details 运动候选只有在动态限制、实测跟随包络以及完整候选与制动路径均通过验证后才提交，失败路径保持最后一份已验证状态。
 *
 * @brief Implements bounded reference generation, braking validation, and feedback stationarity classification for Mantis Servo.
 * @details Motion candidates are committed only after dynamic limits, the measured following envelope, and the complete candidate and braking paths all pass validation; failure paths retain the latest validated state.
 */

#include "mantis_servo/reference.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <Eigen/LU>

namespace mantis_servo
{
namespace
{
bool finite(const Joints & q)
{return std::all_of(q.begin(), q.end(), [](double x) {return std::isfinite(x);});}
bool positive(double x) {return std::isfinite(x) && x > 0;}
double envelope(double error, double soft, double hard)
{return std::clamp((hard - error) / (hard - soft), 0., 1.);}
Vector vector(const Joints & q) {return Eigen::Map<const Vector>(q.data());}
Joints array(const Vector & q) {return {q.x(), q.y(), q.z()};}
bool invert(const Jacobian & j, Jacobian & inverse)
{
  if (!j.allFinite()) {return false;}
  const auto lu = j.fullPivLu();
  if (!lu.isInvertible() || lu.rcond() < 1e-7) {return false;}
  inverse = lu.inverse();
  return inverse.allFinite();
}
}

/**
 * @brief 构造参考生成器并校验全部限制参数。
 * @param limits 关节位置、动态、周期、步长和跟随误差限制。
 * @throws std::invalid_argument 任一限制非有限、非正、上下界倒置或软阈值不小于硬阈值时抛出。
 *
 * @brief Constructs a reference generator and validates every limit.
 * @param limits Joint-position, dynamic, period, step, and following-error limits.
 * @throws std::invalid_argument Thrown when any limit is non-finite or non-positive, bounds are reversed, or a soft threshold is not below its hard threshold.
 */
Reference::Reference(Limits limits) : limits_(limits)
{
  for (double value : {limits.period, limits.maximum_step, limits.joint_soft, limits.joint_hard,
    limits.cartesian_soft, limits.cartesian_hard, limits.linear_speed})
  {if (!positive(value)) {throw std::invalid_argument("Reference limits must be finite positive numbers");}}
  if (limits.joint_soft >= limits.joint_hard || limits.cartesian_soft >= limits.cartesian_hard) {
    throw std::invalid_argument("Soft thresholds must be strictly less than hard thresholds");
  }
  for (size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(limits.lower[i]) || !std::isfinite(limits.upper[i]) || limits.lower[i] >= limits.upper[i] ||
      !positive(limits.velocity[i]) || !positive(limits.acceleration[i]) || !positive(limits.jerk[i]))
    {throw std::invalid_argument("Invalid joint position or dynamic limits");}
  }
}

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
void Reference::reset(const Joints & q, Space space, const Kinematics & fk)
{
  if (!finite(q)) {throw std::invalid_argument("Invalid reference initial position");}
  auto bounded = q;
  for (size_t i = 0; i < 3; ++i) {
    if (q[i] < limits_.lower[i] - 0.25 || q[i] > limits_.upper[i] + 0.25) {throw std::invalid_argument("Reference initial position exceeds joint limits");}
    bounded[i] = std::clamp(q[i], limits_.lower[i], limits_.upper[i]);
  }
  Eigen::Isometry3d pose;
  Jacobian j;
  if (!fk(bounded, pose, j)) {throw std::invalid_argument("Invalid kinematics during reference initialization");}
  state_ = {bounded, {}, {}};
  space_ = space;
  coordinate_ = space == Space::joint ? bounded : array(pose.translation());
  velocity_ = acceleration_ = {};
  stop_ = {};
  initialized_ = true;
  scale_ = 1;
  reason_.clear();
}

/**
 * @brief 判断参考速度和加速度是否均已收敛到零。
 * @return 已初始化且速度范数小于 1e-9、加速度范数小于 1e-8 时返回 true。
 *
 * @brief Reports whether reference velocity and acceleration have both converged to zero.
 * @return true when initialized and the velocity norm is below 1e-9 and acceleration norm below 1e-8.
 */
bool Reference::stopped() const
{return initialized_ && vector(velocity_).norm() < 1e-9 && vector(acceleration_).norm() < 1e-8;}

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
ruckig::InputParameter<3> Reference::input(const Vector & target, const Jacobian & inverse) const
{
  ruckig::InputParameter<3> in;
  in.control_interface = ruckig::ControlInterface::Velocity;
  in.synchronization = ruckig::Synchronization::Time;
  in.current_position = coordinate_;
  in.current_velocity = velocity_;
  in.current_acceleration = acceleration_;
  in.target_velocity = array(target);
  in.target_acceleration = {};
  in.max_velocity = limits_.velocity;
  in.max_acceleration = limits_.acceleration;
  in.max_jerk = limits_.jerk;
  if (space_ == Space::cartesian) {
    const Vector weights = target.cwiseAbs().cwiseMax(vector(velocity_).cwiseAbs()).cwiseMax(
      0.1 * vector(acceleration_).cwiseAbs()).cwiseMax(1e-9);
    const Vector joint_weights = inverse.cwiseAbs() * weights;
    double acceleration_time = 1e-9, jerk_time = 1e-9;
    for (size_t i = 0; i < 3; ++i) {
      // 曲率会产生附加关节加速度与 jerk，预留预算后仍逐点检查映射结果。
      acceleration_time = std::max(acceleration_time, joint_weights[i] / (0.4 * limits_.acceleration[i]));
      jerk_time = std::max(jerk_time, joint_weights[i] / (0.4 * limits_.jerk[i]));
      in.max_velocity[i] = limits_.linear_speed;
    }
    // 三轴共用最终时间尺度，使固定方向的加速和制动保留共线性。
    for (size_t i = 0; i < 3; ++i) {
      in.max_acceleration[i] = weights[i] / acceleration_time;
      in.max_jerk[i] = weights[i] / jerk_time;
    }
  }
  return in;
}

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
bool Reference::sample(const ruckig::Trajectory<3> & trajectory, double t, const Joints & seed,
  const Kinematics & fk, Sample & out)
{
  trajectory.at_time(t, out.coordinate, out.velocity, out.acceleration);
  if (!finite(out.coordinate) || !finite(out.velocity) || !finite(out.acceleration)) {reason_ = "Trajectory contains non-finite values"; return false;}
  if (space_ == Space::joint) {
    out.joints = {out.coordinate, out.velocity, out.acceleration};
    return true;
  }
  if (vector(out.velocity).norm() > limits_.linear_speed + 1e-9) {reason_ = "TCP velocity limit exceeded: " + std::to_string(vector(out.velocity).norm()); return false;}
  out.joints.position = seed;
  Eigen::Isometry3d pose;
  Jacobian j, inverse;
  bool converged = false;
  for (int iteration = 0; iteration < 10; ++iteration) {
    if (!fk(out.joints.position, pose, j) || !invert(j, inverse)) {reason_ = "Position Jacobian is not invertible"; return false;}
    const Vector error = vector(out.coordinate) - pose.translation();
    if (error.norm() < 1e-11) {converged = true; break;}
    const Vector dq = inverse * error;
    if (!dq.allFinite() || dq.cwiseAbs().maxCoeff() > 0.2) {reason_ = "Position IK local step size exceeded"; return false;}
    for (size_t i = 0; i < 3; ++i) {out.joints.position[i] += dq[i];}
  }
  if (!converged) {reason_ = "Position IK failed to converge"; return false;}
  const Vector velocity = inverse * vector(out.velocity);
  constexpr double epsilon = 1e-4;
  Joints ahead = out.joints.position, behind = ahead;
  for (size_t i = 0; i < 3; ++i) {ahead[i] += epsilon * velocity[i]; behind[i] -= epsilon * velocity[i];}
  Jacobian ja, jb;
  if (!fk(ahead, pose, ja) || !fk(behind, pose, jb)) {reason_ = "Failed to compute Jacobian derivative"; return false;}
  const Vector acceleration = inverse * (vector(out.acceleration) - (ja - jb) * velocity / (2 * epsilon));
  out.joints.velocity = array(velocity);
  out.joints.acceleration = array(acceleration);
  if (!finite(out.joints.velocity) || !finite(out.joints.acceleration)) {reason_ = "Joint dynamic mapping contains non-finite values"; return false;}
  return true;
}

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
bool Reference::allowed(const ReferenceState & next, const ReferenceState & previous,
  const Joints & actual, double dt) const
{
  for (size_t i = 0; i < 3; ++i) {
    const double next_err = std::abs(next.position[i] - actual[i]);
    const double prev_err = std::abs(previous.position[i] - actual[i]);
    const bool following_ok = next_err <= limits_.joint_hard || next_err <= prev_err + 1e-9;
    if (!std::isfinite(next.position[i]) || !std::isfinite(next.velocity[i]) || !std::isfinite(next.acceleration[i]) ||
      next.position[i] < limits_.lower[i] || next.position[i] > limits_.upper[i] ||
      !following_ok ||
      std::abs(next.velocity[i]) > limits_.velocity[i] + 1e-8 ||
      std::abs(next.acceleration[i]) > limits_.acceleration[i] + 1e-8 ||
      std::abs(next.acceleration[i] - previous.acceleration[i]) > limits_.jerk[i] * dt + 1e-6 ||
      std::abs(next.position[i] - previous.position[i]) > limits_.maximum_step)
    {return false;}
  }
  return true;
}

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
bool Reference::make_stop(const Sample & start, ruckig::InputParameter<3> in,
  const Joints & actual, const Kinematics & fk, Stop & plan)
{
  in.current_position = start.coordinate;
  in.current_velocity = start.velocity;
  in.current_acceleration = start.acceleration;
  in.target_velocity = {};
  ruckig::Ruckig<3> generator;
  if (generator.calculate(in, plan.trajectory) < 0) {reason_ = "Ruckig braking trajectory calculation failed"; return false;}
  const double duration = plan.trajectory.get_duration();
  if (!std::isfinite(duration) || duration > 2.) {reason_ = "Braking duration exceeded limit"; return false;}
  plan.path = {{0., start.joints.position}};
  auto previous = start.joints;
  double last = 0;
  for (double t = std::min(0.01, duration); t > last; t = std::min(t + 0.01, duration)) {
    Sample point;
    if (!sample(plan.trajectory, t, previous.position, fk, point)) {reason_ = "Braking: " + reason_; return false;}
    if (!allowed(point.joints, previous, actual, t - last)) {reason_ = "Braking constrained by joint dynamics or following envelope"; return false;}
    for (size_t i = 0; i < 3; ++i) {
      const double padding = 0.5 * limits_.velocity[i] * (t - last);
      const double lo = std::max(limits_.lower[i], actual[i] - limits_.joint_hard);
      const double hi = std::min(limits_.upper[i], actual[i] + limits_.joint_hard);
      // 仅对正在逼近的一侧边界施加采样间余量，避免停在限位处时把远离限位的反向点动也拦截（进得去退不出来）。
      const bool moving_down = point.joints.position[i] < previous.position[i] - 1e-12 || previous.velocity[i] < -1e-9;
      const bool moving_up = point.joints.position[i] > previous.position[i] + 1e-12 || previous.velocity[i] > 1e-9;
      if ((moving_down && std::min(previous.position[i], point.joints.position[i]) - padding < lo) ||
        (moving_up && std::max(previous.position[i], point.joints.position[i]) + padding > hi))
      {reason_ = "Insufficient braking position margin"; return false;}
    }
    plan.path.emplace_back(t, point.joints.position);
    previous = point.joints;
    last = t;
  }
  plan.valid = true;
  return true;
}

/**
 * @brief 原子式提交一个已验证样本到全部内部参考字段。
 * @param sample 已验证的坐标与关节样本。
 *
 * @brief Atomically commits a validated sample to all internal reference fields.
 * @param sample Validated coordinate and joint sample.
 */
void Reference::accept(const Sample & point)
{state_ = point.joints; coordinate_ = point.coordinate; velocity_ = point.velocity; acceleration_ = point.acceleration;}

/**
 * @brief 返回从当前参考点开始尚未执行的制动关节路径。
 * @return 以当前参考位置开头、按时间递增排列的 J1~J3 离散路径。
 *
 * @brief Returns the unexecuted braking joint path beginning at the current reference point.
 * @return Time-ordered discrete J1~J3 path beginning with the current reference position.
 */
std::vector<Joints> Reference::stopping_path() const
{
  std::vector<Joints> result{state_.position};
  for (const auto & point : stop_.path) {if (point.first > stop_.elapsed) {result.push_back(point.second);}}
  return result;
}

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
StepResult Reference::brake(const Joints & actual, const Kinematics & fk, const PathCheck & check)
{
  if (!allowed(state_, state_, actual, limits_.period)) {return StepResult::frozen;}
  // 静止保持无需反复验证同一碰撞姿态；运动候选仍检查完整制动距离。
  if (stopped()) {return StepResult::braking;}
  if (!stop_.valid) {return StepResult::frozen;}
  const double t = std::min(stop_.elapsed + limits_.period, stop_.trajectory.get_duration());
  Sample next;
  if (!sample(stop_.trajectory, t, state_.position, fk, next) || !allowed(next.joints, state_, actual, limits_.period)) {return StepResult::frozen;}
  // 制动阶段只复核本周期即将执行的路径，避免每周期重复扫描剩余整段轨迹。
  if (!check({state_.position, next.joints.position})) {return StepResult::frozen;}
  accept(next);
  stop_.elapsed = t;
  return StepResult::braking;
}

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
StepResult Reference::step(const Vector & request, const Joints & actual, const Kinematics & fk, const PathCheck & check)
{
  reason_.clear();
  if (!initialized_ || !finite(actual) || !request.allFinite()) {reason_ = "Invalid reference or input"; return StepResult::frozen;}
  Eigen::Isometry3d pose, actual_pose;
  Jacobian j, actual_j, inverse = Jacobian::Identity();
  if (!fk(state_.position, pose, j) || !fk(actual, actual_pose, actual_j)) {reason_ = "Invalid kinematics"; return StepResult::frozen;}
  scale_ = envelope((pose.translation() - actual_pose.translation()).norm(), limits_.cartesian_soft, limits_.cartesian_hard);
  for (size_t i = 0; i < 3; ++i) {scale_ = std::min(scale_, envelope(std::abs(state_.position[i] - actual[i]), limits_.joint_soft, limits_.joint_hard));}
  const bool cartesian_invertible = space_ == Space::joint || invert(j, inverse);
  if (cartesian_invertible && request.norm() > 1e-12 && scale_ > 0) {
    Vector command = request;
    // TCP 目标保留 0.1% 速度余量，覆盖曲率更新引起的制动峰值变化；轨迹继续检查完整硬上限。
    if (space_ == Space::cartesian) {command *= std::min(1., 0.999 * limits_.linear_speed / command.norm());}
    const Vector qv = inverse * command;
    for (size_t i = 0; i < 3; ++i) {scale_ = std::min(scale_, limits_.velocity[i] / std::max(std::abs(qv[i]), 1e-15));}
    // 映射曲率会改变制动余量；从同一已提交状态尝试较小速度，保留完整动态与路径验证。
    for (double reduction : {1., 0.5, 0.25, 0.125, 0.0625}) {
      const auto in = input(reduction * scale_ * command, inverse);
      ruckig::Ruckig<3> generator;
      ruckig::Trajectory<3> trajectory;
      Sample next;
      Stop stop;
      bool admissible = false;
      if (generator.calculate(in, trajectory) < 0) {reason_ = "Ruckig candidate trajectory calculation failed";}
      else if (!sample(trajectory, limits_.period, state_.position, fk, next)) {reason_ = "Candidate: " + reason_;}
      else if (!allowed(next.joints, state_, actual, limits_.period)) {reason_ = "Candidate constrained by joint dynamics or following envelope";}
      else {admissible = make_stop(next, in, actual, fk, stop);}
      if (admissible) {
        std::vector<Joints> path{state_.position, next.joints.position};
        for (const auto & point : stop.path) {path.push_back(point.second);}
        if (check(path)) {
          accept(next); stop_ = std::move(stop); scale_ *= reduction; reason_.clear();
          return StepResult::advanced;
        }
        reason_ = "Candidate or braking path constrained by planning scene or TCP envelope";
        break;
      }
    }
    reason_ += "; braking along verified path";
  } else {reason_ = request.norm() < 1e-12 ? "Stopping reference advance" : "Advance limited by following error or singularity";}
  const auto result = brake(actual, fk, check);
  if (result == StepResult::frozen) {reason_ = "Current state or braking path could not be verified; freezing output";}
  return result;
}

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
bool Feedback::accept(const Joints & position, const Joints & velocity, double stamp, double now)
{
  if (!finite(position) || !finite(velocity) || !std::isfinite(stamp) || !std::isfinite(now) || stamp <= sample_time_ || stamp > now || now - stamp > maximum_age) {return false;}
  const double dt = sample_time_ > 0 ? stamp - sample_time_ : 0.;
  bool stationary = sample_time_ > 0 && dt <= 0.30;
  for (size_t i = 0; i < 3; ++i) {
    const double step = sample_time_ > 0 ? std::abs(position[i] - position_[i]) : 0.;
    const bool single_tick = step <= 0.002;
    stationary &= std::abs(velocity[i]) <= stationary_velocity || single_tick;
    if (sample_time_ > 0) {stationary &= (step / dt <= stationary_velocity) || single_tick;}
    stationary &= std::abs(position[i] - stationary_origin_[i]) <= stationary_position;
  }
  if (!stationary) {stationary_since_ = stamp; stationary_origin_ = position; stationary_samples_ = 0;}
  else {++stationary_samples_;}
  position_ = position;
  sample_time_ = stamp;
  ++samples_;
  return true;
}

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
bool Feedback::fresh(double now, double timeout) const
{return sample_time_ > 0 && now >= sample_time_ && now - sample_time_ <= timeout;}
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
bool Feedback::stationary(double now, double timeout) const
{return fresh(now, timeout) && stationary_samples_ >= 4 && sample_time_ - stationary_since_ >= stationary_duration;}
}
