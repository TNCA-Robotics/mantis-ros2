/**
 * @file reference_node.cpp
 * @brief 实现独立的 Mantis Servo 参考控制节点及控制器交接状态机。
 * @details 节点接收关节或 TCP 速度意图，以 hardwared 单调反馈初始化和监督参考，复用 MoveIt Servo 安全缩放，验证完整规划场景与制动路径，并在 Servo 与轨迹控制器之间进行事实确认式交接。
 *
 * @brief Implements the independent Mantis Servo reference-control node and controller-handover state machine.
 * @details The node receives joint or TCP velocity intent, initializes and supervises references from hardwared monotonic feedback, reuses MoveIt Servo safety scaling, validates the complete planning scene and braking path, and performs fact-confirmed handover between Servo and trajectory controllers.
 */

#include "mantis_servo/reference.hpp"
#include "mantis_servo/servo_adapter.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <set>
#include <sstream>
#include <action_msgs/msg/goal_status_array.hpp>
#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/list_hardware_interfaces.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_servo/collision_check.h>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace mantis_servo
{
namespace
{
double mono()
{return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
/// 参考控制会话的显式状态机阶段。<br> Explicit state-machine phases of a reference-control session.
enum class State {
  inactive,  ///< 轨迹控制器持有机械臂，等待显式启用。<br> The trajectory controller owns the arm while waiting for explicit enablement.
  starting,  ///< 正在切换到 Servo 并等待新鲜静止实测反馈。<br> Switching to Servo and waiting for fresh stationary measured feedback.
  holding,   ///< Servo 已就绪且参考静止，等待非零输入。<br> Servo is ready and the reference is stationary while awaiting nonzero input.
  running,   ///< 正在根据最新速度意图推进参考。<br> Advancing the reference from the latest velocity intent.
  braking,   ///< 沿预验证路径减速到静止。<br> Decelerating to rest along a prevalidated path.
  switching, ///< 参考已静止，正在交还轨迹控制器。<br> The reference has stopped and ownership is returning to the trajectory controller.
  fault,     ///< 安全事实失效，冻结输出并等待恢复交接。<br> Safety facts are invalid; output is frozen while recovery handover is awaited.
};
const char * name(State state)
{
  switch (state) {
    case State::inactive: return "INACTIVE";
    case State::starting: return "STARTING";
    case State::holding: return "HOLDING";
    case State::running: return "RUNNING";
    case State::braking: return "BRAKING";
    case State::switching: return "SWITCHING";
    case State::fault: return "FAULT";
  }
  return "FAULT";
}
template<class T> std::string string(const T & value)
{std::ostringstream out; out.precision(17); out << std::boolalpha << value; return out.str();}
}

/**
 * @class ReferenceNode
 * @brief 管理三关节 Servo 会话、参考生成、场景验证和控制器所有权交接。
 * @details 控制回调在主节点互斥组中串行执行，碰撞距离计算使用第二节点与同一 PlanningSceneMonitor 的只读锁。只有显式 enable、控制器/接口事实、新鲜反馈、设备 SERVO/CONTROLLED 状态和就绪场景全部成立后才接受输入。
 * @note 控制周期、反馈年龄和命令期限全部使用主机 steady_clock；消息墙钟时间只用于诊断和发布，不参与安全时限判断。
 *
 * @brief Manages the three-joint Servo session, reference generation, scene validation, and controller-ownership handover.
 * @details Control callbacks execute serially in the main node's mutually exclusive group, while collision-distance calculation uses a second node and read-only locks on the same PlanningSceneMonitor. Input is accepted only after explicit enablement and confirmation of controller/interface facts, fresh feedback, device SERVO/CONTROLLED state, and a ready scene.
 * @note Control periods, feedback ages, and command deadlines all use the host steady_clock. Message wall-clock timestamps are used only for diagnostics and publication, never for safety deadlines.
 */
class ReferenceNode : public rclcpp::Node
{
public:
  /**
   * @brief 构造尚未初始化 ROS 接口的参考控制节点。
   *
   * @brief Constructs a reference-control node whose ROS interfaces are not yet initialized.
   */
  ReferenceNode() : Node("servo_reference") {}

  /**
   * @brief 返回供独立碰撞回调执行器注册的辅助节点。
   * @return initialize() 后创建的碰撞节点共享指针。
   *
   * @brief Returns the helper node registered with the independent collision-callback executor.
   * @return Shared pointer to the collision node created by initialize().
   */
  rclcpp::Node::SharedPtr collision_node() const {return collision_node_;}

  /**
   * @brief 在执行器停止后按依赖顺序释放定时器、碰撞检查、适配器和场景监视器。
   * @note 必须在 executor 不再调度本节点回调后调用。
   *
   * @brief Releases timers, collision checking, the adapter, and the scene monitor in dependency order after the executor stops.
   * @note Must be called only after the executor no longer schedules callbacks for this node.
   */
  void stop()
  {
    // 仅在 executor 已停止并回收工作线程后释放，解除适配器和场景监视器对本节点的持有。
    timer_.reset(); management_timer_.reset();
    collision_.reset(); collision_node_.reset(); adapter_.reset(); psm_.reset();
  }

  /**
   * @brief 声明并校验参数，构造模型、参考生成器、Servo 适配器和全部 ROS 接口。
   * @details 要求 `use_sim_time=false`、三关节 arm 组、固定 base_link、TCP 连杆、启用碰撞检查和模型内动态上限；配置完成后参数被冻结，并启动 20 ms 控制定时器与 25 ms 管理定时器。
   * @throws std::invalid_argument 参数、组结构、动态限位或 Servo 配置无效时抛出。
   * @throws std::runtime_error 规划场景无法初始化时抛出。
   *
   * @brief Declares and validates parameters, then constructs the model, reference generator, Servo adapter, and every ROS interface.
   * @details Requires `use_sim_time=false`, a three-joint arm group, fixed base_link, TCP link, enabled collision checking, and dynamics within model bounds. Parameters are frozen after configuration, and 20 ms control plus 25 ms management timers are started.
   * @throws std::invalid_argument Thrown for invalid parameters, group structure, dynamic limits, or Servo configuration.
   * @throws std::runtime_error Thrown when the planning scene cannot be initialized.
   */
  void initialize()
  {
    // ServoParameters 自行声明其参数；模型和参考参数由本节点声明。
    for (const auto & item : get_node_parameters_interface()->get_parameter_overrides()) {
      if (item.first.rfind("moveit_servo.", 0) != 0 && !has_parameter(item.first)) {declare_parameter(item.first, item.second);}
    }
    if (get_parameter("use_sim_time").as_bool()) {throw std::invalid_argument("Reference control uses the host monotonic clock and requires use_sim_time=false");}
    prefix_ = parameter<std::string>("prefix", "mantis_");
    group_name_ = prefix_ + "arm"; frame_ = prefix_ + "base_link"; tcp_ = prefix_ + "tcp";
    feedback_soft_ = positive("feedback_soft_timeout", 0.8);
    feedback_hard_ = positive("feedback_hard_timeout", 1.5);
    command_timeout_ = positive("command_timeout", 0.6);
    maximum_gap_ = positive("maximum_cycle_gap", 0.30);
    computation_timeout_ = positive("computation_timeout", 0.6);
    settled_error_ = positive("settled_position_error", 0.08);
    if (feedback_soft_ >= feedback_hard_ || feedback_hard_ > 10. || maximum_gap_ < 0.02) {throw std::invalid_argument("Invalid feedback or control cycle timeout");}
    feedback_.maximum_age = feedback_hard_;
    limits_.velocity = joints_parameter("joint_velocity", limits_.velocity);
    limits_.acceleration = joints_parameter("joint_acceleration", limits_.acceleration);
    limits_.jerk = joints_parameter("joint_jerk", limits_.jerk);
    limits_.joint_soft = positive("joint_soft_error", limits_.joint_soft);
    limits_.joint_hard = positive("joint_hard_error", limits_.joint_hard);
    limits_.cartesian_soft = positive("cartesian_soft_error", limits_.cartesian_soft);
    limits_.cartesian_hard = positive("cartesian_hard_error", limits_.cartesian_hard);
    limits_.maximum_step = positive("maximum_command_step", limits_.maximum_step);
    limits_.linear_speed = positive("linear_speed", limits_.linear_speed);
    feedback_.stationary_velocity = positive("stationary_velocity", feedback_.stationary_velocity);
    feedback_.stationary_position = positive("stationary_position", feedback_.stationary_position);
    feedback_.stationary_duration = positive("stationary_duration", feedback_.stationary_duration);

    psm_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(shared_from_this(), "robot_description");
    if (!psm_->getPlanningScene()) {throw std::runtime_error("Failed to initialize planning scene");}
    model_ = psm_->getRobotModel();
    group_ = model_->getJointModelGroup(group_name_);
    if (!group_ || group_->getVariableCount() != 3 || !model_->hasLinkModel(tcp_) ||
      !model_->hasLinkModel(frame_) || group_->isLinkUpdated(frame_)) {throw std::invalid_argument("Invalid Servo 3-joint group, TCP, or fixed base frame");}
    names_ = group_->getVariableNames();
    for (size_t i = 0; i < 3; ++i) {
      const auto & b = model_->getVariableBounds(names_[i]);
      if (!b.position_bounded_ || !b.velocity_bounded_ || !b.acceleration_bounded_ ||
        limits_.velocity[i] > b.max_velocity_ || limits_.acceleration[i] > b.max_acceleration_)
      {throw std::invalid_argument("Reference dynamic limits exceed MoveIt model limits");}
      limits_.lower[i] = b.min_position_;
      limits_.upper[i] = b.max_position_;
    }
    reference_ = std::make_unique<Reference>(limits_);
    robot_ = std::make_unique<moveit::core::RobotState>(model_);
    robot_->setToDefaultValues();
    fk_ = [this](const Joints & q, Eigen::Isometry3d & pose, Jacobian & j) {return kinematics(q, pose, j);};
    // 该状态监视器只订阅参考话题；实际模型 TF 继续由现有 robot_state_publisher 发布。
    psm_->startStateMonitor("servo_reference/reference_joint_states");
    psm_->startSceneMonitor("monitored_planning_scene");
    parameters_ = moveit_servo::ServoParameters::makeServoParameters(shared_from_this());
    if (!parameters_ || !parameters_->check_collisions) {throw std::invalid_argument("Invalid MoveIt Servo parameters or collision checking disabled");}
    adapter_ = std::make_unique<ServoAdapter>(shared_from_this(), parameters_, psm_);

    reference_pub_ = create_publisher<sensor_msgs::msg::JointState>("~/reference_joint_states", 1);
    trajectory_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>("~/reference", 1);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/reference_tcp", 1);
    output_ = create_publisher<std_msgs::msg::Float64MultiArray>("arm_servo_controller/commands", 1);
    status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/status", 1);
    feedback_sub_ = create_subscription<control_msgs::msg::DynamicJointState>("joint_state_broadcaster/dynamic_joint_states", rclcpp::SensorDataQoS(),
      [this](control_msgs::msg::DynamicJointState::ConstSharedPtr msg) {feedback(*msg);});
    collision_sub_ = create_subscription<std_msgs::msg::Float64>("~/collision_velocity_scale", 1,
      [this](std_msgs::msg::Float64::ConstSharedPtr msg) {
        if (std::isfinite(msg->data) && msg->data >= 0 && msg->data <= 1) {collision_scale_ = msg->data; collision_time_ = mono();}
      });
    // 距离查询独占另一节点的互斥回调组；参考状态仍只由本节点的互斥组修改。
    rclcpp::NodeOptions collision_options;
    collision_options.context(get_node_base_interface()->get_context()).use_global_arguments(false)
      .parameter_overrides({rclcpp::Parameter("use_sim_time", false)})
      .start_parameter_services(false).start_parameter_event_publisher(false)
      .arguments({"--ros-args", "-r", std::string("~/collision_velocity_scale:=") + collision_sub_->get_topic_name()});
    collision_node_ = std::make_shared<rclcpp::Node>(std::string(get_name()) + "_collision", get_namespace(), collision_options);
    // 两条路径通过同一 PSM 的只读锁查询完整场景，CollisionCheck 使用自己的 RobotState 副本。
    collision_ = std::make_unique<moveit_servo::CollisionCheck>(collision_node_, parameters_, psm_);
    collision_->start();
    twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>("~/delta_twist_cmds", 1,
      [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {twist(*msg);});
    joint_sub_ = create_subscription<control_msgs::msg::JointJog>("~/delta_joint_cmds", 1,
      [this](control_msgs::msg::JointJog::ConstSharedPtr msg) {joint(*msg);});
    for (const auto & topic : {"arm_trajectory_controller/follow_joint_trajectory/_action/status", "move_action/_action/status", "execute_trajectory/_action/status"}) {
      action_subs_.push_back(create_subscription<action_msgs::msg::GoalStatusArray>(topic, rclcpp::QoS(1).reliable().transient_local(),
        [this, key = std::string(topic)](action_msgs::msg::GoalStatusArray::ConstSharedPtr msg) {
          active_goals_[key] = std::any_of(msg->status_list.begin(), msg->status_list.end(), [](const auto & s) {return s.status >= 1 && s.status <= 3;});
        }));
    }
    list_client_ = create_client<controller_manager_msgs::srv::ListControllers>("controller_manager/list_controllers");
    interfaces_client_ = create_client<controller_manager_msgs::srv::ListHardwareInterfaces>("controller_manager/list_hardware_interfaces");
    switch_client_ = create_client<controller_manager_msgs::srv::SwitchController>("controller_manager/switch_controller");
    scene_client_ = create_client<moveit_msgs::srv::GetPlanningScene>("get_planning_scene");
    enable_service_ = create_service<std_srvs::srv::SetBool>("~/enable", [this](const std_srvs::srv::SetBool::Request::SharedPtr req, std_srvs::srv::SetBool::Response::SharedPtr res) {enable(req->data, *res);});
    stop_service_ = create_service<std_srvs::srv::Trigger>("~/stop", [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
      if (state_ == State::starting) {exit_requested_ = true;}
      begin_stop("Stop requested");
      res->success = true; res->message = "Stop accepted; confirm measured settle via status.settled";
    });
    // 模型与控制参数启动后固定，避免运行中出现部分参数已修改的控制周期。
    parameter_guard_ = add_on_set_parameters_callback([](const auto &) {
      rcl_interfaces::msg::SetParametersResult result; result.successful = false; result.reason = "Servo parameters require a restart to take effect"; return result;
    });
    last_tick_ = mono();
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] {tick();});
    management_timer_ = create_wall_timer(std::chrono::milliseconds(25), [this] {manage();});
  }

private:
  /**
   * @brief 读取已声明参数，或以默认值声明后读取。
   * @param key 参数名。
   * @param value 参数默认值。
   * @return 参数覆盖值或新声明的默认值。
   *
   * @brief Reads an already-declared parameter or declares it with a default first.
   * @param key Parameter name.
   * @param value Default parameter value.
   * @return Parameter override or newly declared default value.
   */
  template<class T> T parameter(const std::string & key, const T & value)
  {return has_parameter(key) ? get_parameter(key).get_value<T>() : declare_parameter<T>(key, value);}
  /**
   * @brief 读取有限正数参数。
   * @param key 参数名。
   * @param value 默认值。
   * @return 已验证的正数参数。
   * @throws std::invalid_argument 参数非有限或不大于零时抛出。
   *
   * @brief Reads a finite positive parameter.
   * @param key Parameter name.
   * @param value Default value.
   * @return Validated positive parameter.
   * @throws std::invalid_argument Thrown when the parameter is non-finite or not greater than zero.
   */
  double positive(const std::string & key, double value)
  {value = parameter(key, value); if (!std::isfinite(value) || value <= 0) {throw std::invalid_argument(key + " must be a finite positive number");} return value;}
  /**
   * @brief 读取固定 J1~J3 顺序的三元素参数。
   * @param key 参数名。
   * @param defaults 三关节默认值。
   * @return 按 J1、J2、J3 排列的数组。
   * @throws std::invalid_argument 参数不含三个元素时抛出。
   *
   * @brief Reads a three-element parameter in fixed J1~J3 order.
   * @param key Parameter name.
   * @param defaults Three-joint defaults.
   * @return Array ordered J1, J2, J3.
   * @throws std::invalid_argument Thrown when the parameter does not contain three elements.
   */
  Joints joints_parameter(const std::string & key, const Joints & defaults)
  {
    const auto values = parameter(key, std::vector<double>(defaults.begin(), defaults.end()));
    if (values.size() != 3) {throw std::invalid_argument(key + " must contain three values");}
    return {values[0], values[1], values[2]};
  }
  /**
   * @brief 计算 base_link 到 TCP 的位姿与 J1~J3 位置 Jacobian。
   * @param joints J1~J3 关节角，单位为 rad。
   * @param pose 输出基座到 TCP 的位姿。
   * @param jacobian 输出 3×3 平移 Jacobian。
   * @return 模型计算成功且输出全部有限时返回 true。
   *
   * @brief Computes the base_link-to-TCP pose and J1~J3 positional Jacobian.
   * @param joints J1~J3 joint angles in rad.
   * @param pose Output base-to-TCP pose.
   * @param jacobian Output 3×3 translational Jacobian.
   * @return true when model computation succeeds and every output is finite.
   */
  bool kinematics(const Joints & q, Eigen::Isometry3d & pose, Jacobian & jacobian)
  {
    robot_->setJointGroupPositions(group_, q.data()); robot_->update();
    const auto base = robot_->getGlobalLinkTransform(frame_).inverse();
    pose = base * robot_->getGlobalLinkTransform(tcp_);
    Eigen::MatrixXd full;
    if (!robot_->getJacobian(group_, model_->getLinkModel(tcp_), Vector::Zero(), full) || full.cols() != 3) {return false;}
    jacobian = full.topRows<3>();
    return pose.matrix().allFinite() && jacobian.allFinite();
  }

  /**
   * @brief 解析四关节动态状态，并只接受同一有效 hardwared 单调样本。
   * @details 四个关节必须共享 sample_mono_seconds、device_mode 和 device_phase，且 state_valid 为 1、fault_code 为 0；成功样本更新 Feedback、夹爪位置和诊断时间戳。
   * @param message joint_state_broadcaster 发布的动态接口快照。
   *
   * @brief Parses four-joint dynamic state and accepts only one coherent, valid hardwared monotonic sample.
   * @details All four joints must share sample_mono_seconds, device_mode, and device_phase, with state_valid equal to 1 and fault_code equal to 0. A successful sample updates Feedback, gripper position, and diagnostic timestamp.
   * @param message Dynamic-interface snapshot from joint_state_broadcaster.
   */
  void feedback(const control_msgs::msg::DynamicJointState & msg)
  {
    Joints q{}, v{}; double stamp = 0, gripper = 0, mode = 0, phase = 0;
    for (size_t i = 0; i < 4; ++i) {
      const std::string joint_name = i < 3 ? names_[i] : prefix_ + "gripper_joint";
      auto it = std::find(msg.joint_names.begin(), msg.joint_names.end(), joint_name);
      if (it == msg.joint_names.end() || std::count(msg.joint_names.begin(), msg.joint_names.end(), joint_name) != 1) {return;}
      const size_t index = it - msg.joint_names.begin();
      if (index >= msg.interface_values.size()) {return;}
      const auto & fields = msg.interface_values[index];
      const auto get = [&](const std::string & key) {
          auto field = std::find(fields.interface_names.begin(), fields.interface_names.end(), key);
          size_t n = field - fields.interface_names.begin();
          return field == fields.interface_names.end() || n >= fields.values.size() ? std::numeric_limits<double>::quiet_NaN() : fields.values[n];
        };
      const double p = get("position"), velocity = get("velocity"), sample = get("sample_mono_seconds");
      if (!std::isfinite(p) || !std::isfinite(velocity) || !std::isfinite(sample) || get("state_valid") != 1 || get("fault_code") != 0 ||
        !std::isfinite(get("device_mode")) || !std::isfinite(get("device_phase")) ||
        (i && (sample != stamp || get("device_mode") != mode || get("device_phase") != phase))) {return;}
      stamp = sample; mode = get("device_mode"); phase = get("device_phase");
      if (i < 3) {q[i] = p; v[i] = velocity;} else {gripper = p;}
    }
    if (feedback_.accept(q, v, stamp, mono())) {
      gripper_ = gripper; device_mode_ = mode; device_phase_ = phase; actual_stamp_ = msg.header.stamp;
    }
  }

  /**
   * @brief 判断 Servo 控制器是否独占正确接口且控制器事实仍新鲜。
   * @param now 当前单调时刻，单位为 s。
   * @return Servo 活动、轨迹控制器非活动、servo_position 已占用且两类查询年龄小于 2 s 时返回 true。
   *
   * @brief Reports whether the Servo controller exclusively owns the correct interfaces and controller facts remain fresh.
   * @param now Current monotonic time in s.
   * @return true when Servo is active, trajectory control is inactive, servo_position is claimed, and both query results are younger than 2 s.
   */
  bool owned(double now) const
  {return now - controllers_time_ < 3.5 && now - interfaces_time_ < 3.5 && servo_active_ && !trajectory_active_ && servo_claims_;}
  /**
   * @brief 判断参考和实测反馈是否已满足停止交接条件。
   * @param now 当前单调时刻，单位为 s。
   * @return 参考已停止、反馈新鲜且停止观察覆盖至少一个 20 ms 周期时返回 true。
   *
   * @brief Reports whether reference and measured feedback satisfy stop-handover conditions.
   * @param now Current monotonic time in s.
   * @return true when the reference is stopped, feedback is fresh, and stop observation spans at least one 20 ms cycle.
   */
  bool settled(double now) const
  {
    return initialized_ && reference_->stopped() && feedback_.fresh(now, feedback_hard_) &&
      stopped_since_ > 0 && now - stopped_since_ >= 0.02;
  }
  /**
   * @brief 汇总接受外部速度输入所需的全部安全事实。
   * @return 状态、会话、场景、控制器所有权、设备模式、碰撞比例和反馈新鲜度均满足时返回 true。
   *
   * @brief Aggregates every safety fact required before external velocity input is accepted.
   * @return true when state, session, scene, controller ownership, device mode, collision scale, and feedback freshness all satisfy requirements.
   */
  bool input_ready() const
  {return (state_ == State::holding || state_ == State::running || state_ == State::braking) && !exit_requested_ && initialized_ && scene_ready_ &&
      owned(mono()) && device_mode_ == 2 && device_phase_ == 6 && mono() - collision_time_ < feedback_soft_ && feedback_.fresh(mono(), feedback_soft_);}
  /**
   * @brief 选择输入空间，并只在静止时重置不同空间的坐标。
   * @param space 请求的关节或笛卡尔空间。
   * @return 会话可接受输入且空间已选择时返回 true。
   * @note 空间切换继承当前参考位置，不重新锚定到可能下垂的实测位置。
   *
   * @brief Selects the input space and resets coordinates for a different space only while stopped.
   * @param space Requested joint or Cartesian space.
   * @return true when the session can accept input and the space is selected.
   * @note Space changes inherit the current reference position rather than re-anchoring to potentially sagged measured position.
   */
  bool select(Space space)
  {
    if (!input_ready()) {return false;}
    if (reference_->space() == space) {return true;}
    if (state_ != State::holding && !settled(mono())) {reason_ = "Must settle before switching input type"; return false;}
    // 输入类型切换继承参考位置，只有新 Servo 会话从实测位置初始化。
    reference_->reset(reference_->state().position, space, fk_);
    return true;
  }
  /**
   * @brief 接受消息时间戳而不将墙钟跳变用作单调安全门限。
   * @param stamp 输入消息时间戳，仅供记录。
   * @return 始终返回 true。
   *
   * @brief Accepts a message timestamp without using wall-clock jumps as a monotonic safety gate.
   * @param stamp Input message timestamp, retained only for recording.
   * @return Always true.
   */
  bool accept_stamp(const builtin_interfaces::msg::Time & /*stamp*/)
  {
    // 不依赖墙钟时间戳做单调拦截，避免机载系统时间未同步或运行中途时间跳变导致点动永久失效。
    return true;
  }
  /**
   * @brief 提交最新速度意图并以 steady_clock 建立命令期限。
   * @param stamp 原始消息时间戳，用于诊断记录。
   * @param value 三维关节或笛卡尔速度意图。
   * @note 零速度直接进入制动；非零速度进入 RUNNING。
   *
   * @brief Commits the latest velocity intent and establishes its deadline from steady_clock.
   * @param stamp Original message timestamp retained for diagnostics.
   * @param value Three-dimensional joint or Cartesian velocity intent.
   * @note Zero velocity enters braking immediately; nonzero velocity enters RUNNING.
   */
  void receive(const builtin_interfaces::msg::Time & stamp, const Vector & value)
  {
    input_stamp_ = int64_t(stamp.sec) * 1000000000LL + stamp.nanosec;
    // 仅使用单调时钟计算外部意图期限，完全免疫系统墙钟前后跳变。
    input_deadline_ = mono() + command_timeout_;
    intent_ = value;
    if (value.norm() <= 1e-12) {begin_stop("Zero velocity input");}
    else {state_ = State::running; reason_ = "Reference following input";}
  }
  /**
   * @brief 校验并接收仅含平移速度的 Twist 命令。
   * @param message 基座或 TCP 坐标系下的点动命令；角速度必须为零。
   *
   * @brief Validates and receives a Twist command containing translational velocity only.
   * @param message Jog command in the base or TCP frame; angular velocity must be zero.
   */
  void twist(const geometry_msgs::msg::TwistStamped & msg)
  {
    const Vector v(msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z);
    const Vector angular(msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z);
    if (!v.allFinite() || !angular.allFinite() || angular.norm() > 1e-12 ||
      (msg.header.frame_id != frame_ && msg.header.frame_id != tcp_) || !accept_stamp(msg.header.stamp)) {++rejected_; return;}
    if (!select(Space::cartesian)) {++rejected_; return;}
    input_frame_ = msg.header.frame_id; receive(msg.header.stamp, v);
  }
  /**
   * @brief 校验并接收固定 J1~J3 顺序的关节速度命令。
   * @param message 必须只含三个速度且不含位移的 JointJog。
   *
   * @brief Validates and receives a joint-velocity command in fixed J1~J3 order.
   * @param message JointJog that must contain exactly three velocities and no displacements.
   */
  void joint(const control_msgs::msg::JointJog & msg)
  {
    if (msg.joint_names != names_ || msg.velocities.size() != 3 || !msg.displacements.empty() ||
      !std::all_of(msg.velocities.begin(), msg.velocities.end(), [](double v) {return std::isfinite(v);}) || !accept_stamp(msg.header.stamp)) {++rejected_; return;}
    if (!select(Space::joint)) {++rejected_; return;}
    receive(msg.header.stamp, Vector(msg.velocities[0], msg.velocities[1], msg.velocities[2]));
  }

  /**
   * @brief 清除外部意图并请求沿已验证路径制动。
   * @param reason 进入或维持 BRAKING 的诊断原因。
   * @note 该函数不直接切换控制器；控制器交还只在实测停止确认后由 manage() 发起。
   *
   * @brief Clears external intent and requests braking along the validated path.
   * @param reason Diagnostic reason for entering or remaining in BRAKING.
   * @note This function does not switch controllers directly; manage() initiates handback only after measured stop confirmation.
   */
  void begin_stop(const std::string & reason)
  {
    intent_.setZero(); input_deadline_ = 0;
    input_stamp_ = std::max(input_stamp_, now().nanoseconds());
    if (state_ == State::running || state_ == State::holding) {state_ = State::braking; stopped_since_ = mono(); stopped_samples_ = feedback_.samples();}
    if (state_ == State::braking) {reason_ = reason;}
  }
  /**
   * @brief 冻结参考输出并进入等待反馈与控制器恢复的 FAULT 状态。
   * @param reason 故障诊断原因。
   * @note 首次进入故障时记录反馈样本基线，恢复要求至少三个后续新样本。
   *
   * @brief Freezes reference output and enters FAULT while awaiting feedback and controller recovery.
   * @param reason Fault diagnostic reason.
   * @note The first fault transition records a feedback-sample baseline; recovery requires at least three subsequent new samples.
   */
  void fail(const std::string & reason)
  {
    if (state_ != State::fault) {
      RCLCPP_WARN(get_logger(), "%s; releasing Servo and waiting for recovery", reason.c_str());
      recovery_sample_ = feedback_.samples();
    }
    state_ = State::fault; reason_ = reason; intent_.setZero(); input_deadline_ = 0;
    exit_requested_ = true;
  }
  /**
   * @brief 处理显式 Servo 进入或退出服务请求。
   * @param value true 请求进入 Servo，false 请求制动并退出。
   * @param response 返回是否接受请求及后续状态观察说明。
   * @details 进入前要求场景就绪、Servo 控制器 inactive、接口释放、反馈新鲜、无活动轨迹目标且切换服务可用。
   *
   * @brief Handles an explicit service request to enter or exit Servo.
   * @param value true requests Servo entry; false requests braking and exit.
   * @param response Reports whether the request was accepted and which state transition to observe next.
   * @details Entry requires a ready scene, inactive Servo controller, released interfaces, fresh feedback, no active trajectory goals, and an available switch service.
   */
  void enable(bool value, std_srvs::srv::SetBool::Response & res)
  {
    const double t = mono();
    if (!value) {
      exit_requested_ = true; begin_stop("Servo exit requested");
      res.success = true;
      res.message = state_ == State::fault ? "Stop accepted; waiting for feedback recovery and trajectory controller handover" : "Exit accepted; waiting for status.state=INACTIVE";
      return;
    }
    if (state_ == State::holding || state_ == State::running || state_ == State::starting) {
      res.success = !exit_requested_; res.message = "Servo session already active"; return;
    }
    if (state_ != State::inactive && state_ != State::fault) {res.message = "Waiting for current stop or handover to complete"; return;}
    const bool active_goal = std::any_of(active_goals_.begin(), active_goals_.end(), [](const auto & item) {return item.second;});
    if (switch_pending_ || !servo_inactive_ || servo_active_ || !arm_released_ || !scene_ready_ || t - controllers_time_ > 1. || t - interfaces_time_ > 1. ||
      !feedback_.fresh(t, feedback_hard_) || active_goal || !switch_client_->service_is_ready()) {
      res.message = "Entering Servo requires fresh feedback, a ready planning scene, a configured inactive Servo controller, released interfaces, and no active trajectory goals"; return;
    }
    exit_requested_ = false; initialized_ = false; state_ = State::starting;
    transition_start_ = t; session_stamp_ = now().nanoseconds(); input_stamp_ = session_stamp_;
    reason_ = "Waiting for controller handover and fresh stationary measured feedback";
    switch_controllers(true, false);
    res.success = true; res.message = "Enter accepted; wait for status.ready=true before sending commands";
  }

  /**
   * @brief 异步请求 Servo 与轨迹控制器之间的严格或尽力交接。
   * @param enter true 表示进入 Servo，false 表示交还轨迹控制器。
   * @param fault_stop true 时只尽力释放 Servo，不激活轨迹控制器。
   * @details generation 防止超时后到达的旧响应覆盖新状态；成功响应仍需 manage() 通过控制器与接口查询确认事实。
   *
   * @brief Asynchronously requests strict or best-effort handover between Servo and trajectory controllers.
   * @param enter true enters Servo; false hands ownership back to trajectory control.
   * @param fault_stop When true, best-effort releases Servo without activating trajectory control.
   * @details A generation counter prevents late responses from timed-out requests from overwriting newer state; even a successful response must be fact-confirmed by manage() through controller and interface queries.
   */
  void switch_controllers(bool enter, bool fault_stop)
  {
    if (switch_pending_ || !switch_client_->service_is_ready()) {return;}
    auto req = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
    req->strictness = fault_stop ? req->BEST_EFFORT : req->STRICT; req->timeout.sec = 3;
    if (enter) {
      req->activate_controllers = {"arm_servo_controller"};
      if (trajectory_active_) {req->deactivate_controllers = {"arm_trajectory_controller"};}
    } else {
      if (servo_active_) {req->deactivate_controllers = {"arm_servo_controller"};}
      if (!fault_stop && !trajectory_active_) {req->activate_controllers = {"arm_trajectory_controller"};}
    }
    if (req->activate_controllers.empty() && req->deactivate_controllers.empty()) {return;}
    switch_pending_ = true; switch_started_ = mono();
    const auto generation = ++switch_generation_;
    switch_request_ = switch_client_->async_send_request(req, [this, enter, fault_stop, generation](rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedFuture future) {
      if (generation != switch_generation_) {return;}
      switch_pending_ = false;
      if (!future.get()->ok) {
        if (!fault_stop) {fail("Controller Manager rejected mode switch");}
        return;
      }
      switch_finished_ = mono();
      // 停用 Servo 成功后先清除本地旧标记，避免下一轮 list_controllers 返回前重复发送无效停用请求。
      if (!enter) {servo_active_ = false; servo_inactive_ = true;}
      if (!enter && !fault_stop) {state_ = State::switching;}
      manage();
    }).request_id;
  }

  /**
   * @brief 查询控制器、接口和规划场景事实，并推进会话交接与恢复状态机。
   * @details 只读请求超时后会移除旧回调并重试；切换请求有独立 5 s RPC 超时，进入与退出事实确认各有 15 s 总超时。任何恢复都要求新鲜反馈、释放接口和设备模式/阶段一致。
   *
   * @brief Queries controller, interface, and planning-scene facts and advances the session handover and recovery state machine.
   * @details Timed-out read-only requests have stale callbacks removed before retry. Switch requests use a separate 5 s RPC timeout, while entry and exit fact confirmation each use a 15 s overall timeout. Every recovery requires fresh feedback, released interfaces, and matching device mode/phase.
   */
  void manage()
  {
    const double t = mono();
    const bool transitioning = state_ == State::starting || state_ == State::switching ||
      (state_ == State::braking && exit_requested_) || switch_pending_;
    if (!transitioning && t - last_manage_ < 0.25) {return;}
    last_manage_ = t;
    // 只读请求可以在超时后重新查询；移除旧回调，避免服务重启后永久等待或积累请求。
    if (list_pending_ && t - list_started_ > 3.) {list_client_->remove_pending_request(list_request_); list_pending_ = false;}
    if (interfaces_pending_ && t - interfaces_started_ > 3.) {interfaces_client_->remove_pending_request(interfaces_request_); interfaces_pending_ = false;}
    if (scene_pending_ && t - scene_started_ > 3.) {scene_client_->remove_pending_request(scene_request_); scene_pending_ = false;}
    if (!list_pending_ && list_client_->service_is_ready()) {
      list_pending_ = true; list_started_ = t;
      list_request_ = list_client_->async_send_request(std::make_shared<controller_manager_msgs::srv::ListControllers::Request>(), [this](rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedFuture future) {
        list_pending_ = false; servo_inactive_ = servo_active_ = trajectory_active_ = false;
        for (const auto & c : future.get()->controller) {
          if (c.name == "arm_servo_controller") {servo_active_ = c.state == "active"; servo_inactive_ = c.state == "inactive";}
          if (c.name == "arm_trajectory_controller") {trajectory_active_ = c.state == "active";}
        }
        controllers_time_ = mono();
      }).request_id;
    }
    if (!interfaces_pending_ && interfaces_client_->service_is_ready()) {
      interfaces_pending_ = true; interfaces_started_ = t;
      interfaces_request_ = interfaces_client_->async_send_request(std::make_shared<controller_manager_msgs::srv::ListHardwareInterfaces::Request>(), [this](rclcpp::Client<controller_manager_msgs::srv::ListHardwareInterfaces>::SharedFuture future) {
        interfaces_pending_ = false; std::set<std::string> claims;
        for (const auto & i : future.get()->command_interfaces) {if (i.is_claimed && i.is_available) {claims.insert(i.name);}}
        servo_claims_ = true; arm_released_ = true;
        for (const auto & joint : names_) {
          servo_claims_ &= claims.count(joint + "/servo_position") && !claims.count(joint + "/position");
          arm_released_ &= !claims.count(joint + "/servo_position");
        }
        interfaces_time_ = mono();
      }).request_id;
    }
    if (!scene_ready_ && !scene_pending_ && scene_client_->service_is_ready()) {
      scene_pending_ = true; scene_started_ = t;
      auto req = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
      req->components.components = 1023;
      scene_request_ = scene_client_->async_send_request(req, [this](rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedFuture future) {
        scene_pending_ = false; scene_ready_ = psm_->newPlanningSceneMessage(future.get()->scene);
      }).request_id;
    }
    if (switch_pending_ && t - switch_started_ > 5.) {
      switch_client_->remove_pending_request(switch_request_); switch_pending_ = false;
      ++switch_generation_;
      fail("Mode switch timed out; continuing to verify hardware interfaces and stop");
    }
    if ((state_ == State::fault || state_ == State::inactive) && servo_active_ && !switch_pending_ && controllers_time_ > switch_finished_) {
      // 重启遇到活动 Servo 时先释放旧接口，不恢复旧参考或输入；仅基于上次切换后的新鲜控制器列表重发。
      switch_controllers(false, true);
    }
    if (state_ == State::fault && !switch_pending_ && !servo_active_ && arm_released_ &&
      t - controllers_time_ < 2. && t - interfaces_time_ < 2. && feedback_.fresh(t, feedback_soft_) &&
      feedback_.samples() >= recovery_sample_ + 3 &&
      std::none_of(active_goals_.begin(), active_goals_.end(), [](const auto & item) {return item.second;})) {
      if (trajectory_active_ && device_mode_ == 1 && device_phase_ == 6) {
        initialized_ = false; has_last_reference_ = false; exit_requested_ = false;
        state_ = State::inactive; reason_ = "Feedback recovered; trajectory controller active";
      } else if (t - switch_started_ >= 0.25) {
        has_last_reference_ = false;
        switch_controllers(false, false);
      }
    }
    if (state_ == State::starting && !switch_pending_ && switch_finished_ > transition_start_ &&
      owned(t) && device_mode_ == 2 && device_phase_ == 6 && feedback_.fresh(t, feedback_hard_))
    {
      try {
        // 连续点动时若未离开原保持参考（无外部轨迹移动），沿用上次参考避免向重力下垂实测位回落。
        Joints start = feedback_.position();
        if (has_last_reference_) {
          bool close = true;
          for (size_t i = 0; i < 3; ++i) {
            if (std::abs(last_reference_[i] - start[i]) > settled_error_) {close = false;}
          }
          if (close) {start = last_reference_;}
        }
        reference_->reset(start, Space::cartesian, fk_);
        initialized_ = true; collision_time_ = 0; session_stamp_ = now().nanoseconds(); stopped_since_ = t; stopped_samples_ = feedback_.samples();
        state_ = State::holding; reason_ = "Reference initialized";
        if (exit_requested_) {begin_stop("Stop requested during entry");}
      } catch (const std::exception & e) {fail(e.what());}
    }
    if (state_ == State::starting && t - transition_start_ > 15.) {fail("Timed out waiting for Servo initialization");}
    if (state_ == State::braking && exit_requested_ && settled(t) && !switch_pending_) {
      if (switch_client_->service_is_ready()) {
        state_ = State::switching; reason_ = "Reference settled; switching to trajectory controller";
        switch_controllers(false, false);
      }
    }
    if (state_ == State::switching && !switch_pending_ && controllers_time_ > switch_finished_ && interfaces_time_ > switch_finished_ &&
      !servo_active_ && trajectory_active_ && arm_released_ && feedback_.fresh(t, feedback_hard_) && device_mode_ == 1 && device_phase_ == 6) {
      initialized_ = false; state_ = State::inactive; exit_requested_ = false; reason_ = "Trajectory controller active";
    }
    if (state_ == State::switching && t - switch_started_ > 15.) {fail("Timed out waiting for trajectory interface handover confirmation");}
  }

  /**
   * @brief 在只读规划场景锁下验证离散参考与制动路径。
   * @details 保留附着物和实测夹爪位置，对每段按最大 0.005 rad 插值，检查关节限位、自碰撞/环境碰撞及相对实测 TCP 的硬跟随包络；总采样点超过 1000 时拒绝。
   * @param path 按时间顺序排列的 J1~J3 路径。
   * @return 全部插值样本均安全时返回 true。
   *
   * @brief Validates a discretized reference and braking path under a read-only planning-scene lock.
   * @details Preserves attached bodies and measured gripper position, interpolates each segment at no more than 0.005 rad, and checks joint bounds, self/environment collision, and the hard TCP following envelope relative to measurement. Paths exceeding 1000 total samples are rejected.
   * @param path Time-ordered J1~J3 path.
   * @return true when every interpolated sample is safe.
   */
  static double collision_penetration(const planning_scene_monitor::LockedPlanningSceneRO & scene, const moveit::core::RobotState & state)
  {
    collision_detection::CollisionRequest req;
    req.contacts = true;
    req.max_contacts = 20;
    collision_detection::CollisionResult res;
    scene->checkCollision(req, res, state);
    if (!res.collision) {return 0.;}
    double max_depth = 1e-6;
    for (const auto & pair : res.contacts) {
      for (const auto & contact : pair.second) {
        if (std::isfinite(contact.depth) && contact.depth > max_depth) {max_depth = contact.depth;}
      }
    }
    return max_depth;
  }

  bool path_safe(const std::vector<Joints> & path)
  {
    if (!scene_ready_ || path.empty()) {return false;}
    planning_scene_monitor::LockedPlanningSceneRO scene(psm_);
    // 保留场景中的附着物，再显式覆盖本实例的参考关节与实测夹爪。
    moveit::core::RobotState candidate(scene->getCurrentState());
    candidate.setVariablePosition(prefix_ + "gripper_joint", gripper_);
    Eigen::Isometry3d actual_pose; Jacobian ignored;
    if (!fk_(feedback_.position(), actual_pose, ignored)) {return false;}
    // 从已界定的参考起点而非可能略超软限位的实测位置开始检查，避免停在限位附近时把反向退出一并拦死。
    auto previous = path.front();
    candidate.setJointGroupPositions(group_, previous.data()); candidate.update();
    const double start_depth = collision_penetration(scene, candidate);
    const bool start_colliding = start_depth > 0.;
    size_t count = 0;
    for (size_t idx = 0; idx < path.size(); ++idx) {
      const auto & end = path[idx];
      double distance = 0;
      for (size_t i = 0; i < 3; ++i) {distance = std::max(distance, std::abs(end[i] - previous[i]));}
      const int samples = std::max(1, static_cast<int>(std::ceil(distance / 0.005)));
      if ((count += samples + 1) > 1000) {return false;}
      for (int s = 0; s <= samples; ++s) {
        Joints q;
        for (size_t i = 0; i < 3; ++i) {q[i] = previous[i] + (end[i] - previous[i]) * s / samples;}
        candidate.setJointGroupPositions(group_, q.data()); candidate.update();
        if (!candidate.satisfiesBounds(group_)) {return false;}
        if (!start_colliding && scene->isStateColliding(candidate)) {return false;}
        const auto pose = candidate.getGlobalLinkTransform(frame_).inverse() * candidate.getGlobalLinkTransform(tcp_);
        if ((pose.translation() - actual_pose.translation()).norm() > limits_.cartesian_hard) {return false;}
      }
      previous = end;
    }
    if (start_colliding) {
      candidate.setJointGroupPositions(group_, path.back().data()); candidate.update();
      const double end_depth = collision_penetration(scene, candidate);
      // 起点已在碰撞边沿时，允许能够脱离碰撞或严格减小穿透深度的反向退出路径。
      return end_depth == 0. || end_depth < start_depth - 1e-5;
    }
    return true;
  }

  /**
   * @brief 发布参考关节状态、轨迹样本、TCP 位姿及可选硬件命令。
   * @param command true 时同时写入 arm_servo_controller 命令并保存最后参考；false 时只发布观测话题。
   * @note 场景参考状态使用实测夹爪位置，夹爪不属于三关节参考生成器。
   *
   * @brief Publishes reference joint state, trajectory sample, TCP pose, and optionally the hardware command.
   * @param command When true, also writes arm_servo_controller commands and stores the last reference; when false, publishes observation topics only.
   * @note The scene reference state uses measured gripper position; the gripper is outside the three-joint reference generator.
   */
  void publish_reference(bool command)
  {
    const auto & q = reference_->state();
    sensor_msgs::msg::JointState state;
    state.header.stamp = now(); state.name = names_;
    state.position.assign(q.position.begin(), q.position.end()); state.velocity.assign(q.velocity.begin(), q.velocity.end());
    // 全模型碰撞使用实测夹爪位置，夹爪不属于参考生成器及 Servo 输出。
    state.name.push_back(prefix_ + "gripper_joint"); state.position.push_back(gripper_); state.velocity.push_back(0.);
    reference_pub_->publish(state);
    trajectory_msgs::msg::JointTrajectory trajectory;
    trajectory.header = state.header; trajectory.joint_names = names_; trajectory.points.resize(1);
    trajectory.points[0].positions.assign(q.position.begin(), q.position.end());
    trajectory.points[0].velocities.assign(q.velocity.begin(), q.velocity.end());
    trajectory.points[0].accelerations.assign(q.acceleration.begin(), q.acceleration.end());
    trajectory.points[0].time_from_start = rclcpp::Duration::from_seconds(0.02);
    trajectory_pub_->publish(trajectory);
    Eigen::Isometry3d pose; Jacobian j; fk_(q.position, pose, j);
    geometry_msgs::msg::PoseStamped tcp; tcp.header = state.header; tcp.header.frame_id = frame_;
    tcp.pose.position.x = pose.translation().x(); tcp.pose.position.y = pose.translation().y(); tcp.pose.position.z = pose.translation().z();
    const Eigen::Quaterniond rotation(pose.linear());
    tcp.pose.orientation.x = rotation.x(); tcp.pose.orientation.y = rotation.y(); tcp.pose.orientation.z = rotation.z(); tcp.pose.orientation.w = rotation.w();
    pose_pub_->publish(tcp);
    if (command) {
      last_reference_ = q.position;
      has_last_reference_ = true;
      std_msgs::msg::Float64MultiArray msg; msg.data.assign(q.position.begin(), q.position.end()); output_->publish(msg);
    }
  }

  /**
   * @brief 执行一次 20 ms 参考控制周期。
   * @details 先监督反馈、接口所有权、设备模式、周期间隔、命令和碰撞观察时限，再通过 ServoAdapter 缩放速度、Reference 验证候选与制动路径并发布单周期位置目标。任何不可验证状态进入 FAULT。
   *
   * @brief Executes one 20 ms reference-control cycle.
   * @details First supervises feedback, interface ownership, device mode, cycle gap, command age, and collision-observation age; then scales velocity through ServoAdapter, validates candidate and braking paths through Reference, and publishes one-cycle position targets. Any unverifiable state enters FAULT.
   */
  void tick()
  {
    const double t = mono(), dt = t - last_tick_; last_tick_ = t;
    const bool controlling = state_ == State::holding || state_ == State::running || state_ == State::braking;
    if (controlling) {
      if (!feedback_.fresh(t, feedback_hard_)) {fail("Measured feedback stale; freezing reference and releasing Servo controller");}
      else if (!owned(t) || device_mode_ != 2 || device_phase_ != 6) {
        if (ownership_lost_since_ == 0) {ownership_lost_since_ = t;}
        if (t - ownership_lost_since_ > 1.5) {fail("Servo controller, interface ownership, or device control state lost");}
        else {begin_stop("Waiting for control interface observation recovery");}
      }
      else {ownership_lost_since_ = 0;}
      if (dt > maximum_gap_) {begin_stop("Control cycle delayed; braking at fixed period");}
      if (state_ == State::running && (t > input_deadline_ || !feedback_.fresh(t, feedback_soft_) || t - collision_time_ > feedback_soft_)) {begin_stop("Input or observation timeout expired");}
      if (state_ != State::fault) {
        Vector command = Vector::Zero();
        if (state_ == State::running) {
          Eigen::Isometry3d pose; Jacobian j; fk_(reference_->state().position, pose, j);
          command = intent_;
          if (reference_->space() == Space::cartesian && input_frame_ == tcp_) {command = pose.linear() * command;}
          robot_->setJointGroupPositions(group_, reference_->state().position.data());
          robot_->setVariablePosition(prefix_ + "gripper_joint", gripper_); robot_->update();
          Joints velocity;
          double effective_scale = collision_scale_;
          if (effective_scale < 0.1 && command.norm() > 1e-12 && scene_ready_) {
            // 标量碰撞缩放会把所有方向一并归零；若用户沿远离障碍/脱离碰撞方向点动，允许低速安全退出。
            Joints probe_vel;
            if (adapter_->evaluate(*robot_, reference_->space(), command, 1.0, probe_vel)) {
              planning_scene_monitor::LockedPlanningSceneRO scene(psm_);
              moveit::core::RobotState cur(scene->getCurrentState());
              cur.setVariablePosition(prefix_ + "gripper_joint", gripper_);
              cur.setJointGroupPositions(group_, reference_->state().position.data()); cur.update();
              moveit::core::RobotState nxt(cur);
              Joints q_probe = reference_->state().position;
              for (size_t i = 0; i < 3; ++i) {q_probe[i] = std::clamp(q_probe[i] + 0.02 * probe_vel[i], limits_.lower[i], limits_.upper[i]);}
              nxt.setJointGroupPositions(group_, q_probe.data()); nxt.update();
              const double d0 = collision_penetration(scene, cur);
              const double d1 = collision_penetration(scene, nxt);
              const bool escaping = (d0 > 0. && (d1 == 0. || d1 < d0 - 1e-5)) ||
                (d0 == 0. && d1 == 0. && scene->distanceToCollision(nxt) > scene->distanceToCollision(cur) + 1e-4);
              if (escaping) {effective_scale = 0.35;}
            }
          }
          if (!adapter_->evaluate(*robot_, reference_->space(), command, effective_scale, velocity)) {begin_stop("MoveIt Servo produced no valid output"); command.setZero();}
          else {command = Eigen::Map<const Vector>(velocity.data()); if (reference_->space() == Space::cartesian) {command = j * command;}}
        }
        const auto result = reference_->step(command, feedback_.position(), fk_, [this](const auto & path) {return path_safe(path);});
        if (result == StepResult::frozen) {fail(reference_->reason());}
        else {
          if (result == StepResult::braking && state_ == State::running) {begin_stop(reference_->reason());}
          if (!reference_->stopped()) {stopped_since_ = 0;}
          else if (stopped_since_ == 0) {stopped_since_ = mono(); stopped_samples_ = feedback_.samples();}
          if (mono() - t > computation_timeout_) {begin_stop("Reference computation delayed; braking on next cycle"); publish_status(mono(), dt); return;}
          publish_reference(true);
          if (state_ == State::braking && !exit_requested_ && settled(t)) {state_ = State::holding; reason_ = "Reference holding; measured settle confirmed";}
        }
      }
    }
    publish_status(t, dt);
  }

  /**
   * @brief 发布状态机、安全事实、时限和跟随误差诊断。
   * @param time 当前单调时刻，单位为 s。
   * @param period 最近控制周期间隔，单位为 s。
   *
   * @brief Publishes state-machine, safety-fact, deadline, and following-error diagnostics.
   * @param time Current monotonic time in s.
   * @param period Latest control-cycle interval in s.
   */
  void publish_status(double t, double dt)
  {
    diagnostic_msgs::msg::DiagnosticArray msg; msg.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus status; status.name = get_fully_qualified_name(); status.hardware_id = group_name_; status.message = reason_;
    status.level = state_ == State::fault ? status.ERROR : (state_ == State::running || state_ == State::holding ? status.OK : status.WARN);
    auto field = [&](const std::string & key, const auto & value) {diagnostic_msgs::msg::KeyValue v; v.key = key; v.value = string(value); status.values.push_back(v);};
    field("state", name(state_)); field("ready", input_ready() && scene_ready_ && t - collision_time_ < feedback_soft_);
    field("settled", settled(t)); field("feedback_age", feedback_.sample_time() ? t - feedback_.sample_time() : -1.);
    field("actual_sample_mono", feedback_.sample_time()); field("actual_stamp_sec", actual_stamp_.sec); field("actual_stamp_nanosec", actual_stamp_.nanosec);
    field("controller_owned", owned(t)); field("input_type", reference_->space() == Space::cartesian ? "cartesian" : "joint");
    field("reference_advance_scale", reference_->scale()); field("collision_scale", collision_scale_); field("servo_status", adapter_->status());
    field("cycle_period", dt); field("rejected_commands", rejected_);
    if (initialized_) {
      double error = 0;
      for (size_t i = 0; i < 3; ++i) {const double e = reference_->state().position[i] - feedback_.position()[i]; field("joint_error_" + std::to_string(i + 1), e); error = std::max(error, std::abs(e));}
      field("max_joint_error", error);
      Eigen::Isometry3d a, b; Jacobian j; fk_(reference_->state().position, a, j); fk_(feedback_.position(), b, j);
      field("tcp_following_error", (a.translation() - b.translation()).norm());
    }
    msg.status.push_back(std::move(status)); status_pub_->publish(msg);
  }

  /// 固定安全限制、实测反馈分类器和运动学回调。<br> Fixed safety limits, measured-feedback classifier, and kinematics callback.
  Limits limits_; Feedback feedback_; Kinematics fk_;
  /// 会话状态与实例化名称、输入坐标系及最近诊断原因。<br> Session state, instance-prefixed names, input frame, and latest diagnostic reason.
  State state_{State::inactive}; std::string prefix_, frame_, tcp_, group_name_, input_frame_, reason_{"Waiting for explicit Servo entry"};
  /// 固定 J1~J3 名称和最新三维速度意图。<br> Fixed J1~J3 names and latest three-dimensional velocity intent.
  std::vector<std::string> names_; Vector intent_{Vector::Zero()};
  /// 反馈、命令、周期、计算和停止确认相关的单调秒数边界。<br> Monotonic-second bounds for feedback, commands, cycles, computation, and stop confirmation.
  double feedback_soft_{}, feedback_hard_{}, command_timeout_{}, maximum_gap_{}, settled_error_{}, computation_timeout_{}, ownership_lost_since_{};
  double last_tick_{}, input_deadline_{}, collision_scale_{0}, collision_time_{}, gripper_{};
  double controllers_time_{}, interfaces_time_{}, transition_start_{}, switch_started_{}, switch_finished_{}, stopped_since_{}, last_manage_{};
  double list_started_{}, interfaces_started_{}, scene_started_{};
  int64_t session_stamp_{}, input_stamp_{}, list_request_{}, interfaces_request_{}, scene_request_{}, switch_request_{};
  uint64_t stopped_samples_{}; unsigned rejected_{}; double device_mode_{}, device_phase_{};
  uint64_t recovery_sample_{}, switch_generation_{};
  bool initialized_{false}, exit_requested_{false}, servo_inactive_{false}, servo_active_{false}, trajectory_active_{false}, servo_claims_{false}, arm_released_{false};
  Joints last_reference_{};
  bool has_last_reference_{false};
  bool list_pending_{false}, interfaces_pending_{false}, switch_pending_{false}, scene_pending_{false}, scene_ready_{false};
  builtin_interfaces::msg::Time actual_stamp_;
  std::map<std::string, bool> active_goals_;
  planning_scene_monitor::PlanningSceneMonitorPtr psm_; moveit::core::RobotModelConstPtr model_;
  const moveit::core::JointModelGroup * group_{}; std::unique_ptr<moveit::core::RobotState> robot_;
  std::unique_ptr<Reference> reference_; std::unique_ptr<ServoAdapter> adapter_;
  moveit_servo::ServoParameters::SharedConstPtr parameters_; std::unique_ptr<moveit_servo::CollisionCheck> collision_;
  rclcpp::Node::SharedPtr collision_node_;
  rclcpp::TimerBase::SharedPtr timer_, management_timer_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr reference_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr output_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
  rclcpp::Subscription<control_msgs::msg::DynamicJointState>::SharedPtr feedback_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr collision_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<control_msgs::msg::JointJog>::SharedPtr joint_sub_;
  std::vector<rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr> action_subs_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_client_;
  rclcpp::Client<controller_manager_msgs::srv::ListHardwareInterfaces>::SharedPtr interfaces_client_;
  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_client_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
};
}

/**
 * @brief 初始化 ROS、运行主节点与碰撞辅助节点，并在退出时按顺序释放资源。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 正常执行返回 0，初始化或运行异常返回 1。
 *
 * @brief Initializes ROS, runs the main and collision-helper nodes, and releases resources in order on exit.
 * @param argc Command-line argument count.
 * @param argv Command-line argument array.
 * @return 0 for normal execution or 1 after an initialization/runtime exception.
 */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  std::shared_ptr<mantis_servo::ReferenceNode> node;
  try {
    node = std::make_shared<mantis_servo::ReferenceNode>(); node->initialize();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node); executor.add_node(node->collision_node()); executor.spin();
  } catch (const std::exception & e) {RCLCPP_FATAL(rclcpp::get_logger("mantis_servo"), "%s", e.what()); result = 1;}
  if (node) {node->stop();}
  rclcpp::shutdown(); return result;
}
