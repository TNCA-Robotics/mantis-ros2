#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <future>
#include <mutex>
#include <thread>

#include <gtest/gtest.h>
#include <mantis_hardware_interface/mantis_system.hpp>

namespace
{
namespace ipc = mantis::ipc;
using Callback = hardware_interface::CallbackReturn;
using Return = hardware_interface::return_type;
using System = mantis_hardware_interface::MantisSystem;
using namespace std::chrono_literals;

// 使用 SDK 导出的 Protobuf 定义提供可控制的 UDS 设备事实，不回显运动目标。
class HardwaredFixture
{
public:
  HardwaredFixture()
  {
    char directory[] = "/tmp/mantis-ros-test-XXXXXX";
    folder = mkdtemp(directory);
    path = folder + "/hardware.sock";
    listener = socket(AF_UNIX, SOCK_STREAM, 0);
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::strcpy(address.sun_path, path.c_str());
    if (bind(listener, reinterpret_cast<sockaddr *>(&address), sizeof(address)) || listen(listener, 1)) {
      throw std::runtime_error("Failed to create test UDS socket");
    }
    state.set_phase(ipc::READY);
    state.set_valid(true);
    state.set_fresh(true);
    state.set_diagnostics_fresh(true);
    state.set_online_mask(31);
    state.set_simulation(true);
    state.mutable_diagnostic()->set_active_gripper_profile("GRIPPER_A_V1");
    for (double q : {0.3, -0.2, 1.2, 0.4}) {state.add_position(q); state.add_velocity(0);}
    worker = std::thread([this] {run();});
  }

  ~HardwaredFixture()
  {
    running = false;
    shutdown(listener, SHUT_RDWR);
    if (worker.joinable()) {worker.join();}
    close(listener);
    unlink(path.c_str());
    rmdir(folder.c_str());
  }

  void change(const std::function<void()> & edit) {std::lock_guard<std::mutex> lock(mutex); edit();}
  bool wait(const std::function<bool()> & condition)
  {
    for (unsigned i = 0; i < 600; ++i) {
      {std::lock_guard<std::mutex> lock(mutex); if (condition()) {return true;}}
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  std::string path, folder;
  ipc::State state;
  ipc::JointTargets target;
  ipc::Code reject{ipc::OK};
  bool match{true}, freeze{false}, publish{true}, zero_wall{false};
  std::atomic<bool> disconnect{false};
  unsigned keeps{}, holds{}, writes{}, releases{};
  std::vector<double> written_targets;
  unsigned busy_torque{}, busy_reset{}, not_ready_reset{};
  uint64_t hold_delay_ns{};

private:
  void send_message(int fd, const ipc::Envelope & e)
  {
    const auto bytes = e.SerializeAsString();
    const auto size = htonl(bytes.size());
    std::string packet(reinterpret_cast<const char *>(&size), 4);
    packet += bytes;
    size_t offset = 0;
    while (offset < packet.size()) {
      const auto n = send(fd, packet.data() + offset, packet.size() - offset, MSG_NOSIGNAL);
      if (n <= 0) {return;}
      offset += n;
    }
  }

  void stamp()
  {
    const auto now = mantis::monotonic_ns();
    state.set_published_mono_ns(now);
    if (!freeze) {
      state.set_sample_mono_ns(now - 5000000);
      state.set_sample_system_ns(zero_wall ? 0 : mantis::system_ns() - 5000000);
      state.set_sample_number(state.sample_number() + 1);
    }
    state.set_freshness_deadline_mono_ns(state.sample_mono_ns() + 400000000);
    state.set_diagnostic_deadline_mono_ns(now + 1000000000);
  }

  void respond(int fd, const ipc::Envelope & request)
  {
    std::lock_guard<std::mutex> lock(mutex);
    stamp();
    ipc::Envelope reply;
    reply.set_schema_version(1);
    reply.set_request_id(request.request_id());
    auto & response = *reply.mutable_response();
    const auto & r = request.request();
    if (r.has_get_state()) {*response.mutable_state() = state;}
    else if (r.has_get_device_info()) {
      auto & info = *response.mutable_device_info();
      info.set_product("Mantis");
      info.set_protocol("json-v1");
      info.set_mapping("mantis-urdf-v1");
      info.set_active_gripper_profile("GRIPPER_A_V1");
      info.set_source("serial");
      info.set_startup(2);
      info.set_speed_max(4096);
      info.set_acc_max(254);
      for (auto bounds : {std::pair<double, double>{-3.141592653589793, 3.141592653589793}, {-1.5707963267948966, 1.5707963267948966}, {-0.7853981633974483, 3.141592653589793}, {0, 2.15}}) {
        auto & limit = *info.add_joint_limits(); limit.set_min(bounds.first); limit.set_max(bounds.second);
      }
    } else if (r.has_get_configuration_state()) {
      auto & c = *response.mutable_configuration();
      c.set_schema_version(1); c.set_link3(200); c.set_camera("realsense_d405");
      c.set_expected_gripper_profile("GRIPPER_A_V1"); c.set_active_gripper_profile("GRIPPER_A_V1");
      c.set_matches(match); c.set_simulation(true);
    } else if (r.has_acquire_session()) {
      state.set_session(42); state.set_mode(r.acquire_session().mode());
      if (state.phase() == ipc::READY) {state.set_phase(ipc::CONTROLLED);}
      state.set_session_expires_mono_ns(mantis::monotonic_ns() + 1000000000);
      response.set_session(42);
    } else if (r.has_keep_alive()) {
      ++keeps; state.set_session_expires_mono_ns(mantis::monotonic_ns() + 1000000000);
    } else if (r.has_hold()) {
      ++holds; state.set_phase(ipc::HOLD); state.set_hold_confirmed(hold_delay_ns == 0);
      if (hold_delay_ns != 0) {
        hold_reply = reply;
        hold_reply.mutable_response();
        hold_at = mantis::monotonic_ns() + hold_delay_ns;
        return;
      }
    } else if (r.has_release_session()) {
      ++releases; state.set_session(0); state.set_phase(ipc::HOLD);
    } else if (r.has_set_control_mode()) {
      if (!state.hold_confirmed() || r.set_control_mode().expected_mode() != state.mode()) {
        response.mutable_result()->set_code(ipc::MODE_MISMATCH);
      } else {state.set_mode(r.set_control_mode().target_mode());}
    } else if (r.has_reset_fault()) {
      if (busy_reset > 0) {--busy_reset; response.mutable_result()->set_code(ipc::BUSY);}
      else if (not_ready_reset > 0) {--not_ready_reset; response.mutable_result()->set_code(ipc::NOT_READY);}
      else {state.set_phase(ipc::CONTROLLED); state.set_hold_confirmed(false); state.clear_fault();}
    } else if (r.has_set_torque() && busy_torque > 0) {
      --busy_torque; response.mutable_result()->set_code(ipc::BUSY);
    } else if (r.has_write_joint_targets()) {
      ++writes; target = r.write_joint_targets(); written_targets.push_back(target.position(0));
      response.mutable_result()->set_code(reject);
    }
    send_message(fd, reply);
  }

  void run()
  {
    while (running) {
      const int fd = accept(listener, nullptr, nullptr);
      if (fd < 0) {return;}
      std::string buffer;
      while (running) {
        if (disconnect.exchange(false)) {break;}
        pollfd event{fd, POLLIN, 0};
        poll(&event, 1, 5);
        if (event.revents & (POLLHUP | POLLERR)) {break;}
        if (event.revents & POLLIN) {
          char bytes[4096];
          const auto n = recv(fd, bytes, sizeof(bytes), 0);
          if (n <= 0) {break;}
          buffer.append(bytes, n);
          while (buffer.size() >= 4) {
            uint32_t size; std::memcpy(&size, buffer.data(), 4); size = ntohl(size);
            if (buffer.size() < size + 4) {break;}
            ipc::Envelope request; request.ParseFromArray(buffer.data() + 4, size);
            buffer.erase(0, size + 4); respond(fd, request);
          }
        }
        std::lock_guard<std::mutex> lock(mutex);
        if (hold_at != 0 && mantis::monotonic_ns() >= hold_at) {
          state.set_hold_confirmed(true);
          send_message(fd, hold_reply);
          hold_at = 0;
        }
        if (publish) {
          stamp(); ipc::Envelope e; e.set_schema_version(1); *e.mutable_state() = state; send_message(fd, e);
        }
      }
      close(fd);
    }
  }

  int listener{-1};
  std::atomic<bool> running{true};
  std::thread worker;
  std::mutex mutex;
  uint64_t hold_at{};
  ipc::Envelope hold_reply;
};

hardware_interface::HardwareInfo make_info(const std::string & path)
{
  hardware_interface::HardwareInfo info;
  info.name = "mantis_system";
  info.type = "system";
  info.hardware_parameters = {{"link3", "200"}, {"gripper", "gripper_a"}, {"camera", "realsense_d405"},
    {"socket_path", path}, {"simulation", "true"}, {"rpc_timeout_ms", "300"}};
  const std::array<std::string, 4> lower = {"-3.141592653589793", "-1.5707963267948966", "-0.7853981633974483", "0"};
  const std::array<std::string, 4> upper = {"3.141592653589793", "1.5707963267948966", "3.141592653589793", "2.15"};
  for (size_t i = 0; i < 4; ++i) {
    hardware_interface::ComponentInfo joint;
    joint.name = i < 3 ? "mantis_joint_" + std::to_string(i + 1) : "mantis_gripper_joint";
    for (const auto & name : {"position", "servo_position"}) {
      if (i == 3 && std::string(name) == "servo_position") {continue;}
      hardware_interface::InterfaceInfo interface; interface.name = name;
      interface.min = lower[i]; interface.max = upper[i]; joint.command_interfaces.push_back(interface);
    }
    for (const auto & name : {"position", "velocity", "sample_time_sec", "sample_time_nanosec", "sample_number", "state_valid", "device_phase", "device_mode", "fault_code", "simulation", "sample_mono_seconds", "hold_confirmed", "commanded_position"}) {
      hardware_interface::InterfaceInfo interface; interface.name = name; joint.state_interfaces.push_back(interface);
    }
    info.joints.push_back(joint);
  }
  return info;
}

const rclcpp_lifecycle::State LIFECYCLE;
const rclcpp::Time TIME(0);
const rclcpp::Duration PERIOD = rclcpp::Duration::from_seconds(0.02);
const std::vector<std::string> ARM = {"mantis_joint_1/position", "mantis_joint_2/position", "mantis_joint_3/position"};
const std::vector<std::string> SERVO = {"mantis_joint_1/servo_position", "mantis_joint_2/servo_position", "mantis_joint_3/servo_position"};
const std::vector<std::string> ALL = {
  "mantis_joint_1/position", "mantis_joint_2/position", "mantis_joint_3/position",
  "mantis_gripper_joint/position"};

class HardwareTest : public ::testing::Test
{
protected:
  HardwaredFixture daemon;
  System hardware;
  void activate()
  {
    ASSERT_EQ(hardware.on_init(make_info(daemon.path)), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_configure(LIFECYCLE), Callback::SUCCESS);
    ASSERT_EQ(hardware.on_activate(LIFECYCLE), Callback::SUCCESS);
  }
  void start_arm()
  {
    ASSERT_EQ(hardware.prepare_command_mode_switch(ARM, {}), Return::OK);
    ASSERT_EQ(hardware.perform_command_mode_switch(ARM, {}), Return::OK);
  }
};

TEST_F(HardwareTest, ActualFeedbackAndActivationTargets)
{
  activate();
  auto commands = hardware.export_command_interfaces();
  auto states = hardware.export_state_interfaces();
  EXPECT_DOUBLE_EQ(commands[0].get_value(), 0.3);
  start_arm();
  commands[0].set_value(0.8);
  ASSERT_EQ(hardware.write(TIME, PERIOD), Return::OK);
  ASSERT_TRUE(daemon.wait([&] {return daemon.writes > 0;}));
  EXPECT_EQ(hardware.read(TIME, PERIOD), Return::OK);
  EXPECT_DOUBLE_EQ(states[0].get_value(), 0.3);
  daemon.change([&] {
    EXPECT_DOUBLE_EQ(daemon.target.position(0), 0.8);
    EXPECT_GT(daemon.target.deadline_mono_ns(), mantis::monotonic_ns());
    EXPECT_EQ(daemon.target.mode(), ipc::TRAJECTORY);
  });
}

TEST_F(HardwareTest, ModeSwitchClaimsAndHold)
{
  activate(); start_arm();
  EXPECT_EQ(hardware.prepare_command_mode_switch(SERVO, {}), Return::ERROR);
  EXPECT_EQ(hardware.prepare_command_mode_switch({SERVO[0]}, ARM), Return::ERROR);
  EXPECT_EQ(hardware.prepare_command_mode_switch({"other_joint/position"}, {}), Return::OK);
  ASSERT_EQ(hardware.prepare_command_mode_switch(SERVO, ARM), Return::OK);
  ASSERT_EQ(hardware.perform_command_mode_switch(SERVO, ARM), Return::OK);
  EXPECT_EQ(hardware.write(TIME, PERIOD), Return::OK);
  ASSERT_TRUE(daemon.wait([&] {return daemon.target.mode() == ipc::SERVO;}));
  EXPECT_EQ(hardware.on_deactivate(LIFECYCLE), Callback::SUCCESS);
  daemon.change([&] {EXPECT_GE(daemon.holds, 2u); EXPECT_EQ(daemon.releases, 1u);});
}

TEST_F(HardwareTest, CachedFeedbackKeepsOriginalIdentityAcrossControlCycles)
{
  activate(); start_arm();
  daemon.change([&] {daemon.freeze = true;});
  std::this_thread::sleep_for(15ms);
  ASSERT_EQ(hardware.read(TIME, PERIOD), Return::OK);
  auto states = hardware.export_state_interfaces();
  const auto sample = states[4].get_value();
  const auto sec = states[2].get_value(), ns = states[3].get_value();
  for (int i = 0; i < 4; ++i) {
    std::this_thread::sleep_for(20ms);
    ASSERT_EQ(hardware.read(TIME, PERIOD), Return::OK);
    ASSERT_EQ(hardware.write(TIME, PERIOD), Return::OK);
    EXPECT_EQ(states[4].get_value(), sample);
    EXPECT_EQ(states[2].get_value(), sec); EXPECT_EQ(states[3].get_value(), ns);
  }
}

TEST_F(HardwareTest, UnclaimedControllersRemainHeldUntilExplicitActivation)
{
  activate(); start_arm();
  ASSERT_EQ(hardware.prepare_command_mode_switch({}, ARM), Return::OK);
  ASSERT_EQ(hardware.perform_command_mode_switch({}, ARM), Return::OK);
  for (int i = 0; i < 5; ++i) {
    ASSERT_EQ(hardware.read(TIME, PERIOD), Return::OK);
    ASSERT_EQ(hardware.write(TIME, PERIOD), Return::OK);
    daemon.change([&] {EXPECT_EQ(daemon.state.phase(), ipc::HOLD); EXPECT_TRUE(daemon.state.hold_confirmed());});
    std::this_thread::sleep_for(20ms);
  }
  start_arm();
  ASSERT_EQ(hardware.write(TIME, PERIOD), Return::OK);
  daemon.change([&] {EXPECT_EQ(daemon.state.phase(), ipc::CONTROLLED);});
}

TEST_F(HardwareTest, HoldReplyCanUseQueriedStateWhilePushIsPaused)
{
  activate(); start_arm();
  unsigned before = 0;
  daemon.change([&] {daemon.publish = false; before = daemon.holds;});
  auto preparing = std::async(std::launch::async, [&] {return hardware.prepare_command_mode_switch({}, ARM);});
  ASSERT_TRUE(daemon.wait([&] {return daemon.holds > before;}));
  EXPECT_EQ(preparing.wait_for(200ms), std::future_status::ready);
  daemon.change([&] {daemon.publish = true;});
  ASSERT_EQ(preparing.get(), Return::OK);
  EXPECT_EQ(hardware.perform_command_mode_switch({}, ARM), Return::OK);
}

TEST_F(HardwareTest, ConfigurationMismatchPreventsSession)
{
  daemon.change([&] {daemon.match = false;});
  ASSERT_EQ(hardware.on_init(make_info(daemon.path)), Callback::SUCCESS);
  EXPECT_EQ(hardware.on_configure(LIFECYCLE), Callback::FAILURE);
  daemon.change([&] {EXPECT_EQ(daemon.state.session(), 0u);});
}

TEST_F(HardwareTest, JointOrderUsesLogicalNames)
{
  auto info = make_info(daemon.path);
  std::reverse(info.joints.begin(), info.joints.end());
  ASSERT_EQ(hardware.on_init(info), Callback::SUCCESS);
  ASSERT_EQ(hardware.on_configure(LIFECYCLE), Callback::SUCCESS);
  auto states = hardware.export_state_interfaces();
  EXPECT_EQ(states[0].get_name(), "mantis_joint_1/position");
  EXPECT_DOUBLE_EQ(states[0].get_value(), 0.3);
}

TEST_F(HardwareTest, StaleSampleInvalidatesStates)
{
  activate();
  unsigned holds = 0;
  daemon.change([&] {
    holds = daemon.holds;
    daemon.freeze = true;
    daemon.state.set_sample_mono_ns(mantis::monotonic_ns() - 500000000);
  });
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(hardware.read(TIME, PERIOD), Return::OK);
  auto states = hardware.export_state_interfaces();
  EXPECT_DOUBLE_EQ(states[0].get_value(), 0.3);
  EXPECT_DOUBLE_EQ(states[5].get_value(), 0.);
  EXPECT_TRUE(daemon.wait([&] {return daemon.holds > holds;}));
}

TEST_F(HardwareTest, AsynchronousWriteRejectionStopsControl)
{
  activate(); start_arm();
  // 启动空闲期间不向底层刷写实测位置，避免纯 P 关节抖动下沉；收到新目标后才下发并校验异步拒绝。
  ASSERT_EQ(hardware.write(TIME, PERIOD), Return::OK);
  daemon.change([&] {EXPECT_EQ(daemon.writes, 0u);});
  auto commands = hardware.export_command_interfaces();
  commands[0].set_value(0.35);
  daemon.change([&] {daemon.reject = ipc::MODE_MISMATCH;});
  ASSERT_EQ(hardware.write(TIME, PERIOD), Return::OK);
  ASSERT_TRUE(daemon.wait([&] {return daemon.writes > 0;}));
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(hardware.write(TIME, PERIOD), Return::OK);
}

TEST_F(HardwareTest, ControlLoopStallDoesNotRenewForever)
{
  activate();
  unsigned holds = 0;
  daemon.change([&] {holds = daemon.holds;});
  ASSERT_TRUE(daemon.wait([&] {return daemon.holds > holds;}));
  unsigned keeps = 0;
  daemon.change([&] {keeps = daemon.keeps;});
  std::this_thread::sleep_for(300ms);
  daemon.change([&] {EXPECT_EQ(daemon.keeps, keeps);});
}

TEST_F(HardwareTest, SessionLossStopsControl)
{
  activate();
  daemon.change([&] {daemon.state.set_session(99);});
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(hardware.read(TIME, PERIOD), Return::OK);
}

TEST_F(HardwareTest, DeactivationRenewsSessionUntilHoldConfirmed)
{
  auto info = make_info(daemon.path);
  info.hardware_parameters["rpc_timeout_ms"] = "2000";
  ASSERT_EQ(hardware.on_init(info), Callback::SUCCESS);
  ASSERT_EQ(hardware.on_configure(LIFECYCLE), Callback::SUCCESS);
  ASSERT_EQ(hardware.on_activate(LIFECYCLE), Callback::SUCCESS);
  unsigned before = 0;
  daemon.change([&] {daemon.hold_delay_ns = 1200000000; before = daemon.keeps;});
  ASSERT_EQ(hardware.on_deactivate(LIFECYCLE), Callback::SUCCESS);
  daemon.change([&] {EXPECT_GE(daemon.keeps - before, 4u); EXPECT_EQ(daemon.releases, 1u);});
}

TEST_F(HardwareTest, ActivationWaitsForSerialTransaction)
{
  daemon.change([&] {daemon.busy_torque = 2; daemon.busy_reset = 2; daemon.not_ready_reset = 2;});
  activate();
  daemon.change([&] {
    EXPECT_EQ(daemon.busy_torque, 0u);
    EXPECT_EQ(daemon.busy_reset, 0u);
    EXPECT_EQ(daemon.not_ready_reset, 0u);
  });
}

TEST_F(HardwareTest, ReadyEnabledActivationAndCleanHoldRecovery)
{
  daemon.change([&] {
    for (int i = 0; i < 4; ++i) {daemon.state.mutable_diagnostic()->add_torque_enabled(1);}
  });
  activate();
  start_arm();
  daemon.change([&] {EXPECT_EQ(daemon.holds, 0u); EXPECT_EQ(daemon.state.phase(), ipc::CONTROLLED);});
  ASSERT_EQ(hardware.on_deactivate(LIFECYCLE), Callback::SUCCESS);
  daemon.change([&] {
    EXPECT_EQ(daemon.state.phase(), ipc::HOLD);
    EXPECT_TRUE(daemon.state.hold_confirmed());
    EXPECT_EQ(daemon.state.session(), 0u);
  });
  ASSERT_EQ(hardware.on_cleanup(LIFECYCLE), Callback::SUCCESS);
  ASSERT_EQ(hardware.on_configure(LIFECYCLE), Callback::SUCCESS);
  ASSERT_EQ(hardware.on_activate(LIFECYCLE), Callback::SUCCESS);
  daemon.change([&] {EXPECT_EQ(daemon.state.phase(), ipc::CONTROLLED);});
}

TEST(Initialization, RejectsWrongJointAndInterfaces)
{
  auto info = make_info("/tmp/unused-mantis.sock");
  info.joints[0].name = "joint_1";
  System wrong_name;
  EXPECT_EQ(wrong_name.on_init(info), Callback::ERROR);
  info = make_info("/tmp/unused-mantis.sock");
  info.joints[0].state_interfaces.pop_back();
  System missing_state;
  EXPECT_EQ(missing_state.on_init(info), Callback::ERROR);
}
}

TEST_F(HardwareTest, FeedbackAndIpcReconnectRecoverWithoutRecreatingHardware)
{
  activate(); start_arm();
  auto commands = hardware.export_command_interfaces();
  auto states = hardware.export_state_interfaces();
  for (bool reconnect : {false, true}) {
    daemon.change([&] {daemon.state.set_valid(false);});
    std::this_thread::sleep_for(20ms);
    hardware.read(TIME, PERIOD); hardware.write(TIME, PERIOD);
    ASSERT_EQ(states[5].get_value(), 0.);
    commands[0].set_value(0.9); hardware.write(TIME, PERIOD);
    daemon.change([&] {
      daemon.zero_wall = true; daemon.state.set_valid(true);
      daemon.state.mutable_fault()->set_code(ipc::STALE_COMMAND);
      daemon.state.set_phase(ipc::HOLD);
      if (reconnect) {daemon.state.set_session(0); daemon.disconnect = true;}
    });
    bool recovered = false;
    for (int i = 0; i < 300; ++i) {
      hardware.read(TIME, PERIOD); hardware.write(TIME, PERIOD);
      if (states[5].get_value() == 1.) {recovered = true; break;}
      std::this_thread::sleep_for(10ms);
    }
    ASSERT_TRUE(recovered);
    EXPECT_DOUBLE_EQ(commands[0].get_value(), 0.3);
    EXPECT_DOUBLE_EQ(states[2].get_value(), 0.);
    daemon.change([&] {EXPECT_EQ(std::count(daemon.written_targets.begin(), daemon.written_targets.end(), 0.9), 0);});
  }
}
TEST_F(HardwareTest, ActivationClampsSmallMeasuredLimitExcursion)
{
  daemon.change([&] {
    daemon.state.set_position(1, -1.66);
    daemon.state.set_position(3, -0.04);
  });
  activate();
  auto commands = hardware.export_command_interfaces();
  // J1~J3 各导出 position 与 servo_position 两个接口，因此 joint_2/position 位于索引 2。
  EXPECT_NEAR(commands[2].get_value(), -M_PI / 2.0, 1e-6);
  EXPECT_DOUBLE_EQ(commands.back().get_value(), 0.);
}

TEST_F(HardwareTest, RecoverySuppressesStaleControllerHoldTargetUntilNewCommand)
{
  activate(); start_arm();
  auto commands = hardware.export_command_interfaces();
  auto states = hardware.export_state_interfaces();
  // 先触发可恢复故障，再模拟控制器在恢复后的每个周期继续写回故障前旧保持目标 0.9。
  daemon.change([&] {daemon.state.set_valid(false);});
  std::this_thread::sleep_for(20ms);
  hardware.read(TIME, PERIOD); hardware.write(TIME, PERIOD);
  ASSERT_EQ(states[5].get_value(), 0.);
  daemon.change([&] {
    daemon.zero_wall = true; daemon.state.set_valid(true);
    daemon.state.mutable_fault()->set_code(ipc::STALE_COMMAND);
    daemon.state.set_phase(ipc::HOLD);
    daemon.written_targets.clear();
  });
  bool recovered = false;
  for (int i = 0; i < 300; ++i) {
    hardware.read(TIME, PERIOD);
    commands[0].set_value(0.9);
    hardware.write(TIME, PERIOD);
    if (states[5].get_value() == 1.) {recovered = true; break;}
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(recovered);
  // 故障恢复后即使控制器持续写回旧保持目标 0.9，底层也绝不能把 0.9 下发给舵机。
  for (int i = 0; i < 5; ++i) {
    hardware.read(TIME, PERIOD);
    commands[0].set_value(0.9);
    hardware.write(TIME, PERIOD);
  }
  std::this_thread::sleep_for(20ms);
  daemon.change([&] {EXPECT_EQ(std::count(daemon.written_targets.begin(), daemon.written_targets.end(), 0.9), 0);});
  // 单独操作夹爪只解除夹爪屏蔽，绝不能连带放出臂部的残留旧目标 0.9。
  commands.back().set_value(0.8);
  hardware.write(TIME, PERIOD);
  std::this_thread::sleep_for(20ms);
  daemon.change([&] {EXPECT_EQ(std::count(daemon.written_targets.begin(), daemon.written_targets.end(), 0.9), 0);});
  // 只有臂部控制器真正发出新命令（例如 0.45）时才解除臂部屏蔽并下发。
  commands[0].set_value(0.45);
  hardware.write(TIME, PERIOD);
  ASSERT_TRUE(daemon.wait([&] {return std::count(daemon.written_targets.begin(), daemon.written_targets.end(), 0.45) > 0;}));
}

TEST_F(HardwareTest, StartupGripperMoveDoesNotReleaseStaleArmStartupAnchor)
{
  const std::vector<std::string> GRIPPER = {"mantis_gripper_joint/position"};
  daemon.change([&] {daemon.state.set_position(2, 2.039);});
  activate();
  // 模拟真实 spawner 分步先激活臂部控制器、再激活夹爪控制器。
  ASSERT_EQ(hardware.prepare_command_mode_switch(ARM, {}), Return::OK);
  ASSERT_EQ(hardware.perform_command_mode_switch(ARM, {}), Return::OK);
  ASSERT_EQ(hardware.prepare_command_mode_switch(GRIPPER, {}), Return::OK);
  ASSERT_EQ(hardware.perform_command_mode_switch(GRIPPER, {}), Return::OK);
  auto commands = hardware.export_command_interfaces();
  // 未发送真实命令前两者均保持空闲，不刷写底层。
  ASSERT_EQ(hardware.read(TIME, PERIOD), Return::OK);
  ASSERT_EQ(hardware.write(TIME, PERIOD), Return::OK);
  daemon.change([&] {EXPECT_EQ(daemon.writes, 0u);});
  // 模拟激活后固件继续到位到 2.356，而臂部控制器仍停在旧启动锚点 2.039。
  daemon.change([&] {daemon.state.set_position(2, 2.356); daemon.written_targets.clear();});
  commands.back().set_value(0.9);
  hardware.read(TIME, PERIOD);
  hardware.write(TIME, PERIOD);
  ASSERT_TRUE(daemon.wait([&] {return !daemon.written_targets.empty();}));
  daemon.change([&] {
    EXPECT_EQ(std::count(daemon.written_targets.begin(), daemon.written_targets.end(), 2.039), 0);
  });
}

TEST_F(HardwareTest, StartupGripperMovePreservesCommandedArmTargetWithoutSag)
{
  const std::vector<std::string> GRIPPER = {"mantis_gripper_joint/position"};
  daemon.change([&] {
    // 模拟 hardwared 开机下发 ready_pose [0, 0, 2.356, 0]，纯 P 重力下垂到 [0, 0.01, 2.371, 0]。
    daemon.state.set_position(0, 0.0);
    daemon.state.set_position(1, 0.01);
    daemon.state.set_position(2, 2.371);
    daemon.state.set_position(3, 0.0);
    daemon.state.mutable_diagnostic()->clear_torque_enabled();
    for (int i = 0; i < 4; ++i) {daemon.state.mutable_diagnostic()->add_torque_enabled(1);}
    daemon.state.clear_commanded_position();
    for (double v : {0.0, 0.0, 2.356, 0.0}) {daemon.state.add_commanded_position(v);}
  });
  activate();
  ASSERT_EQ(hardware.prepare_command_mode_switch(ARM, {}), Return::OK);
  ASSERT_EQ(hardware.perform_command_mode_switch(ARM, {}), Return::OK);
  ASSERT_EQ(hardware.prepare_command_mode_switch(GRIPPER, {}), Return::OK);
  ASSERT_EQ(hardware.perform_command_mode_switch(GRIPPER, {}), Return::OK);
  auto states = hardware.export_state_interfaces();
  auto commands = hardware.export_command_interfaces();
  ASSERT_EQ(hardware.read(TIME, PERIOD), Return::OK);
  // 第 3 关节的 commanded_position 状态接口应直接透出 2.356（每关节 13 个状态接口，索引 2*13+12=38）。
  EXPECT_DOUBLE_EQ(states[2 * 13 + 12].get_value(), 2.356);
  // 首次只动夹爪时，臂部保持目标必须沿用 2.356 而非重力下垂后的 2.371。
  commands.back().set_value(0.9);
  ASSERT_EQ(hardware.write(TIME, PERIOD), Return::OK);
  ASSERT_TRUE(daemon.wait([&] {return daemon.writes > 0;}));
  daemon.change([&] {
    ASSERT_EQ(daemon.target.position_size(), 4);
    EXPECT_DOUBLE_EQ(daemon.target.position(0), 0.0);
    EXPECT_DOUBLE_EQ(daemon.target.position(1), 0.0);
    EXPECT_DOUBLE_EQ(daemon.target.position(2), 2.356);
  });
}
