/**
 * @file hardware_monitor.cpp
 * @brief 常驻只读硬件状态桥接与受控软重启节点（以及可选的一次性硬件就绪等待门控）。
 * @details 以 ConnectOnly 只读连接 hardwared，永不申请控制会话或写入运动目标：
 *   - 常规模式（wait_ready_only=false）：持续发布 diagnostic_msgs/DiagnosticArray 至
 *     hardware_monitor/status，并通过 std_srvs/Trigger 在 hardware_monitor/reboot 提供软重启服务。
 *   - 门控模式（wait_ready_only=true）：静默等待 hardwared 进入 READY/HOLD/CONTROLLED 且反馈新鲜后以 0 退出，
 *     用于在 12V 尚未接通或固件锁存期间避免 ros2_control 反复崩溃重启。
 */

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <mantis/device.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

using namespace std::chrono_literals;

namespace
{
bool ready_to_control(const mantis::ipc::State & s)
{
  const bool phase_ok = s.phase() == mantis::ipc::READY ||
    s.phase() == mantis::ipc::CONTROLLED ||
    (s.phase() == mantis::ipc::HOLD && s.hold_confirmed());
  return s.valid() && s.fresh() && phase_ok;
}

std::string code_prefix(mantis::ipc::Code code)
{
  switch (code) {
    case mantis::ipc::BUSY: return "BUSY";
    case mantis::ipc::NOT_READY: return "NOT_READY";
    case mantis::ipc::TIMEOUT: return "TIMEOUT";
    case mantis::ipc::UNSUPPORTED: return "UNSUPPORTED";
    case mantis::ipc::INVALID_ARGUMENT: return "INVALID_ARGUMENT";
    case mantis::ipc::INCOMPATIBLE: return "UNSUPPORTED";
    default: return "HARDWARE_FAULT";
  }
}

void append_kv(
  diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key,
  const std::string & value)
{
  diagnostic_msgs::msg::KeyValue kv;
  kv.key = key;
  kv.value = value;
  status.values.push_back(std::move(kv));
}

class HardwareMonitorNode : public rclcpp::Node
{
public:
  HardwareMonitorNode()
  : Node("hardware_monitor")
  {
    socket_path_ = declare_parameter<std::string>("socket_path", "/run/tnca-mantis/hardware.sock");
    wait_ready_only_ = declare_parameter<bool>("wait_ready_only", false);
    const double rate_hz = declare_parameter<double>("publish_rate_hz", 5.0);
    if (!wait_ready_only_) {
      pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("hardware_monitor/status", 10);
      reboot_srv_ = create_service<std_srvs::srv::Trigger>(
        "hardware_monitor/reboot",
        [this](
          const std::shared_ptr<std_srvs::srv::Trigger::Request>,
          std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          handle_reboot(*response);
        });
      const auto period_ms = std::chrono::milliseconds(
        static_cast<int64_t>(1000.0 / (rate_hz > 0.5 ? rate_hz : 5.0)));
      timer_ = create_wall_timer(period_ms, [this] { publish_status(); });
    }
  }

  bool wait_ready_only() const { return wait_ready_only_; }

  int run_ready_gate()
  {
    RCLCPP_INFO(get_logger(), "Waiting for hardwared (%s) to report READY/HOLD", socket_path_.c_str());
    bool logged_fault = false;
    while (rclcpp::ok()) {
      std::optional<mantis::ipc::State> snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (device_) {
          try {
            snapshot = device_->state();
            if (device_->last_write_result().code() == mantis::ipc::IO_ERROR) {
              device_.reset();
            }
          } catch (...) {
            device_.reset();
          }
        }
      }
      if (snapshot && ready_to_control(*snapshot)) {
        RCLCPP_INFO(get_logger(), "Hardware reported %s; starting control stack",
          mantis::ipc::DevicePhase_Name(snapshot->phase()).c_str());
        return 0;
      }
      if (snapshot && !logged_fault &&
        (snapshot->phase() == mantis::ipc::FAULT || snapshot->diagnostic().startup() == 3))
      {
        logged_fault = true;
        RCLCPP_WARN(get_logger(),
          "Hardware is in %s (firmware phase='%s', fault='%s'); keeping control stack paused until recovered or rebooted",
          mantis::ipc::DevicePhase_Name(snapshot->phase()).c_str(),
          snapshot->diagnostic().phase().c_str(),
          snapshot->diagnostic().fault().c_str());
      } else if (snapshot && snapshot->phase() != mantis::ipc::FAULT && snapshot->diagnostic().startup() != 3) {
        logged_fault = false;
      }
      rclcpp::spin_some(shared_from_this());
      std::this_thread::sleep_for(50ms);
    }
    return 1;
  }

private:
  void ensure_connected_locked()
  {
    if (device_ || socket_path_.empty() || !std::filesystem::exists(socket_path_)) {
      return;
    }
    try {
      mantis::OpenOptions opts;
      opts.socket_path = socket_path_;
      opts.policy = mantis::OpenPolicy::ConnectOnly;
      opts.timeout = 1500ms;
      opts.state_rate = 10;
      device_ = std::make_unique<mantis::Device>(mantis::Device::open(opts));
    } catch (...) {
      device_.reset();
    }
  }

  void publish_status()
  {
    std::optional<mantis::ipc::State> snapshot;
    bool connected = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ensure_connected_locked();
      if (device_) {
        try {
          snapshot = device_->state();
          if (device_->last_write_result().code() == mantis::ipc::IO_ERROR) {
            device_.reset();
            connected = false;
          } else {
            connected = snapshot->phase() != mantis::ipc::DISCONNECTED;
          }
        } catch (...) {
          device_.reset();
        }
      }
    }

    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "hardware_monitor";
    st.hardware_id = socket_path_;
    if (!snapshot || !connected) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      st.message = "hardwared not connected";
      append_kv(st, "connected", "false");
      append_kv(st, "device_phase", "0");
      append_kv(st, "device_mode", "0");
      append_kv(st, "hold_confirmed", "false");
      append_kv(st, "firmware_startup", "0");
      append_kv(st, "firmware_phase", "");
      append_kv(st, "firmware_fault", "");
      append_kv(st, "firmware_fault_servo", "0");
      append_kv(st, "power_ok", "false");
      append_kv(st, "voltage_v", "0.000");
      append_kv(st, "fault_code", "0");
      append_kv(st, "fault_message", "");
      append_kv(st, "reboot_supported", "false");
    } else {
      const auto & s = *snapshot;
      const auto & d = s.diagnostic();
      const bool faulted = s.phase() == mantis::ipc::FAULT || d.startup() == 3 ||
        s.fault().code() != mantis::ipc::OK;
      st.level = faulted ? diagnostic_msgs::msg::DiagnosticStatus::ERROR :
        (ready_to_control(s) ? diagnostic_msgs::msg::DiagnosticStatus::OK :
         diagnostic_msgs::msg::DiagnosticStatus::WARN);
      st.message = !s.fault().message().empty() ? s.fault().message() :
        (!d.phase().empty() ? d.phase() : mantis::ipc::DevicePhase_Name(s.phase()));
      char vbuf[32];
      std::snprintf(vbuf, sizeof(vbuf), "%.3f", d.voltage_v());
      append_kv(st, "connected", "true");
      append_kv(st, "device_phase", std::to_string(static_cast<int>(s.phase())));
      append_kv(st, "device_mode", std::to_string(static_cast<int>(s.mode())));
      append_kv(st, "hold_confirmed", s.hold_confirmed() ? "true" : "false");
      append_kv(st, "firmware_startup", std::to_string(d.startup()));
      append_kv(st, "firmware_phase", d.phase());
      append_kv(st, "firmware_fault", d.fault());
      append_kv(st, "firmware_fault_servo", std::to_string(d.fault_servo()));
      append_kv(st, "power_ok", d.power_ok() ? "true" : "false");
      append_kv(st, "voltage_v", vbuf);
      append_kv(st, "fault_code", std::to_string(static_cast<int>(s.fault().code())));
      append_kv(st, "fault_message", s.fault().message());
      append_kv(st, "reboot_supported", "true");
    }
    array.status.push_back(std::move(st));
    pub_->publish(array);
  }

  void handle_reboot(std_srvs::srv::Trigger::Response & response)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ensure_connected_locked();
    if (!device_) {
      response.success = false;
      response.message = "NOT_READY:hardwared is not connected";
      return;
    }
    const auto deadline = std::chrono::steady_clock::now() + 1500ms;
    for (;;) {
      try {
        const std::string reply = device_->reboot();
        response.success = true;
        response.message = reply;
        return;
      } catch (const mantis::Error & e) {
        const std::string what = e.what();
        const bool transient_serial_busy = e.result().code() == mantis::ipc::BUSY &&
          what.find("low-rate serial transaction") != std::string::npos;
        if (transient_serial_busy && std::chrono::steady_clock::now() < deadline) {
          std::this_thread::sleep_for(30ms);
          continue;
        }
        if (e.result().code() == mantis::ipc::IO_ERROR) {
          device_.reset();
        }
        response.success = false;
        response.message = code_prefix(e.result().code()) + ":" + what;
        return;
      } catch (const std::exception & e) {
        device_.reset();
        response.success = false;
        response.message = std::string("INTERNAL_ERROR:") + e.what();
        return;
      }
    }
  }

  std::string socket_path_;
  bool wait_ready_only_{false};
  std::mutex mutex_;
  std::unique_ptr<mantis::Device> device_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reboot_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HardwareMonitorNode>();
  int rc = 0;
  if (node->wait_ready_only()) {
    rc = node->run_ready_gate();
  } else {
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
  return rc;
}
