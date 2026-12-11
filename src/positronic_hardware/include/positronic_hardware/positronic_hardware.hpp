// Copyright 2026 Positronic
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#ifndef POSITRONIC_HARDWARE__POSITRONIC_HARDWARE_HPP_
#define POSITRONIC_HARDWARE__POSITRONIC_HARDWARE_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>

#include "diagnostic_updater/diagnostic_updater.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "positronic_hardware/echo_timeout_report.hpp"
#include "positronic_hardware/fake_arm.hpp"
#include "positronic_hardware/fault_code.hpp"
#include "positronic_hardware/heartbeat_senders.hpp"
#include "positronic_hardware/joint_limit_check.hpp"
#include "positronic_hardware/link_watchdog.hpp"
#include "positronic_hardware/parameters.hpp"
#include "positronic_hardware/serial_arm.hpp"
#include "positronic_hardware/servo_gains.hpp"
#include "positronic_hardware/servo_temperature.hpp"
#include "positronic_hardware/tracking_check.hpp"
#include "positronic_hardware/velocity_estimator.hpp"
#include "positronic_interfaces/msg/heartbeat.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"

namespace positronic_hardware
{

/// The <gpio> of the <ros2_control> block that carries the fault, and its one state interface.
/// The supervisor reads "driver/fault_code".
inline constexpr std::string_view FAULT_GPIO{"driver"};
inline constexpr std::string_view FAULT_STATE{"fault_code"};

/// Prefix of the key of each servo temperature on /diagnostics, followed by the joint name
/// ("temperature_c/joint2_to_joint1"), value in whole degC. thermal_park.py reads them.
inline constexpr std::string_view TEMPERATURE_KEY_PREFIX{"temperature_c/"};
/// Key of the number of the reading those temperatures come from, on the same status, so
/// thermal_park.py counts a reading once, not once per message (#243). Absent with a backend
/// that does not count (the fake arm).
inline constexpr std::string_view TEMPERATURE_READING_KEY{"temperature_reading"};
/// #120: the age of the pose read() publishes, in seconds (SI), on the same gpio: the time from the
/// arrival of the reply that carried the pose to the read() that publishes it. NaN until the
/// first pose. Optional: exported only when the <gpio name="driver"> declares it, as
/// positronic_real.urdf.xacro does; nothing reads it yet.
inline constexpr std::string_view POSE_AGE_STATE{"pose_age_s"};

/// Where the safety supervisor publishes its heartbeat (#136), every check of its timer.
inline constexpr std::string_view SUPERVISOR_HEARTBEAT_TOPIC{"/safety_supervisor/heartbeat"};
/// The only node whose heartbeats count (ADR 0009, #209): while it is the topic's only publisher.
/// The supervisor's name in safety_supervisor.cpp and supervised.launch.py.
inline constexpr std::string_view SUPERVISOR_NODE{"/safety_supervisor"};

class RobotSystem : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /// Fills config_ from the <hardware> parameters through parameters.hpp, and logs the result:
  /// the reason on a refusal, one INFO line with every value otherwise. A typo in the URDF must
  /// stop the driver, not be ignored.
  bool read_parameters(const std::unordered_map<std::string, std::string> & parameters);

  /// Fills limits_ from the <limit> tags of the URDF (#34). It parses the URDF itself
  /// (info.original_xml): with <limits enable="false"/> on the joints, ros2_control leaves no
  /// position limit in info.limits. False, with an error logged, when a joint has no usable
  /// position limit: the driver must not run without its last guard.
  bool load_limits(const hardware_interface::HardwareInfo & info);

  /// Latches `code` (#35): stores it, asks the backend to stop the arm, and logs a link timeout
  /// once (an overheat is logged by check_temperatures(), which knows the joint and the value,
  /// a supervisor loss by read()).
  /// Only the first fault is kept; on_activate clears it. No allocation: safe from read().
  void raise_fault(FaultCode code);

  /// The driver's status on /diagnostics (#121): OK for no fault, ERROR with the name and the
  /// reason of the latched one. Runs on the executor that spins the component's node, beside a
  /// transition that may be replacing arm_: it reads fault_ only.
  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & status);
  /// on_init's part of #121: the Updater on the component's node, with diagnose() and the timer
  /// that publishes a new fault at once. Nothing without a node (most tests).
  void start_diagnostics(const std::string & hardware_id);
  /// on_activate's wait for a link that died after the first reply (#35, #121): true once the
  /// arm answers again before `deadline`, false with one log line if it stays silent.
  bool link_alive_by(std::chrono::steady_clock::time_point deadline);
  /// on_activate's wait for the first gripper reading, when the URDF has a gripper: true once
  /// one comes before `deadline`. False, with one log line, if it does not, or at once if the
  /// arm answers above GRIPPER_OPEN_VALUE (no gripper on the arm, #184).
  bool gripper_answered_by(std::chrono::steady_clock::time_point deadline);

  /// Refuses a bad command (#34): asks the backend to stop the arm and logs the joint name and
  /// value. write() then returns ERROR, which takes the component out of ACTIVE.
  void refuse(const CommandCheck & check);

  /// on_activate's report after power_on (#133): the fresh mode frames sent and acknowledged.
  void report_power_on() const;
  /// on_activate asks SCHED_FIFO at serial_priority for the serial thread (#186) and logs INFO
  /// with the priority it got, or WARN with the error when the kernel refused. A refusal changes
  /// nothing else.
  void request_scheduling();

  /// on_activate's temperature check, before the servos get torque: waits for the first reading
  /// and refuses an arm that was cut or is within ACTIVATE_COOLDOWN_C of the limit. False, with
  /// the reason logged, when activation must not go on.
  bool temperatures_allow_activation();

  // #160: the servo gains are checked and set before the servos get torque. A gain that can't
  // be read or doesn't stick means the arm would run on unknown tuning: not activated.
  bool servo_gains_allow_activation();

  /// #160: parses servo_gains_file into servo_gains_. True when the file is empty (check off) or
  /// accepted; false, with the reason logged, when it is refused.
  bool load_servo_gains();

  /// read()'s temperature check. ERROR, with one log line, when the serial thread has cut the
  /// arm for an overheat (after latching FaultCode::OVERHEAT), or when the component is active
  /// and the temperatures went stale.
  hardware_interface::return_type check_temperatures();
  /// read()'s unfollowed-command check (#103), while active and without a fault: compares the
  /// pose with the backend's last target and latches FaultCode::TRACKING_ERROR, with one log
  /// line (joint, error, limits), once a joint has been off for too long.
  void check_tracking();
  /// read()'s report of the sends that got no sync-write (#150), while active: one warning line
  /// with how many since the last one, at most every EchoTimeoutReport::DEFAULT_PERIOD, so turns
  /// that got slow do not go unseen.
  void report_echo_timeouts();
  /// on_init's part of the dead-man check (#136): one log line with the mode, and when it is on,
  /// the subscription to the supervisor's heartbeat. False, with the reason logged, when the
  /// check is on but the component has no ROS node to subscribe with.
  bool start_supervisor_check();
  /// The graph timer of the dead-man check (#209): reads the publishers of
  /// SUPERVISOR_HEARTBEAT_TOPIC and keeps whether the heartbeats count. Logs, at most once a
  /// second, while another node publishes there. On the executor, never in read().
  void check_supervisor_senders();
  /// on_activate's part: waits up to supervisor_timeout_ms for a heartbeat. True at once when
  /// the check is off.
  bool supervisor_allows_activation();
  /// True when the check is on and no heartbeat came for longer than supervisor_timeout_ms.
  /// One atomic load and one clock read: safe from read().
  [[nodiscard]] bool supervisor_silent() const;
  /// read()'s report of the load reliefs (#183), while active: one line each, INFO for a relief,
  /// WARN for a refusal outside the URDF limits.
  void report_load_reliefs();
  /// read()'s report of the get_angles replies the backend refused (#206), in every state: one
  /// warning line with the total, at most once a second.
  void report_refused_replies();
  /// True while the component is ACTIVE: the only state in which targets go out and faults count.
  [[nodiscard]] bool is_active() const;

  /// The interfaces of one joint, looked up once so read() and write() build no string: two
  /// states the plugin fills, one command the controller fills and the plugin sends.
  struct JointHandles
  {
    hardware_interface::CommandInterface::SharedPtr command;
    hardware_interface::StateInterface::SharedPtr position;
    hardware_interface::StateInterface::SharedPtr velocity;
  };

  /// Asks the arm where the joints are, estimates the velocity from the change since the last
  /// call `dt` seconds ago, and stores both in the state interfaces, with the age of that pose
  /// (#120). No allocation, no blocking.
  void update_states(double dt);

  /// Writes `age` to driver/pose_age_s in seconds, NaN for nullopt, when the URDF declares it.
  void set_pose_age(std::optional<std::chrono::steady_clock::duration> age);

  HardwareConfig config_{};
  std::unique_ptr<ArmBackend> arm_;
  VelocityEstimator velocity_estimator_;
  TrackingCheck tracking_;
  std::array<JointHandles, NUM_JOINTS> handles_{};
  /// "driver/fault_code", looked up once like the joint handles.
  hardware_interface::StateInterface::SharedPtr fault_handle_;
  /// "driver/pose_age_s" (#120), or null when the URDF does not declare it.
  hardware_interface::StateInterface::SharedPtr pose_age_handle_;
  /// The latched fault. read() runs on the control loop and the lifecycle callbacks may run on
  /// another thread: an atomic keeps both sides safe without a lock.
  std::atomic<FaultCode> fault_{FaultCode::NONE};
  /// The sum of the periods read() got, in ns: the clock of FakeArm (#122).
  std::atomic<std::int64_t> control_time_ns_{0};

  /// #150: when read() warns about sends without a sync-write. Reset with every new backend,
  /// whose count starts at zero.
  EchoTimeoutReport echo_report_;
  /// The number of the last load relief logged. Reset with every new backend, which counts from 1.
  std::uint64_t reported_reliefs_{0};
  std::uint64_t reported_refusals_{0};

  /// Position limits of J1..J6 from the URDF, read once in on_init. write() checks every
  /// command against them before it reaches the arm.
  PositionLimits limits_{};

  bool has_gripper_{false};
  double gripper_closed_{0.0};
  double gripper_open_{0.0};
  JointHandles gripper_handles_{};
  double gripper_previous_{0.0};
  bool gripper_previous_valid_{false};
  /// The gripper value measured at the last activate, -1 once a command more than
  /// GRIPPER_HOLD_BAND off it went out (or without a gripper). Until then write() sends the
  /// gripper nothing: sending the measured value would end the grip (see the README, Gripper).
  /// Atomic: on_activate and write() may run on different threads.
  std::atomic<int> gripper_hold_{-1};

  /// The time of the supervisor's last heartbeat (#136), the same lock-free watchdog as the
  /// link's: the subscription callback writes it on an executor thread, read() reads it on the
  /// control loop. Empty while the check is off.
  std::optional<LinkWatchdog> supervisor_watchdog_;
  /// Who publishes on SUPERVISOR_HEARTBEAT_TOPIC (#209, ADR 0009). The callback feeds the
  /// watchdog only while it is EXPECTED_ONLY. Written by the graph timer, read by the
  /// subscription: atomic, whatever executor the controller manager runs.
  std::atomic<Senders> supervisor_senders_{Senders::NONE};
  /// The last value check_supervisor_senders() saw, for its log: the timer's thread only.
  Senders reported_senders_{Senders::NONE};
  /// Created once in on_init and kept until the plugin is destroyed: a subscription made again
  /// at each configure would have to be discovered again before on_activate. Declared after the
  /// watchdog, so it goes first and its callback never sees the watchdog gone.
  rclcpp::Subscription<positronic_interfaces::msg::Heartbeat>::SharedPtr heartbeat_subscription_;
  /// Runs check_supervisor_senders(). After the members it uses, so it goes first.
  rclcpp::TimerBase::SharedPtr supervisor_senders_timer_;

  // #121, last so they go first: their callbacks read the members above. Both run on the
  // node's default callback group, never at the same time, so diagnosed_ needs no atomic.
  /// The fault diagnose() last published.
  FaultCode diagnosed_{FaultCode::NONE};
  /// The last temperature reading, copied by read() for diagnose(): the backend's buffer is read
  /// from the control loop only. One copy under one lock, so the temperatures and their number
  /// always go out together (#243). read() only tries the lock and copies on the next cycle when
  /// diagnose() holds it.
  std::mutex temperatures_mutex_;
  std::optional<TemperatureReading> temperatures_;
  /// Null without a node: a resource manager loaded without an executor (most tests).
  std::unique_ptr<diagnostic_updater::Updater> diagnostics_;
  /// Publishes a new fault at once instead of at the next once-a-second status.
  rclcpp::TimerBase::SharedPtr fault_watch_;
  // Table with the new PID values
  ServoGainsTable servo_gains_{};
};

}  // namespace positronic_hardware

#endif  // POSITRONIC_HARDWARE__POSITRONIC_HARDWARE_HPP_
