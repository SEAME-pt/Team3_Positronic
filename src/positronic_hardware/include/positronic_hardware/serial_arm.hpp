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

#ifndef POSITRONIC_HARDWARE__SERIAL_ARM_HPP_
#define POSITRONIC_HARDWARE__SERIAL_ARM_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "positronic_hardware/arm_backend.hpp"
#include "positronic_hardware/joint_limit_check.hpp"
#include "positronic_hardware/link_watchdog.hpp"
#include "positronic_hardware/load_relief.hpp"
#include "positronic_hardware/requests.hpp"
#include "positronic_hardware/serial_transport.hpp"
#include "positronic_hardware/servo_temperature.hpp"
#include "positronic_protocol/types.hpp"
#include "realtime_tools/realtime_buffer.hpp"

namespace positronic_hardware
{

class ReplyAssembler;

/// #186: the SCHED_FIFO priority the plugin asks for the serial thread (serial_priority), 0 to
/// 49; 0 asks nothing. Under the controller_manager's update loop (50), so the port thread never
/// runs ahead of the loop it serves. See the README, Thread priority.
inline constexpr int SERIAL_THREAD_PRIORITY{45};
inline constexpr int MAX_SERIAL_THREAD_PRIORITY{49};

/// The timings and the shape of a serial-thread turn that sends a command. The defaults are the
/// measured values; the plugin lets the URDF override three of them (moving_period_ms,
/// echo_timeout_ms, pose_from_poll) so a sweep on the arm needs no rebuild. A namespace-level
/// struct so it can be a default argument.
struct SerialTiming
{
  /// The pose from the Atom's own poll of the servos (#170). After a send_angles the Atom reads
  /// the six servos before it sync-writes them the target; those status frames, with a checksum,
  /// are the pose, published the moment the sync-write closes, and the turn asks no get_angles.
  /// The controller's write() wakes the thread, so the send follows the write and the stream
  /// keeps the controller's cadence (docs/03_verification/write_sweep). At rest a write sends the
  /// unchanged target again, unless the gripper is due, or its last send got no sync-write less
  /// than REPEAT_RETRY ago.
  /// get_angles stays as the fallback: a frame missing or corrupt (a hot servo), a late
  /// sync-write, or a controller that stopped writing. False gives the #150 turn back:
  /// get_angles every turn, the period from the thread's own clock.
  bool pose_from_poll{true};

  /// One turn while the arm moves: a get_angles (with pose_from_poll, only when the poll gave no
  /// pose), a send_angles and the wait for the Atom's sync-write (#150). In the 10 minutes at
  /// 33 ms of 19 Nov 2026 the reply came 7.8 ms after the request (p99 9.4) and the sync-write
  /// ended 19.2 ms after the send (p99 28.0), so a turn takes about 27 ms and 33 ms is one
  /// control period at 30 Hz: 17216 sends, 0 stalls.
  /// A slow turn overruns and the next one starts at once. A shorter period gains nothing at
  /// 30 Hz: the controller has no new target for every turn.
  std::chrono::milliseconds moving_period{33};

  /// The fixed wait after the gripper's set_gripper_value (#174), a frame whose end the thread
  /// does not read. Measured on the arm as the old wait after a send_angles: 30 ms gave 0 stalls
  /// in 4464 requests, 25 ms gave 43, 20 ms gave 110 and once froze the arm for 20 s. Not a
  /// parameter since #150.
  std::chrono::milliseconds send_settle{30};

  /// The wait after a set_servo_data ack before the read-back (#160). The Atom unlocks the
  /// EPROM (register 55), writes the value and locks it again on the servo bus, then acks on
  /// the serial link (recorded 5 Dec 2026, a write of the value already held). Without this
  /// wait, on 7 Dec 2026 a write was lost after its ack and J1's lock left at 0; with 50 ms,
  /// servo_params.py's PAUSE_S, 28 writes from factory values all held (7 Dec, 18:01).
  std::chrono::milliseconds servo_write_settle{50};

  /// The longest the thread waits after a send_angles for the Atom's sync-write to the servos,
  /// which ends the wait (#150): 20 ms after the send at p50, 27 ms at p99 in the tap of 13 Nov
  /// 2026, 19.2 and 28.0 ms in the 10 minutes of 19 Nov. It may be longer than moving_period,
  /// as it only counts when the Atom is late: on 19 Nov two sync-writes came 32.7 and 54 ms
  /// after their send, past the old 30 ms, and the get_angles sent at 30 ms was lost both
  /// times. The 54 ms is an outlier, the only sync-write above 50 ms in normal operation that
  /// day, but the bound must cover it. With 60, 10 minutes lost no reply. The URDF sets it as
  /// echo_timeout_ms, 20 to 80: at 60 two lost replies after it come to ~196 ms at worst with
  /// their LATE_REPLY_DRAIN, under the 200 ms link timeout; at 80 they trip it (~216 ms).
  std::chrono::milliseconds echo_timeout{60};
};

/// How the serial thread watches the servo temperatures. The plugin sets the limit from the URDF
/// (servo_temp_limit_c); the times are fixed, and only the tests shorten them.
struct TemperatureGuard
{
  /// A servo at or above this in every reading for hot_for cuts the arm. degC.
  int limit_c{SERVO_TEMP_LIMIT_C};

  /// How long the readings must stay at or above limit_c before the cut (HOT_FOR).
  std::chrono::milliseconds hot_for{HOT_FOR};

  /// How often the thread takes the temperatures. While sends go out they come with every send,
  /// in the servo status frames of the Atom's poll (#170), and nothing is asked. When no send
  /// goes out (inactive or halted, a controller that stopped writing, pose_from_poll false) the
  /// thread asks get_servo_temps this often, on a turn that sends no target. A temperature
  /// climbs over minutes; once a second costs ~1 % of the line.
  std::chrono::milliseconds period{1000};

  /// A reading older than this is asked for even on a turn that has a target: the request takes
  /// the place of the send, which goes out next turn. So a motion, or a controller that keeps
  /// writing, with a broken poll cannot hide a hot servo; it is then read every max_age.
  std::chrono::milliseconds max_age{3000};

  /// No plausible reading for this long and temperature_stale() turns true: the guard is blind.
  std::chrono::milliseconds stale_timeout{10000};
};

/// The real arm behind the ArmBackend interface (#22).
///
/// A dedicated thread owns the serial port: it reads the arm's angles (the Atom's poll after a
/// send with pose_from_poll, else get_angles) and keeps the newest pose in a lock-free buffer.
/// read_angles(), called from the control loop, only copies that buffer out, so the loop never
/// blocks on the port. This is the "serial I/O in a dedicated thread owning the port, latest
/// sample through a RealtimeBuffer, no blocking call in the control loop" that #22 asks for, with
/// the actual device work of #23.
class SerialArm : public ArmBackend
{
public:
  using Clock = LinkWatchdog::Clock;
  using Timing = SerialTiming;

  /// One turn of the thread while the arm stands still: a get_angles and nothing else. The link
  /// is 1 Mbaud and a reply is ~17 bytes plus servo-bus noise; 100 Hz keeps the pose fresh
  /// without flooding the bus (#20: 10 minutes of reads at this rate, no stall).
  static constexpr std::chrono::milliseconds POLL_PERIOD{10};

  /// A joint whose status frame is missing, corrupt or impossible in one poll keeps its last
  /// good position from an earlier poll while that one is younger than this (#170): three polls
  /// at 30 Hz. Older, the poll is incomplete and the next turn asks get_angles. The stock Atom
  /// does the same with its own poll (1123 bad J4 frames, every get_angles reply sane, 20 Nov).
  static constexpr std::chrono::milliseconds POLL_BRIDGE_AGE{100};

  /// A joint cannot move more than this between two polls, 33 ms apart (30 deg: the servos'
  /// top speed gives 12 at most, a fast trajectory 3). A frame that says it did is corrupt with
  /// a checksum that passed by chance, one in 256 of the corrupt frames: a hot J4 gave 2369 of
  /// them in 2 min and four poses at 180 deg reached /joint_states before this check (20 Nov
  /// 2026).
  static constexpr double MAX_POLL_JUMP_RAD{0.52};

  /// #206: a get_angles reply is published only with every joint inside its URDF limit widened
  /// by this. Measured on the arm (10 Dec 2026): at the URDF limit J1 read 2.9299 and -2.9283
  /// (limit 2.9321), J6 3.1231 and -3.1353 (limit 3.14159), none past it; J4 sagged ~0.008 rad
  /// a move. 0.05 rad (2.9 deg) is ten times the largest of these and ten times below
  /// MAX_POLL_JUMP_RAD, so a corrupt angle past a joint's travel is still refused.
  static constexpr double POSE_LIMIT_MARGIN_RAD{0.05};

  /// #206: a get_angles reply more than MAX_POLL_JUMP_RAD from the last pose is refused, unless
  /// this many replies in a row agree with each other (each within MAX_POLL_JUMP_RAD of the one
  /// before): then the last of them is the new pose. A corrupt reply does not repeat; a real
  /// move the thread missed (the arm moved by hand while the driver was off) does. Three at
  /// ~10 ms a turn keep a real move under ~40 ms late, far inside the 200 ms link timeout.
  static constexpr std::size_t AGREEING_REPLIES{3};

  /// A status frame whose voltage is outside this, in 0.1 V, is not a servo's (same purpose as
  /// MAX_POLL_JUMP_RAD). The arm's servos report 6.6 to 12.4 V (20 and 21 Nov 2026).
  static constexpr std::uint8_t MIN_SERVO_VOLTAGE{40};
  static constexpr std::uint8_t MAX_SERVO_VOLTAGE{130};

  /// Default speed byte of every send_angles (#32: 30 on hardware), a speed cap of 45 deg/s
  /// (#133). The URDF sets another with send_speed.
  static constexpr std::uint8_t DEFAULT_SEND_SPEED{30};

  /// How long a turn waits for the get_angles reply. A reply takes ~8 ms and arrives in a dozen
  /// small chunks behind servo-bus chatter, so the turn reads until the frame completes, not a
  /// fixed number of chunks. Nothing else goes on the wire before that: a send_angles that
  /// follows a get_angles request before its reply is dropped by the arm.
  static constexpr std::chrono::milliseconds REPLY_TIMEOUT{50};

  /// How long the thread sleeps after a read that returned no bytes, before it reads again.
  /// The port returns at once (VTIME = 0), so without it the thread would spin while it waits
  /// for a reply. 2 ms adds at most 2 ms to a reply that takes ~8 ms, at a few hundred cheap
  /// reads per second on the Jetson.
  static constexpr std::chrono::milliseconds EMPTY_READ_BACKOFF{2};

  // REQUEST_TIMEOUT (300 ms, from the contract) covers the worst case: a turn already running
  // with a late arm (~50 ms for get_angles, ~70 ms when its temperature request goes unanswered
  // too), its send and the wait for the sync-write (~20 ms, up to echo_timeout, 60 ms, when the
  // Atom is late, #150), then the ack (up to 80 ms), so an accepted request is acknowledged
  // within ~170 ms, ~210 ms with a late sync-write, 8 ms more after an unanswered request
  // (LATE_REPLY_DRAIN). One lost frame still fits a retry while the
  // sync-write comes in time; with a late one as well, the retry can pass the 300 ms. No
  // temperature request is written while a stop or power_on is pending. ACK_TIMEOUT itself
  // lives in requests.hpp.

  // After a send that got no sync-write, an unchanged target goes out again after this long,
  // not on every write: a target the Atom refuses costs one echo_timeout a second, and a send
  // the Atom dropped stops the repeat at rest for a second instead of until the target changes.
  static constexpr std::chrono::milliseconds REPEAT_RETRY{1000};

  // After a request whose answer did not come in its window, the line is read and dropped for
  // this long before the next request: the answer may still come. The Atom answered 1.4 and
  // 2.4 ms past the 50 ms windows on 24 Nov 2026, and the late answer was taken as the answer to
  // the next request, which then went out while the Atom was still busy and was dropped; a stop
  // was once acked 86 ms after it, 6 ms past ACK_TIMEOUT (16 Nov). The drain starts at the end
  // of the window, so 8 ms covers both, and two lost replies stay inside the 200 ms link timeout
  // (~196 ms at worst, ~184 with a typical reply).
  static constexpr std::chrono::milliseconds LATE_REPLY_DRAIN{8};

  static constexpr std::uint8_t GRIPPER_SPEED{20};
  static constexpr std::chrono::milliseconds GRIPPER_READ_PERIOD{100};
  static constexpr std::chrono::milliseconds GRIPPER_REPLY_TIMEOUT{50};

  /// #188: servo 7's steps to the get_gripper_value scale, as the Atom does it: (steps - zero)
  /// / 6.18, cut to a whole number (not rounded). 6.18 is the Atom's own figure, printed in its
  /// text line before every 0x65 reply. The zero is this gripper's calibration: 2 Dec 2026, 24
  /// pairs of a 0x65 reply and the servo 7 frame before it all fit 1430 (1429.92 to 1430.78),
  /// and so do the five of 23 Nov. A recalibrated or another gripper moves it (hardware README).
  static constexpr double GRIPPER_ZERO_STEPS{1430.0};
  static constexpr double GRIPPER_STEPS_PER_VALUE{6.18};

  /// Servo 7's position in steps as the 0x65 reply would give it, kept in 0..GRIPPER_OPEN_VALUE.
  [[nodiscard]] static std::uint8_t gripper_value_from_steps(std::uint16_t steps) noexcept;

  /// Opens `port` at `baud_rate` with a real POSIX serial port and starts polling.
  /// Throws std::runtime_error if the port cannot be opened (the plugin's on_configure catches it).
  /// `relief` decides on the frames of each poll which still joint is sent its own position
  /// (#183); off unless given.
  /// The same `relief` carries the URDF joint limits: a get_angles reply outside them by more
  /// than POSE_LIMIT_MARGIN_RAD is refused (#206). With limits that are not valid
  /// (limits_valid(), the default's all zero) only the jump check applies.
  SerialArm(
    const std::string & port, int baud_rate, Timing timing = {}, TemperatureGuard guard = {},
    bool has_gripper = false,
    LoadReliefCheck relief = LoadReliefCheck{LoadReliefLimits{false}, PositionLimits{}},
    std::uint8_t send_speed = DEFAULT_SEND_SPEED);

  /// Takes an already-built transport. Used by the tests with a fake that replays recorded bytes.
  explicit SerialArm(
    std::unique_ptr<SerialTransport> transport, Timing timing = {}, TemperatureGuard guard = {},
    bool has_gripper = false,
    LoadReliefCheck relief = LoadReliefCheck{LoadReliefLimits{false}, PositionLimits{}},
    std::uint8_t send_speed = DEFAULT_SEND_SPEED);

  ~SerialArm() override;

  SerialArm(const SerialArm &) = delete;
  SerialArm & operator=(const SerialArm &) = delete;
  SerialArm(SerialArm &&) = delete;
  SerialArm & operator=(SerialArm &&) = delete;

  /// The newest pose the thread has decoded, in radians. Non-blocking; safe from the control
  /// loop. Before the first reply arrives it returns START_POSE, never NaN.
  [[nodiscard]] JointPositions read_angles() const override;

  /// read_angles() and its age (#120): the time since the thread decoded the reply that carried
  /// that pose, the get_angles reply or the end of the sync-write that closed a poll (#170).
  /// One read of the buffer, so the pose and its time always come from the same reply. The age
  /// is nullopt before the first reply. Non-blocking; safe from the control loop.
  [[nodiscard]] PoseSample read_pose() const override;

  /// The target pose the thread sends next, in radians. Safe from the control loop: it only
  /// stores the newest command, the poll thread sends it over the port on its next turn. It can
  /// wait 0.5 ms, once in a long while, when it meets the poll thread swapping the buffer. With
  /// pose_from_poll it also wakes the thread (#170): one store under wake_mutex_, then a notify.
  void write_angles(const JointPositions & angles) override;

  /// True once the thread has decoded a first reply from the arm.
  [[nodiscard]] bool has_sample() const override;

  /// Holds every target, then has the thread send a stop at its next turn and waits for the
  /// arm's ack, up to REQUEST_TIMEOUT. The thread resends the stop every turn until the ack
  /// comes: false means no ack within the deadline, and the stop still pending (#103).
  [[nodiscard]] bool halt() override;

  /// halt() without the wait: holds every target and leaves the stop for the start of the
  /// thread's next turn, and wakes the thread (#170). Two atomic stores and the short lock of
  /// write_angles(), safe from the control loop.
  void request_halt() override;

  /// True when the poll thread has decoded no valid reply for longer than
  /// LinkWatchdog::DEFAULT_TIMEOUT. One atomic load, safe from the control loop.
  [[nodiscard]] bool link_timed_out() const override;

  /// Drops the target held since halt(), then has the thread send a power_on at its next turn
  /// and waits for the arm's ack, up to REQUEST_TIMEOUT. The hold ends in the turn the ack
  /// comes, so no target goes out before the power on is confirmed. Without the ack the hold
  /// stays. False also when a request_halt() landed during the wait: the hold is back on, the
  /// power_on is dropped, and the arm must not be treated as live (#103). After an overheat
  /// cut it returns false at once and sends nothing: the servos stay off.
  [[nodiscard]] bool power_on() override;

  void write_gripper(std::uint8_t value) override;
  [[nodiscard]] std::optional<std::uint8_t> read_gripper() const override;
  [[nodiscard]] std::optional<std::uint8_t> gripper_reply_out_of_range() const override;

  /// The newest plausible temperatures, from the poll's status frames or from get_servo_temps,
  /// with their number, which goes up by one with each plausible reading; nullopt before the
  /// first one.
  [[nodiscard]] std::optional<TemperatureReading> read_temperature_reading() const override;

  /// Set by the thread when it cut the arm: stop, then power off, sent by the thread itself in
  /// the turn that completed the trip. The power off goes out again every guard period after
  /// that, in case the arm dropped it or was powered on again without this port.
  [[nodiscard]] std::optional<Overheat> overheat() const override;

  /// True when no plausible temperature has arrived for TemperatureGuard::stale_timeout.
  [[nodiscard]] bool temperature_stale() const override;
  [[nodiscard]] std::optional<JointPositions> last_target() const override;

  /// The sends whose sync-write did not come within SerialTiming::echo_timeout (#150).
  [[nodiscard]] std::uint64_t echo_timeouts() const override;

  /// #206: the get_angles replies refused by the range or the jump check since the start.
  [[nodiscard]] std::uint64_t refused_replies() const override;

  [[nodiscard]] std::optional<ReliefEvent> last_load_relief() const override;
  /// #133: the set_fresh_mode frames sent before a power_on, and how many the arm acknowledged.
  [[nodiscard]] FreshModeCount fresh_mode_count() const override;
  /// #186: asks SCHED_FIFO at `priority` for the serial thread and returns what the kernel gave.
  /// It can be asked again; the thread runs on either way.
  [[nodiscard]] ThreadScheduling request_priority(int priority) override;

  /// #160: apply the new PID values to the servos
  [[nodiscard]] ServoGainsResult apply_servo_gains(const ServoGainsTable & table) override;

private:
  static constexpr JointPositions START_POSE{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  /// The newest pose and when the thread decoded the reply that carried it (#120). One box of
  /// the RealtimeBuffer, so read_pose() never pairs a pose with the time of another one.
  struct StampedPose
  {
    JointPositions angles{START_POSE};
    // No {}: a time_point's own constructor already makes it zero, and clang-tidy flags the
    // braces as redundant (readability-redundant-member-init).
    Clock::time_point arrived;
  };

  /// Publishes `pose`, decoded from a reply that arrived at `arrived`: the buffer (and so
  /// has_sample()), the reference of the jump check and the link watchdog. Serial thread only.
  void publish_pose(const JointPositions & pose, Clock::time_point arrived);

  /// What halt() and power_on() leave for the thread to send at the start of its next turn.
  enum class Pending : std::uint8_t
  {
    NONE,
    HALT,
    POWER_ON,
    SERVO_GAINS
  };
  /// Sends the pending request, if any, at the start of a turn, waits for its ack, and applies
  /// what it means for the thread: a stop clears the last target, a power on ends the hold. No ack
  /// leaves the request pending for the next turn.
  void send_pending_request();

  /// What a Scanner found in the bytes read so far: `found` ends the read, `consumed` is how
  /// many bytes from the front are noise the scanner has ruled out and the loop may drop.
  struct ScanResult
  {
    bool found{false};
    std::size_t consumed{0};
  };
  using Scanner = std::function<ScanResult(positronic_protocol::ByteView)>;

  /// Reads the port into a local buffer until `scan` reports found or `deadline` passes, with
  /// EMPTY_READ_BACKOFF between empty reads. Serial thread only. Serves the ack today, and any
  /// other frame to wait for later (the Atom's sync-write after a send_angles). True when found.
  bool read_until(Clock::time_point deadline, const Scanner & scan);

  /// After a send_angles: reads until the Atom's sync-write to the servos has passed, the last
  /// frame it sends while it ignores the port (#150), or until echo_timeout when it never comes.
  /// With pose_from_poll, the servo status frames read on the way are decoded and, when all six
  /// joints came with a good checksum, published as the pose at once (#170); input_free_ then
  /// tells the next turn to skip its get_angles. Records in last_send_answered_ whether the
  /// sync-write came. Serial thread only.
  void wait_for_sync_write();

  /// The servo status frames in read_buffer_: when all six joints are there, publishes them as
  /// the pose and returns true. The gripper's frame (id 7) is skipped. A frame that fails
  /// frame_plausible() or jumps more than MAX_POLL_JUMP_RAD from the last pose counts as
  /// missing; a missing joint keeps its last good position for POLL_BRIDGE_AGE. A poll with no
  /// frame bridged is also a temperature reading for the guard. Serial thread only.
  [[nodiscard]] bool publish_poll_frames();
  /// True when a decoded status frame can be a servo's: voltage and temperature in range. A
  /// corrupt frame that passed the 8-bit checksum rarely passes this too.
  [[nodiscard]] static bool frame_plausible(const positronic_protocol::ServoStatus & status);
  /// True when `position` (steps) for `joint` is further than MAX_POLL_JUMP_RAD from the last
  /// pose the thread published, when there is one. Serial thread only.
  [[nodiscard]] bool jumped(std::uint16_t position, std::size_t joint) const;
  /// One reading for the guard, from the poll or from a reply, taken at `at`: published when
  /// plausible, and fed to the detector, whose trip cuts the arm. Serial thread only.
  void take_temperatures(const ServoTemperatures & temperatures, Clock::time_point at);

  /// The controller's newest command as it goes on the wire: each relieved joint at its own
  /// position (#183), so last_sent() is the wire. Clears every relief while the arm is held.
  /// Serial thread only.
  [[nodiscard]] std::optional<JointPositions> command_to_send();

  /// One get_angles: the request, then its reply within REPLY_TIMEOUT, published as the pose
  /// when reply_acceptable() takes it. False when the port refused the request, the reply did
  /// not come or was refused: a refused reply is no reply (#206), the next turn asks again and
  /// the link watchdog keeps counting. Serial thread only.
  bool ask_angles(ReplyAssembler & assembler);

  /// #206: whether a decoded get_angles reply may be published. Inside pose_range_ widened by
  /// POSE_LIMIT_MARGIN_RAD first, every time; then, once there is a last pose, within
  /// MAX_POLL_JUMP_RAD of it, or the AGREEING_REPLIES-th in a row of replies that agree with each
  /// other. Counts every refusal. Serial thread only.
  [[nodiscard]] bool reply_acceptable(const JointPositions & pose);

  /// How long the turn that just ran lasts in all: POLL_PERIOD without a send, moving_period
  /// after one, two periods when the poll gave the pose and the controller's write is what ends
  /// the wait (#170). Serial thread only.
  [[nodiscard]] std::chrono::milliseconds turn_period(bool sent) const;

  /// The end of a turn. With pose_from_poll: sleeps until `deadline`, until write_angles()
  /// stores a command, or until a new stop or power on is requested, whichever comes first.
  /// Without it: sleeps until `deadline`. Serial thread only.
  void wait_for_turn_end(Clock::time_point deadline);
  /// Ends the thread's wait in wait_for_turn_end() at once: sets `flag` (command_ready_ for a
  /// write, request_ready_ for a stop or power on) under wake_mutex_, so the wake cannot be lost.
  void wake_thread(bool & flag);

  /// Before every request: drops what is waiting on the line, and after a request that went
  /// unanswered also what comes for LATE_REPLY_DRAIN, so no stale answer is taken for the next
  /// request's. Serial thread only.
  void clear_line();

  /// Writes `request` and waits for what it expects (requests.hpp): nothing, the ack of its
  /// command with status 1, or a reply that `reply` recognises, with the request's timeout from
  /// now. Bytes that are not it (servo-bus echo, a late pose) are dropped. Serial thread only.
  /// False when the port refused the frame or the deadline passed: the caller decides whether
  /// the request goes out again.
  bool perform(const Request & request, const Scanner & reply = Scanner{});

  void poll_loop();

  /// The send_angles frame for `target` at send_speed_, or nullopt when an angle is NaN or out
  /// of range.
  [[nodiscard]] std::optional<positronic_protocol::Frame> encode_command(
    const JointPositions & target) const;

  bool request_and_wait(Pending request, std::chrono::milliseconds timeout = REQUEST_TIMEOUT);

  /// True once the thread has cut the arm for an overheat.
  [[nodiscard]] bool overheated() const;

  /// Performs a get_servo_temps request, REQUEST_REPLY_TIMEOUT for the reply. Only when the arm's
  /// input is free: after the get_angles reply of a turn, with nothing else on the wire.
  std::optional<ServoTemperatures> ask_temperatures();

  /// The guard's part of a turn whose get_angles was answered: asks for the temperatures when
  /// they are due and allowed (see poll_loop), publishes a plausible reading, and cuts the arm
  /// when the detector trips. `new_target` says whether this turn has one to send. True when
  /// it asked: the turn sends nothing, the target goes out next turn.
  bool watch_temperatures(bool new_target);

  bool serve_after_reply(bool new_target);
  /// True when the gripper has a new value to send or its read is due (#170): at rest that
  /// gripper takes the turn of the controller's repeated, unchanged command.
  bool gripper_due();
  /// The gripper value to send now: the newest command when it differs from the last one sent,
  /// never while halted.
  std::optional<std::uint8_t> gripper_value_to_send();
  void gripper_turn();
  std::optional<std::uint8_t> ask_gripper();

  /// After a cut, sends the power off again once a period, at the start of a turn.
  void repeat_power_off(Clock::time_point turn_start);

  /// The cut: holds every target, sends a stop and, after its ack, a power off. Then records
  /// `trip`, so the plugin sees it with the arm already cut. True when the power off was
  /// acknowledged; otherwise it goes out again next turn.
  bool cut_power(const Overheat & trip);

  std::unique_ptr<SerialTransport> transport_;
  const Timing timing_;
  const TemperatureGuard guard_;
  // The speed byte of every send_angles (#133), fixed for the life of the backend.
  const std::uint8_t send_speed_;
  // Time since the last valid reply (#35). The poll thread feeds it; the plugin asks it.
  LinkWatchdog watchdog_;
  // readFromRT() is non-const but read_angles() is logically const (it observes state), so the
  // buffer is mutable. writeFromNonRT() runs on the poll thread, readFromRT() on the control loop.
  // nullopt until the first pose. has_sample() reads this same box: a separate flag could say
  // "a pose" while a readFromRT() still gave START_POSE, which on_activate takes as a command.
  // The pose carries the time of its reply (#120).
  mutable realtime_tools::RealtimeBuffer<std::optional<StampedPose>> latest_{std::nullopt};
  // The newest command from write_angles(). The control loop writes it, the poll thread reads it.
  // nullopt until the first command: a readFromRT() that meets a write in progress keeps its old
  // box, and before the first swap that box must hold "no target", never a pose.
  realtime_tools::RealtimeBuffer<std::optional<JointPositions>> command_{std::nullopt};
  // The last target the thread put on the wire, for the plugin's unfollowed-command check
  // (#103). The thread writes it where it sends and clears it with an acknowledged stop or a
  // cut; the control loop reads it. Same rule as latest_.
  mutable realtime_tools::RealtimeBuffer<std::optional<JointPositions>> last_target_{std::nullopt};
  /// The thread's own view of last_target_: the one memory of what went out, so an unchanged
  /// command is not sent again and the plugin's check compares with the same value.
  std::optional<JointPositions> last_sent() const;
  std::atomic<bool> stop_{false};
  // Serial thread only: a request went unanswered in its window, its answer may still come.
  bool late_reply_possible_{false};
  // The frame the thread sends at the start of its next turn, before the get_angles. halt() and
  // power_on() set it from a lifecycle transition; the thread puts it back to NONE once the
  // frame is on the wire, and that is what the callers wait for.
  std::atomic<Pending> request_{Pending::NONE};
  /// #160: the gains apply_servo_gains() was given. Written before request_ is set to
  /// SERVO_GAINS, read only by the serial thread while it runs the check.
  ServoGainsTable servo_gains_table_{};
  /// #160: what the check found. Written by the serial thread before it clears request_, read by
  /// apply_servo_gains() only after the wait succeeded. On a timeout it isn't read.
  ServoGainsResult servo_gains_result_{};
  /// #160: true while the serial thread runs check_servo_gains(). A check withdrawn on timeout
  /// may still finish its register; apply_servo_gains() refuses (TIMEOUT) until it is done, so a
  /// new table is never written while the thread reads the old one.
  std::atomic<bool> servo_gains_running_{false};
  // True from halt() until the thread has written the power on: it sends no target meanwhile,
  // so a command stored before the stop, or one that arrives while inactive, cannot go out after
  // it. halt() sets it before request_, so the turn that sends the stop already sees the hold;
  // the thread clears it in the turn that sends the power on, so no target gets ahead of that.
  std::atomic<bool> halted_{false};
  // The newest plausible temperatures. Written by the poll thread with every whole poll, or once
  // a period at rest, read by the plugin (on_activate). nullopt until the first plausible reading.
  // The number goes in the same value, so it never travels with another reading (#243).
  mutable realtime_tools::RealtimeBuffer<std::optional<TemperatureReading>> temperatures_{
    std::nullopt};
  // The number of the last plausible reading. Serial thread only.
  std::uint64_t temperature_readings_{0};
  // Time since the last plausible temperature, the way watchdog_ counts the last pose.
  LinkWatchdog temperature_watchdog_;
  // The overheat cut: -1 until the thread cuts the arm, then the joint (0 = J1). The reading is
  // stored first, so whoever sees the joint also finds its value.
  std::atomic<int> overheat_joint_{-1};
  std::atomic<int> overheat_celsius_{0};
  // Sends whose sync-write did not come within echo_timeout (#150). Written by the poll thread.
  std::atomic<std::uint64_t> echo_timeouts_{0};
  // The load relief (#183). Poll thread only.
  LoadReliefCheck relief_;
  // #206: the URDF limits a get_angles reply is checked against, the relief's when they are
  // valid; nullopt checks none.
  const std::optional<PositionLimits> pose_range_;
  // Its last relief, for the plugin's log. Same rule as latest_.
  mutable realtime_tools::RealtimeBuffer<std::optional<ReliefEvent>> last_relief_{std::nullopt};
  // #133: set_fresh_mode frames sent and acknowledged. Written by the poll thread.
  std::atomic<std::uint64_t> fresh_mode_sent_{0};
  std::atomic<std::uint64_t> fresh_mode_acked_{0};
  // #133: fresh mode already sent for the power_on request in flight. Poll thread only.
  bool fresh_mode_done_{false};
  // The guard's bookkeeping, used by the poll thread only.
  OverheatDetector detector_;
  // When the guard last took a reading, from the poll or by asking: what period and max_age
  // count from.
  Clock::time_point last_temperatures_;
  Clock::time_point next_power_off_;
  // What read_until() has read and not yet ruled out. Reserved once, so the thread does not
  // allocate in a turn.
  std::vector<std::uint8_t> read_buffer_;
  const bool has_gripper_;
  realtime_tools::RealtimeBuffer<std::optional<std::uint8_t>> gripper_command_{std::nullopt};
  mutable realtime_tools::RealtimeBuffer<std::optional<std::uint8_t>> gripper_latest_{std::nullopt};
  std::optional<std::uint8_t> gripper_last_sent_;
  // The last get_gripper_value reply above GRIPPER_OPEN_VALUE, -1 after a reading. Written by
  // the serial thread, read by the plugin.
  std::atomic<int> gripper_out_of_range_{-1};
  Clock::time_point last_gripper_read_;
  // #170, serial thread only: the last good position of each joint from a poll and when it came
  // (POLL_BRIDGE_AGE), and the last pose the thread published from any source, the reference of
  // the jump check.
  std::array<std::optional<std::uint16_t>, positronic_protocol::NUM_JOINTS> last_steps_{};
  std::array<Clock::time_point, positronic_protocol::NUM_JOINTS> last_steps_at_{};
  std::optional<JointPositions> last_pose_;
  // #206, serial thread only: the last get_angles reply refused for a jump, and how many replies
  // in a row agreed with each other up to it (0: none pending). Cleared by every published pose.
  JointPositions candidate_{};
  std::size_t agreeing_{0};
  // #206: get_angles replies refused since the start. Written by the poll thread.
  std::atomic<std::uint64_t> refused_replies_{0};
  // #170, serial thread only: the Atom has finished everything it does for our last request,
  // so the next turn needs no get_angles. Set by wait_for_sync_write() when the poll gave the
  // pose, which it published, and by watch_temperatures() when the arm answered them in a turn
  // that had a target to send. Never from an ack: the Atom acks first and still works on the
  // servo bus after it (set_gripper_value: ack at ~2 ms, its write to the gripper until ~12 ms).
  bool input_free_{false};
  // #170, serial thread only: whether the last send_angles got its sync-write, and when it went
  // out (REPEAT_RETRY).
  bool last_send_answered_{true};
  Clock::time_point last_send_at_;
  // #170: write_angles() wakes the thread (command_ready_, set by wake_thread()), so the send
  // goes out right after the controller's write; a new halt or power on wakes it too
  // (request_ready_). Each turn clears both before it looks at what they
  // announce, so a request still pending without its ack does not end every wait at once.
  std::mutex wake_mutex_;
  std::condition_variable wake_cv_;
  bool command_ready_{false};
  bool request_ready_{false};
  std::thread thread_;

  /// #160: read the value that is applied to  the servo register that is passed on joint
  [[nodiscard]] std::optional<std::uint8_t> read_servo_register(
    std::uint8_t joint, std::uint8_t address);
  /// #160: reads every gain in servo_gains_table_, writes the ones that differ and reads them
  /// back. Serial thread only. Stops at the first failure.
  [[nodiscard]] ServoGainsResult check_servo_gains();
};

}  // namespace positronic_hardware

#endif  // POSITRONIC_HARDWARE__SERIAL_ARM_HPP_
