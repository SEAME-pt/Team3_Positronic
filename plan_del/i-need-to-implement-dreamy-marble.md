# #160: the driver writes the chosen servo gains at startup

## Context
Issue #160 (milestone Sprint 04, labels M1/hardware/task) is mostly done. `docs/03_verification/servo_gains/`
already holds the tools (`servo_params.py`, `joint_step.py`, `moveit_joint_goal.py`), the factory dump,
the chosen set (`data/servo_params_chosen_20261202.json`), and goal 2 passing 3/3 with that set
(`data/goal2_moveit_2026-12-03.csv`).

What's left from the acceptance criteria:
1. **The driver writes the chosen gains at start.** Today nothing in `src/` touches PID. The gains
   **do persist**: the step 0 capture shows the Atom unlocking the EPROM (register 55 = 0), writing,
   then locking it again (55 = 1), so a 0x52 goes to EPROM. Each day's log only started from factory
   values because every session ended with a `servo_params.py restore` to factory (last lines of
   12-01 and 12-02). Reading first and writing only what differs, your design, also spares EPROM
   wear: after the first start, every start is reads only.
2. **A README in `docs/03_verification/servo_gains/`** that names the cause, gives the before/after
   rest error and records the stock values. It doesn't exist yet.

Your idea is the design: once the link is up, read the registers; if they all match, stop there;
if not, write the ones that differ, then read them back. Decisions taken:
- **If the read-back fails, refuse to activate.** The arm is never powered on with gains we didn't choose.
- **The gains live in a YAML file** passed as a plugin parameter. An empty path turns the feature off
  (sim, FakeArm).

## Step 0: capture real frames first (on the arm, before writing code)
The protocol has no 0x52/0x53 frames recorded. The spec (`docs/00_specs/hardware/08_command_reference.md:105-106`)
gives the requests but doesn't say how wide the 0x53 reply is or whether 0x52 sends an ack.
- New script `scripts/capture_frames/capture_servo_data.py`, a copy of the shape of
  `capture_gripper.py`. It reuses `capture_frames` as `cf` (`cf.step`, `cf.window`, `cf.confirm`,
  `cf.emergency_stop`), and has the same header block and the same nano-sync out-dir warning.
  - `run()`:
    1. For each joint 1-6 and each register in (21, 22, 23, 24, 26, 27):
       `cf.step(log, f"get_servo_data_j{j}_r{r}", lambda: mc.get_servo_data(j, r))`.
       Bind `j` and `r` as default arguments in the lambda.
    2. Also read register 3 (firmware version) on each joint, plus register 99 on one joint.
       99 isn't in the table, so this shows what a bad address returns.
    3. For one write: read J5 register 21, then
       `cf.window(log, "set_servo_data_j5_r21_same", mc, 1.0, actions=[(0.0, lambda: mc.set_servo_data(5, 21, v))])`
       with the same value `v`. Writing the value the register already holds changes nothing, and
       the 1 s raw window shows whether an ack comes back.
       Then read register 21 again.
  - Before starting: driver stopped, arm powered and at rest, a hand on the plug.
    No motion command is sent.
- Run it on the Jetson (outside `~/mimesis/<you>`, like the other capture scripts) and copy the
  file to `src/positronic_protocol/test/data/frames_servo_data_<date>.txt`.
- Add a short section to `scripts/capture_frames/README.md`.
- **Done, 5 Dec 2026:** `src/positronic_protocol/test/data/frames_servo_data_20261205_115157.txt`
  (46 sections, firmware 9 on every servo, factory gains). Findings:
  - **0x53 read:** request `FE FE 04 53 <joint> <addr> FA`. Reply `FE FE 03 53 <value> FA`, one
    byte, about 4 ms. No joint or address echo, which is the same shape as `decode_ack`, so
    `decode_ack(rx, GET_SERVO_DATA)` decodes it. Only one read may be in flight at a time.
  - **255 means "no answer":** with register 99, the Atom retried the servo 4 times, got nothing,
    and returned `FF`. No gain register can hold 255 (the maximum is 254), so the driver treats 255
    as a failed read.
  - **0x52 write:** request `FE FE 05 52 <joint> <addr> <value> FA`. Ack `FE FE 03 52 01 FA`,
    about 2.6 ms, sent after the Atom's servo-bus unlock, write and lock. Expect ACK, then confirm
    with a read-back. What a failed write acks wasn't captured, so the read-back is the real check.
  - **Register width:** on the servo bus the Atom reads 1 byte (`FF FF id 04 02 <addr> 01`), so
    24 and 25 are separate one-byte registers.
  - Every read and the write worked without the script sending power_on, so the check can run
    before power_on.

## Step 1: protocol (`src/positronic_protocol`)
- `types.hpp:56-68`: add `SET_SERVO_DATA = 0x52` and `GET_SERVO_DATA = 0x53`. Also add their ids to
  the id checks in `test/test_types.cpp`.
- `encode.hpp/.cpp`: add `encode_get_servo_data(joint, address)` and
  `encode_set_servo_data(joint, address, value)`, both returning `std::optional`. Reject joints
  outside 1-6 and addresses outside the writable set. Use `encode_set_gripper_value`
  (`encode.cpp:141`) as the template.
- `decode.hpp/.cpp`: no new decoder. The 0x53 reply and the 0x52 ack both have the
  `FE FE 03 CMD STATUS FA` shape, so reuse `decode_ack`. Update its doc comment to list
  get/set_servo_data.
- Tests:
  - `test_encode.cpp` and `test_decode.cpp`: the normal case; joint 0 and 7; address
    out of range; value 254 and 255; dead zone 16 and 17; empty, truncated and oversized frames.
  - `test_recorded_frames.cpp`: decode the new capture file.

## Step 2: gain table and parameter (`src/positronic_hardware`)
- New header `servo_gains.hpp` with:
  - `struct ServoGains { uint8_t p, d, i, start_force, dead_zone_cw, dead_zone_ccw; }`
  - `std::array<std::optional<ServoGains>, 6>`
  - a pure `parse_servo_gains(yaml path) -> expected/optional + error text` that checks every
    range: P/D/I/start_force 0-254, dead zones 0-16. It rejects unknown keys and joints outside 1-6.
- `config/servo_gains.yaml`: the values from `servo_params_chosen_20261202.json`, with a comment
  pointing to that file and to #160.
- `parameters.cpp` (special names, :132-139): add a `servo_gains_file` string parameter, empty by
  default. Parse the file in `on_init`; a bad file makes `on_init` fail.
- `CMakeLists.txt` and `package.xml`: add `yaml-cpp`, and install `config/`.
- Pass the parameter through:
  - `positronic_real.urdf.xacro` (`driver_param` macro, :64-66)
  - `driver.launch.py` (:108-200), defaulting to the installed `servo_gains.yaml`
  - `supervised.launch.py`
- Tests: `test_servo_gains.cpp` covers a valid file, a missing file, value 255, dead zone 17,
  a negative value, an unknown key, joint 7, and a missing joint (left untouched). Add a row to
  `test_parameters.cpp`.

## Step 3: check-and-write in the backend
Follow the fresh-mode precedent (#133): `serial_arm.cpp:452-466` and `request_and_wait()` at :412-428.
- `requests.hpp`: add `get_servo_data_request(j, addr)` (expects REPLY) and
  `set_servo_data_request(j, addr, v)` (expects ACK or NONE, depending on Step 0). Add one test
  each to `test_requests.cpp`, as the comment at `requests.hpp:58` asks.
- `arm_backend.hpp`: add a virtual `GainCheck apply_servo_gains(const table&)` with a default body
  that returns "not supported / skipped", so FakeArm and the sim need no change. `GainCheck`
  lists each joint and register with its value before and after, plus an overall ok/failed.
- `SerialArm`: the serial thread runs it as one pending job, before POWER_ON. `on_activate`
  blocks on it with a bounded wait, like `request_and_wait`. For each joint with an entry and each
  register:
  - read it (3 tries, like `servo_params.py`; a reply of 255 counts as no answer);
  - if it equals the target, skip it;
  - otherwise write it, read it back, and compare.
  - Skip joints that have no entry.
- Timing: 6 joints × 6 registers × 50 ms ≈ 2 s in the worst case when everything needs writing.
  Give the wait a deadline (for example 5 s) and document it.
- Keep all of this out of `read()`/`write()`. It runs only in the lifecycle transition (not the
  real-time path), so allocating and building strings for logs is fine there.

## Step 4: plugin lifecycle (`positronic_hardware.cpp` `on_activate`, :458-535)
- Order: temperatures checked → **`apply_servo_gains`** → `power_on()` (:511).
  - The gains go in before the arm is commanded, so the first move already runs on them.
  - If the servos turn out to hold torque only after `power_on`, and the write doesn't take
    before it, the Step 0 capture (or a quick bench test) will show it. In that case move the
    call to right after `power_on`, with the arm still at rest.
- On failure: log an ERROR naming the joint, the register, the expected value and the value read.
  Return `CallbackReturn::ERROR`, so the arm is not powered.
- On success: log one INFO line, "servo gains: N registers already set, M written" (like
  `report_power_on`, :675-688).
- Feature off (empty path, or FakeArm): one INFO line saying so, and no change in behaviour.
- `test_serial_arm.cpp`: extend `ReplayTransport` (:253-330) with 0x52/0x53. Cover:
  - all registers already match → zero writes;
  - one register differs → exactly one write plus a read-back;
  - the read-back is wrong → ERROR and power_on never sent;
  - no reply to 0x53 → ERROR after the retries;
  - a halt during the check;
  - a joint missing from the table → that joint is untouched.
  Model these on the fresh-mode tests at :759-864. Add a case to `test_load_robot_system.cpp`
  with the file set but FakeArm in use.

## Step 5: docs
- `docs/03_verification/servo_gains/README.md`, covering the issue's criteria:
  - the cause, J5 breakaway first (link `moveit_on_the_arm/README.md:97-102`);
  - the stock values and the chosen values (tables from the two JSON files);
  - the before/after measurements from the joint_step summaries;
  - goal 2 3/3 and the rest error before and after;
  - the heat runs;
  - the hardware run of the driver writing the gains (Step 6).
- `src/positronic_hardware/README.md`: add `servo_gains_file` to the parameter table (:296-310)
  and the new step to the lifecycle table (:398-404).
- Add the "AI-generated (Claude, Anthropic)" + `Prompt:` header to every file written with Claude.

## Step 6: verification ("guarantee it works")
1. Locally: `make format && make format-check && make build && make test`. All the new tests run
   without the arm (ReplayTransport, the recorded frames, FakeArm).
2. On the arm (bench clear, one person at the plug, supervisor from #45):
   1. Put the servos back on factory values with
      `servo_params.py restore docs/03_verification/servo_gains/data/servo_params_20261201_122643.json`.
      A power cycle doesn't reset them: the gains are kept in EPROM.
   2. Confirm with `servo_params.py dump`.
   3. Launch the driver. The log should show "M written" with M > 0, and `on_activate` should succeed.
   4. Stop the driver and run `servo_params.py dump`. It should match `servo_gains.yaml`.
   5. Power-cycle the arm and relaunch. The log should show "0 written": the read-only path, and
      it also proves the gains survive a power cycle.
   6. Failure path: point `servo_gains_file` at a file with an out-of-range value, then confirm
      that `on_init` refuses it and the arm never powers on.
   7. Rerun goal 2 three times with `moveit_joint_goal.py`, with gains written by the driver
      rather than by hand. Read the temperatures before and after, and put the results in the README.
3. In the PR:
   - Safety impact is not `none`. It changes how the joints hold. State what you checked:
     the order relative to power_on, refusing on failure, no new motion.
   - `Closes #160`.
   - Say it's above 400 lines if it is; the protocol, the backend and the tests add up.
     Splitting into two PRs (protocol, then driver) is an option.
