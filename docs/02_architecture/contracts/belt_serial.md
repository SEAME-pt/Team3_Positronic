# Belt serial protocol

**Version 0.1.0, draft.** Part of #290, with the [arm-belt contract](arm_belt.md). Agreed when 2
team members approve it, one of them the owner of #289.

This page says what travels on the USB cable between `belt_node` on the Jetson and the belt's
microcontroller: the shape of a serial frame, each message, the checksum and the watchdog. The
firmware (item 42b) and `belt_node` (item 43) are written from it. The model is the arm's own
protocol, [`07_serial_protocol.md`](../../00_specs/hardware/07_serial_protocol.md).

Encoder counts, milliseconds and the power level exist only on this cable and inside
`belt_node`. Every ROS interface is in SI units (the contract).

## 1. Link

| Setting | Value |
|---|---|
| Cable | USB, the microcontroller's serial port |
| Speed | 115 200 baud |
| Format | 8 data bits, no parity, 1 stop bit (8N1) |

The biggest frame, `ENCODER`, is 17 bytes. At 50 per second that is 850 bytes/s, about 7 % of the
link, and a frame takes about 1.5 ms on the cable. That delay does not change the stamp: the
time is taken on the microcontroller when the count is read (§6).

## 2. Serial frame

```
FE FE · LEN · TYPE · DATA · CRC · FA
```

| Part | Bytes | Value |
|---|---|---|
| Start | 2 | `FE FE` |
| `LEN` | 1 | the bytes after `LEN`: `TYPE` + `DATA` + `CRC` + end. So `LEN` = data bytes + 4 |
| `TYPE` | 1 | the message (§3). Bit 7 set = from the microcontroller |
| `DATA` | 0–10 | the message's fields (§3) |
| `CRC` | 2 | CRC-16/CCITT-FALSE of `LEN`, `TYPE` and `DATA`, high byte first (§4) |
| End | 1 | `FA` |

Numbers wider than a byte are sent **high byte first**, as in the arm's protocol. All are
unsigned.

**A valid frame** starts with `FE FE`, has a known `TYPE` with the `LEN` that type needs, a
matching CRC, and ends with `FA`. Anything else is dropped and is **not** a valid frame: it does
not feed a watchdog.

**Finding the start.** The receiver skips bytes until it sees `FE FE`. `FE FE` can also appear
inside `DATA`; a frame read from such a false start fails its CRC or its end byte and is dropped,
and the receiver looks for the next `FE FE` after that false start.

## 3. Messages

| `TYPE` | Name | Direction | `LEN` | Sent |
|---|---|---|---|---|
| `01` | `COMMAND` | Jetson → microcontroller | `06` | every 100 ms, and at once on a change |
| `81` | `ENCODER` | microcontroller → Jetson | `0E` | every 20 ms (50 Hz) |
| `82` | `OBJECT` | microcontroller → Jetson | `0C` | when an object crosses the IR sensor |

### `COMMAND` (`01`): what the belt should do

| Field | Bytes | Meaning |
|---|---|---|
| `power` | 1 | 0 = stop. 1–255 = run, with this power (the H-bridge's PWM duty, 255 = full) |
| `flags` | 1 | bit 0 = clear fault. Other bits 0 |

- `COMMAND` always carries the **whole wanted state**, never a change. A lost frame is replaced
  by the next one, 100 ms later.
- It is also the Jetson's heartbeat: any valid `COMMAND` feeds the microcontroller's watchdog.
- The power is open loop: the speed changes a little with the load. The arm does not need an
  exact speed, it reads the belt's position from the encoder (contract, `/belt/position`). The
  power that gives the speed of #289 is a parameter of `belt_node`.
- The microcontroller ignores `power` while it is in FAULT, and in a frame with the clear-fault
  bit set (treated as 0).

### `ENCODER` (`81`): where the belt is, and its state

| Field | Bytes | Meaning |
|---|---|---|
| `count` | 4 | encoder count since the microcontroller started. Wraps from 2³²−1 to 0 |
| `time_ms` | 4 | `millis()` when the count was read. Wraps after about 49.7 days |
| `state` | 1 | 0 = STOPPED, 1 = RUNNING, 2 = FAULT |
| `fault` | 1 | the reason of the FAULT (§5), 0 when there is none |

- The state rides in every `ENCODER` frame, so a lost frame is replaced 20 ms later and a change
  of state is never missed.
- It is also the microcontroller's heartbeat: `belt_node` goes to FAULT after 0.5 s with no valid
  frame from the microcontroller (contract, `serial_link`).
- `belt_node` handles both wraps with unsigned differences (`new − old` modulo 2³²).

### `OBJECT` (`82`): an object crossed the IR sensor

| Field | Bytes | Meaning |
|---|---|---|
| `count` | 4 | the encoder count at that moment |
| `time_ms` | 4 | `millis()` at that moment |

`belt_node` turns it into `/belt/object_seen`: the belt position in metres, and the stamp on the
Jetson's clock (§6). Filtering the sensor's bounce is the firmware's job (item 42b).

## 4. Checksum: CRC-16/CCITT-FALSE

| Parameter | Value |
|---|---|
| Polynomial | `0x1021` |
| Initial value | `0xFFFF` |
| Reflected in / out | no / no |
| Final XOR | `0x0000` |
| Check value (CRC of the ASCII text `123456789`) | `0x29B1` |
| Covers | `LEN`, `TYPE`, `DATA` (not the start, not the end) |

Why a CRC and not a sum: the motor and the H-bridge are electrically noisy and sit next to the
cable. A sum misses swapped bytes, and a CRC-8 lets about 1 damaged frame in 256 through. At 50
frames a second that can happen in a demo. CRC-16 lets about 1 in 65 536 through, for one byte
more. In Python it is `binascii.crc_hqx(data, 0xFFFF)`.

## 5. Watchdog, states and faults

```
                  clear fault
                     │
                     ▼
               ┌──────────┐  power > 0   ┌──────────┐
               │ STOPPED  │ ───────────► │ RUNNING  │
               │          │ ◄─────────── │          │
               └──────────┘  power = 0   └──────────┘
                     │                         │
                     └──────────┬──────────────┘
                                ▼  watchdog, or encoder stalled
                          ┌──────────┐
          power-on ─────► │  FAULT   │  motor off; leaves only on a COMMAND
                          └──────────┘  with the clear-fault bit
```

| `fault` | Name | When | Who sees it |
|---|---|---|---|
| 0 | `NONE` | no fault | |
| 1 | `WATCHDOG` | no valid frame from the Jetson for 0.5 s (cable out, `belt_node` killed, deactivated or not yet active) | microcontroller |
| 2 | `ENCODER_STALLED` | `power` > 0 and `count` unchanged for 0.5 s (a jam; also the e-stop, which cuts the motor's power) | microcontroller |
| 3 | `POWER_ON` | the microcontroller has just started: power applied, a power flicker, its reset button, a crash | microcontroller |

- **The microcontroller starts in FAULT `POWER_ON`.** The watchdog alone would not catch a
  reboot: `belt_node` keeps sending `COMMAND: run` every 100 ms, so the link never goes silent,
  and a microcontroller that started in STOPPED would run the belt again with nobody deciding
  it. At the start of a session the activate of `belt_node` clears it, with no extra step.
- **The watchdog is always on**, also before the first frame.
- **In FAULT the motor is off**, whatever `COMMAND` says.
- **FAULT is left only by a valid `COMMAND` with the clear-fault bit.** `belt_node` sets it when
  it is activated (contract: a person checks, then deactivates and activates the node) and keeps
  it in every `COMMAND` until the first `ENCODER` with `state` ≠ FAULT, then never again until
  the next activate. A lost clear-fault frame is then replaced 100 ms later, like any `COMMAND`.
  The microcontroller goes to STOPPED, `fault` 0; the belt moves only at the next `COMMAND` with
  `power` > 0. So a cable plugged back in does not start the belt by itself.
- **The microcontroller starts with the motor off** (item 42b: the enable pin has a pull-down).

## 6. Time: from `millis()` to the ROS stamp

**Why.** The arm decides where to grip from "the belt was here at time T", so a wrong time is a
wrong position. Stamping a count with the time its frame *arrived* fails when the Jetson pauses:
pauses of about 0.35 s were seen on the Nano (`src/positronic_hardware/README.md`, Dead-man
check), and the frames read after one all get nearly the same time. At 0.05 m/s, 0.35 s is
17 mm, more than the gripper's ±7.5 mm (#288). So each count keeps the time it was *read*.

**How.** `time_ms` is a stopwatch that starts at 0 when the microcontroller powers on. The rest
of the system (camera images, joint states) uses the Jetson's ROS clock, the real time. The
microcontroller's clock never leaves `belt_node` (contract): `belt_node` translates it with one
number, the **offset**, which is when the microcontroller started, in Jetson time.

- For each valid `ENCODER` or `OBJECT` frame: `difference = arrival time − time_ms`. Each
  difference is the offset plus that frame's delay on the way, and a delay is never negative.
- `belt_node` keeps the **smallest** difference seen as the offset: the fastest frame gives the
  best guess. Each new frame is another chance to improve it.
- The stamp of a count is `time_ms + offset`, on the Jetson's ROS clock.
- The offset is forgotten when `belt_node` is activated and on a `POWER_ON` fault, because
  `millis()` started again from 0. The next frame starts a new guess.
- The two clocks drift apart, so the offset must also be allowed to follow that drift. How fast
  depends on the board: a crystal (most ESP32 boards, about 20 to 50 ppm) drifts about 1 ms in
  20 to 50 s; a ceramic resonator (many Arduino Nano boards, up to 0.5 %) up to 5 ms every
  second. A board with a crystal is preferred in #289. How the offset follows the drift is
  designed in item 43.

## 7. Worked examples

For checking the firmware and `belt_node` byte by byte. The CRC is over `LEN` to the end of
`DATA`.

| Message | Frame |
|---|---|
| `COMMAND`, run at power 128 | `FE FE 06 01 80 00 8F F1 FA` |
| `COMMAND`, clear fault (power 0) | `FE FE 06 01 00 01 84 48 FA` |
| `ENCODER`, count 1000, time 123 456 ms, RUNNING, no fault | `FE FE 0E 81 00 00 03 E8 00 01 E2 40 01 00 6B F8 FA` |
| `OBJECT`, count 1300, time 125 000 ms | `FE FE 0C 82 00 00 05 14 00 01 E8 48 D6 28 FA` |

`scripts/test_belt_serial.py` checks these frames, so a change to this page that breaks them
fails CI.

## 8. Version

The same rules as the contract: MAJOR when a change breaks the other side (a field changed, a
`TYPE` reused, the CRC or the speed changed), MINOR when something is added that the other side
can ignore (a new `TYPE`, a new fault code), PATCH for wording. A new fault code takes the next
free number; a number is never reused.
