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

#ifndef POSITRONIC_PROTOCOL__DECODE_HPP_
#define POSITRONIC_PROTOCOL__DECODE_HPP_

#include <cstdint>

#include "positronic_protocol/types.hpp"

namespace positronic_protocol
{

/// Finds the get_angles reply (`FE FE 0E 20` + 6 x int16 big-endian + `FA`) in `rx`.
///
/// `rx` may start with noise (the servo bus traffic shares the UART) and may end in the
/// middle of the reply. The search moves one byte at a time and never reads outside `rx`.
///
/// - FOUND: `value` holds the six angles in 0.01 deg; `consumed` points past the reply.
/// - NEED_MORE_DATA: `rx` ends with the start of a reply; `consumed` drops the noise before it.
/// - NOT_FOUND: no reply and no partial reply; `consumed` equals `rx.size`.
[[nodiscard]] Decoded<JointAngles> decode_get_angles_reply(ByteView rx) noexcept;

/// Finds the get_servo_temps reply (`FE FE 08 E5` + 6 bytes + `FA`) in `rx`.
///
/// One unsigned byte per servo, in degC, J1 first: the format pymycobot 4.0.4 decodes. Our
/// command reference does not list 0xE5, but the reply was recorded from the arm on 2026-11-13
/// and matched pymycobot's values; a reply of another length is rejected, never misread. Same
/// search and `consumed` rules as decode_get_angles_reply(), so a get_angles reply in the buffer
/// is skipped, not mistaken for temperatures.
[[nodiscard]] Decoded<ServoTemperatures> decode_servo_temps_reply(ByteView rx) noexcept;

/// Finds the one-byte reply to `command` (`FE FE 03 CMD STATUS FA`) in `rx`.
///
/// Used for power_on, power_off, send_angles, stop, get/set_servo_data. `value` is the status byte
/// (1 in every capture so far). Same search and `consumed` rules as decode_get_angles_reply().
[[nodiscard]] Decoded<std::uint8_t> decode_ack(ByteView rx, CommandId command) noexcept;

/// Finds the Atom's sync-write to the six servos in `rx`: `FF FF FE 34 83 29 07`, then the id
/// and 7 data bytes of each servo, then a checksum, 56 bytes in all.
///
/// Not a reply to us: it is the Atom passing a send_angles on to the servo bus, the last frame
/// it puts on the line after one (#150). Servo-bus framing, not ours: header FF FF, broadcast id
/// FE, instruction 0x83, and a checksum, the inverted low byte of the sum from the id to the
/// last data byte, which is checked. Recorded on 2026-11-13: 9886 frames, all with servos 1 to
/// 6 and a valid checksum. `value` is the number of servos the frame writes (6). Same search
/// and `consumed` rules as decode_get_angles_reply().
[[nodiscard]] Decoded<std::uint8_t> decode_sync_write_echo(ByteView rx) noexcept;

/// Finds the first servo status frame in `rx`: `FF FF id 11 err` + 15 data bytes + checksum,
/// 21 bytes, id 1 to 7 (#170).
///
/// Not a reply to us either: after a send_angles the Atom reads the six servos (a SYNC READ of
/// 15 bytes at register 56), and each answers with this frame; the gripper, id 7, answers too
/// when plugged. The checksum, same rule as the sync-write's, is checked: a hot servo corrupts
/// its own frames (69 % at 53 degC on 19 Nov 2026), and a corrupt frame must never become a
/// pose. `value` is the decoded status. Same search and `consumed` rules as
/// decode_get_angles_reply(); a frame with a bad checksum, or a position above 4095 steps
/// (one turn, which no servo reports), counts as rejected.
[[nodiscard]] Decoded<ServoStatus> decode_servo_status(ByteView rx) noexcept;

/// The joint angle, in 0.01 deg, of a servo at `position` steps: the Atom's own conversion,
/// truncated toward zero as the Atom does. It equals get_angles in 10345 of 10350 joint values
/// on the taps of 16, 19 and 20 Nov 2026 (rounding would in 5309). 2048 steps is 0 deg, one
/// step is 360/4096 deg, and J3 (`joint` 2) turns the other way. `position` is 0 to 4095, as
/// decode_servo_status() guarantees, and `joint` 0 to 5: the gripper (id 7) is not a joint.
[[nodiscard]] CentiDegrees angle_from_steps(std::uint16_t position, std::size_t joint) noexcept;

}  // namespace positronic_protocol

#endif  // POSITRONIC_PROTOCOL__DECODE_HPP_
