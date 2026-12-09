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

// AI-generated (Claude, Anthropic).
// Prompt:
//   Step 1 of #160: test get_servo_data (0x53) and set_servo_data (0x52) against the capture
//   recorded on the arm (test/data/frames_servo_data_*.txt, scripts/capture_frames/
//   capture_servo_data.py), the way test_recorded_gripper.cpp tests the gripper. Every TX must
//   be what our encoder builds from the joint, register and value in the section name; every
//   read's RX must decode with decode_ack to pymycobot's RESULT, 255 included; the write must be
//   acked with 1; and fed burst by burst as the UART delivered it, each section gives exactly
//   one reply.

#include <gtest/gtest.h>

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "capture_parser.hpp"
#include "positronic_protocol/decode.hpp"
#include "positronic_protocol/encode.hpp"
#include "positronic_protocol/types.hpp"
#include "test_helpers.hpp"

namespace
{

namespace pp = positronic_protocol;
using capture_parser::Section;
using test_helpers::Bytes;
using test_helpers::bytes_of;
using test_helpers::to_hex;
using test_helpers::view_of;

constexpr std::uint8_t GET_SERVO_DATA{0x53};
constexpr std::uint8_t SET_SERVO_DATA{0x52};
/// 6 joints x 7 registers, the register not in the table, and the write with a read before
/// and after it (capture_servo_data.py).
constexpr std::size_t SECTIONS{46};

/// Joint, register and (for a write) value, from a section name.
struct Request
{
  std::uint8_t joint{0};
  std::uint8_t address{0};
  std::optional<std::uint8_t> value{};
};

std::string capture_file()
{
  std::vector<std::string> files{};
  for (const auto & entry : std::filesystem::directory_iterator{TEST_DATA_DIR}) {
    const std::string name{entry.path().filename().string()};
    if (name.rfind("frames_servo_data_", 0) == 0 && entry.path().extension() == ".txt") {
      files.push_back(entry.path().string());
    }
  }
  std::sort(files.begin(), files.end());
  return files.empty() ? std::string{} : files.back();
}

const std::vector<Section> & capture()
{
  static const std::vector<Section> sections{
    capture_file().empty() ? std::vector<Section>{} :
    capture_parser::parse_capture(capture_file())};
  return sections;
}

bool has_capture()
{
  return !capture_file().empty();
}

/// The number that follows `marker` in `text` ("_j5_r21" -> 5 for "_j"), or nullopt.
std::optional<int> number_after(const std::string & text, const std::string & marker)
{
  const std::size_t start{text.find(marker)};
  if (start == std::string::npos) {
    return std::nullopt;
  }
  std::size_t end{start + marker.size()};
  std::string digits{};
  while (end < text.size() && std::isdigit(static_cast<unsigned char>(text.at(end))) != 0) {
    digits.push_back(text.at(end));
    ++end;
  }
  if (digits.empty() || digits.size() > 3) {
    return std::nullopt;
  }
  return std::stoi(digits);
}

/// "get_servo_data_j5_r21..." or "set_servo_data_j5_r21_same_25" -> joint, register, value.
std::optional<Request> request_of(const std::string & name)
{
  const auto joint{number_after(name, "_j")};
  const auto address{number_after(name, "_r")};
  if (!joint.has_value() || !address.has_value()) {
    return std::nullopt;
  }
  Request request{};
  request.joint = static_cast<std::uint8_t>(joint.value_or(0));
  request.address = static_cast<std::uint8_t>(address.value_or(0));
  const auto value{number_after(name, "_same_")};
  if (value.has_value()) {
    request.value = static_cast<std::uint8_t>(value.value_or(0));
  }
  return request;
}

/// pymycobot's RESULT as a number 0-255, or nullopt when it is not one.
std::optional<int> result_value(const std::string & result)
{
  if (result.empty() || result.size() > 3) {
    return std::nullopt;
  }
  for (const char character : result) {
    if (std::isdigit(static_cast<unsigned char>(character)) == 0) {
      return std::nullopt;
    }
  }
  return std::stoi(result);
}

bool is_read(const Section & section)
{
  return capture_parser::first_command(section) == std::optional<std::uint8_t>{GET_SERVO_DATA};
}

bool is_write(const Section & section)
{
  return capture_parser::first_command(section) == std::optional<std::uint8_t>{SET_SERVO_DATA};
}

}  // namespace

TEST(RecordedServoData, CaptureLoads)
{
  if (!has_capture()) {
    GTEST_SKIP() << "no frames_servo_data_*.txt in " << TEST_DATA_DIR;
  }
  EXPECT_EQ(capture().size(), SECTIONS);
  EXPECT_EQ(std::count_if(capture().begin(), capture().end(), is_write), 1);
  EXPECT_EQ(std::count_if(capture().begin(), capture().end(), is_read), SECTIONS - 1);
}

TEST(RecordedServoData, RxEqualsItsBursts)
{
  if (!has_capture()) {
    GTEST_SKIP() << "no frames_servo_data_*.txt in " << TEST_DATA_DIR;
  }
  for (const auto & section : capture()) {
    Bytes glued{};
    for (const auto & burst : section.rx_bursts) {
      glued.insert(glued.end(), burst.begin(), burst.end());
    }
    EXPECT_EQ(glued, section.rx) << section.name;
  }
}

TEST(RecordedServoData, TxMatchesEncoder)
{
  if (!has_capture()) {
    GTEST_SKIP() << "no frames_servo_data_*.txt in " << TEST_DATA_DIR;
  }
  std::size_t reads{0};
  std::size_t writes{0};
  for (const auto & section : capture()) {
    const auto request{request_of(section.name)};
    ASSERT_TRUE(request.has_value()) << section.name << ": no joint and register in the name";
    const Request wanted{request.value_or(Request{})};
    std::optional<pp::Frame> expected{};
    if (is_read(section)) {
      expected = pp::encode_get_servo_data(wanted.joint, wanted.address);
      ++reads;
    } else if (is_write(section)) {
      ASSERT_TRUE(wanted.value.has_value()) << section.name << ": no value in the name";
      expected = pp::encode_set_servo_data(wanted.joint, wanted.address, wanted.value.value_or(0));
      ++writes;
    } else {
      ADD_FAILURE() << section.name << ": neither a read nor a write";
      continue;
    }
    ASSERT_TRUE(expected.has_value()) << section.name;
    EXPECT_EQ(to_hex(section.tx), to_hex(bytes_of(expected.value_or(pp::Frame{})))) << section.name;
  }
  EXPECT_EQ(reads, SECTIONS - 1);
  EXPECT_EQ(writes, 1U);
}

TEST(RecordedServoData, ReadValueMatchesResult)
{
  if (!has_capture()) {
    GTEST_SKIP() << "no frames_servo_data_*.txt in " << TEST_DATA_DIR;
  }
  std::size_t checked{0};
  bool saw_no_answer{false};
  for (const auto & section : capture()) {
    if (!is_read(section)) {
      continue;
    }
    const auto expected{result_value(section.result)};
    ASSERT_TRUE(expected.has_value()) << section.name << ": RESULT " << section.result;
    const auto result{pp::decode_ack(view_of(section.rx), pp::CommandId::GET_SERVO_DATA)};
    ASSERT_EQ(result.status, pp::DecodeStatus::FOUND) << section.name;
    EXPECT_EQ(int{result.value}, expected.value_or(-1)) << section.name;
    EXPECT_EQ(result.consumed, section.rx.size()) << section.name;
    saw_no_answer = saw_no_answer || result.value == 255;
    ++checked;
  }
  EXPECT_EQ(checked, SECTIONS - 1);
  // The register outside the table: the servo stays silent and the Atom answers 255.
  EXPECT_TRUE(saw_no_answer);
}

TEST(RecordedServoData, WriteIsAcked)
{
  if (!has_capture()) {
    GTEST_SKIP() << "no frames_servo_data_*.txt in " << TEST_DATA_DIR;
  }
  std::size_t checked{0};
  for (const auto & section : capture()) {
    if (!is_write(section)) {
      continue;
    }
    const auto result{pp::decode_ack(view_of(section.rx), pp::CommandId::SET_SERVO_DATA)};
    ASSERT_EQ(result.status, pp::DecodeStatus::FOUND) << section.name;
    EXPECT_EQ(result.value, 1) << section.name;
    // The ack is not a read reply: a 0x53 decoder finds nothing in it.
    EXPECT_NE(
      pp::decode_ack(view_of(section.rx), pp::CommandId::GET_SERVO_DATA).status,
      pp::DecodeStatus::FOUND)
      << section.name;
    ++checked;
  }
  EXPECT_EQ(checked, 1U);
}

TEST(RecordedServoData, ReplayInTheRealBursts)
{
  if (!has_capture()) {
    GTEST_SKIP() << "no frames_servo_data_*.txt in " << TEST_DATA_DIR;
  }
  std::size_t replayed{0};
  for (const auto & section : capture()) {
    const pp::CommandId command{
      is_write(section) ? pp::CommandId::SET_SERVO_DATA : pp::CommandId::GET_SERVO_DATA};
    Bytes buffer{};
    int found{0};
    for (const auto & burst : section.rx_bursts) {
      buffer.insert(buffer.end(), burst.begin(), burst.end());
      const auto outcome{pp::decode_ack(view_of(buffer), command)};
      ASSERT_LE(outcome.consumed, buffer.size()) << section.name;
      found += (outcome.status == pp::DecodeStatus::FOUND) ? 1 : 0;
      buffer.erase(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(outcome.consumed));
    }
    EXPECT_EQ(found, 1) << section.name;
    ++replayed;
  }
  EXPECT_EQ(replayed, SECTIONS);
}
