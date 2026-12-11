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
//   #209, ADR 0009: write a GoogleTest suite for heartbeat_senders.hpp. A heartbeat counts only
//   while the topic has exactly one publisher and its node is the expected one. Check: the
//   expected node alone; no publisher; another node alone; another node next to the expected
//   one, before or after it; two publishers of the expected node; a node the graph has not
//   named yet; a node with the expected name in another namespace; and the full node name
//   built from the namespace and the name, for the root namespace and another one.

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "positronic_hardware/heartbeat_senders.hpp"

namespace
{
using positronic_hardware::classify_senders;
using positronic_hardware::full_node_name;
using positronic_hardware::Senders;
using Names = std::vector<std::string>;

constexpr char EXPECTED[] = "/safety_supervisor";
}  // namespace

TEST(ClassifySenders, TheExpectedNodeAloneCounts)
{
  EXPECT_EQ(classify_senders(Names{EXPECTED}, EXPECTED), Senders::EXPECTED_ONLY);
}

TEST(ClassifySenders, NoPublisher)
{
  EXPECT_EQ(classify_senders(Names{}, EXPECTED), Senders::NONE);
}

TEST(ClassifySenders, AnotherNodeAloneDoesNotCount)
{
  EXPECT_EQ(classify_senders(Names{"/rosbag2_player"}, EXPECTED), Senders::OTHER_PUBLISHER);
}

TEST(ClassifySenders, AnotherNodeNextToTheExpectedOneDoesNotCount)
{
  EXPECT_EQ(
    classify_senders(Names{EXPECTED, "/rosbag2_player"}, EXPECTED), Senders::OTHER_PUBLISHER);
  EXPECT_EQ(
    classify_senders(Names{"/rosbag2_player", EXPECTED}, EXPECTED), Senders::OTHER_PUBLISHER);
}

TEST(ClassifySenders, TwoPublishersOfTheExpectedNodeDoNotCount)
{
  EXPECT_EQ(classify_senders(Names{EXPECTED, EXPECTED}, EXPECTED), Senders::EXPECTED_TWICE);
  EXPECT_EQ(
    classify_senders(Names{EXPECTED, EXPECTED, EXPECTED}, EXPECTED), Senders::EXPECTED_TWICE);
}

TEST(ClassifySenders, TwoOfTheExpectedNodeAndAnotherIsAnotherPublisher)
{
  EXPECT_EQ(
    classify_senders(Names{EXPECTED, EXPECTED, "/rosbag2_player"}, EXPECTED),
    Senders::OTHER_PUBLISHER);
}

TEST(ClassifySenders, ANodeTheGraphHasNotNamedYetDoesNotCount)
{
  // What get_publishers_info_by_topic() gives before the node's name is discovered.
  const std::string unknown{full_node_name("_NODE_NAMESPACE_UNKNOWN_", "_NODE_NAME_UNKNOWN_")};
  EXPECT_EQ(classify_senders(Names{unknown}, EXPECTED), Senders::OTHER_PUBLISHER);
  EXPECT_EQ(classify_senders(Names{EXPECTED, unknown}, EXPECTED), Senders::OTHER_PUBLISHER);
}

TEST(ClassifySenders, TheExpectedNameInAnotherNamespaceDoesNotCount)
{
  EXPECT_EQ(classify_senders(Names{"/test/safety_supervisor"}, EXPECTED), Senders::OTHER_PUBLISHER);
}

TEST(FullNodeName, RootNamespace)
{
  EXPECT_EQ(full_node_name("/", "safety_supervisor"), "/safety_supervisor");
}

TEST(FullNodeName, AnotherNamespace)
{
  EXPECT_EQ(full_node_name("/test", "mission_node"), "/test/mission_node");
  EXPECT_EQ(full_node_name("/test/", "mission_node"), "/test/mission_node");
}
