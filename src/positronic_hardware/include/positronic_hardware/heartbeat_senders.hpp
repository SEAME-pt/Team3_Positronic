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

#ifndef POSITRONIC_HARDWARE__HEARTBEAT_SENDERS_HPP_
#define POSITRONIC_HARDWARE__HEARTBEAT_SENDERS_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace positronic_hardware
{

/// Who publishes on a heartbeat topic, and so whether its heartbeats count (ADR 0009, #209).
///
/// The middleware cannot tell which node sent a given message (on CycloneDDS the publisher GID
/// of a message is not the one in the graph), so a heartbeat counts only while the topic has
/// exactly one publisher and that publisher's node is the expected one. Anything else, a bag
/// being played, a node with another name, two nodes with the expected name or none, and no
/// heartbeat counts: the dead-man deadline runs out and the arm halts.
///
/// Pure logic, no ROS: the caller reads the publishers (get_publishers_info_by_topic) and
/// passes their full node names.
enum class Senders : std::uint8_t
{
  /// Exactly one publisher, of the expected node: its heartbeats count.
  EXPECTED_ONLY,
  /// No publisher at all.
  NONE,
  /// A publisher of another node, alone or next to the expected one. A node the graph has not
  /// named yet (_NODE_NAME_UNKNOWN_) is one of these.
  OTHER_PUBLISHER,
  /// Two or more publishers of the expected node: the receiver cannot tell the real one.
  EXPECTED_TWICE,
};

/// The full name of a node, as in `ros2 node list`: "/mission_node", "/ns/mission_node".
inline std::string full_node_name(const std::string & node_namespace, const std::string & name)
{
  if (node_namespace.empty() || node_namespace.back() == '/') {
    return node_namespace + name;
  }
  return node_namespace + "/" + name;
}

/// What `publisher_nodes`, the full node name of each publisher of the topic (one entry per
/// publisher, so a node with two publishers is there twice), say about its heartbeats.
inline Senders classify_senders(
  const std::vector<std::string> & publisher_nodes, const std::string & expected_node)
{
  if (publisher_nodes.empty()) {
    return Senders::NONE;
  }
  const auto expected = std::count(publisher_nodes.begin(), publisher_nodes.end(), expected_node);
  if (static_cast<std::size_t>(expected) != publisher_nodes.size()) {
    return Senders::OTHER_PUBLISHER;
  }
  return expected == 1 ? Senders::EXPECTED_ONLY : Senders::EXPECTED_TWICE;
}

/// Why the heartbeats do not count, for a log line.
inline const char * to_string(Senders senders)
{
  switch (senders) {
    case Senders::EXPECTED_ONLY:
      return "only the expected node publishes";
    case Senders::NONE:
      return "no publisher";
    case Senders::OTHER_PUBLISHER:
      return "another node publishes on the topic";
    case Senders::EXPECTED_TWICE:
      return "two publishers of the expected node";
  }
  return "unknown";
}

}  // namespace positronic_hardware

#endif  // POSITRONIC_HARDWARE__HEARTBEAT_SENDERS_HPP_
