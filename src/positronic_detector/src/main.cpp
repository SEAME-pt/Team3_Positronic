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

#include <exception>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "positronic_detector/detector_node.hpp"
#include "positronic_detector/fake_inference.hpp"
#include "positronic_detector/inference.hpp"
#include "positronic_detector/tensorrt_inference.hpp"
#include "positronic_detector/types.hpp"

namespace
{

// The network of `backend`, or nullptr with the reason in `error`. Only tensorrt uses `engine`,
// the path of its engine file.
// fake has the shape of yolov8n and finds nothing: it shows the topics and the timing of the
// node with no GPU.
std::unique_ptr<positronic_detector::Inference> make_inference(
  const std::string & backend, [[maybe_unused]] const std::string & engine, std::string & error)
{
  if (backend == "fake") {
    const positronic_detector::OutputShape shape{80, 2100};
    return std::make_unique<positronic_detector::FakeInference>(
      320, 320, shape, std::vector<float>(shape.size(), 0.0F));
  }
  if (backend == "tensorrt") {
#ifdef POSITRONIC_HAS_TENSORRT
    return positronic_detector::load_tensorrt_engine(engine, error);
#else
    error = "this build has no TensorRT: use backend:=fake";
    return nullptr;
#endif
  }
  error = "backend must be tensorrt or fake, not " + backend;
  return nullptr;
}

}  // namespace

// Exit code 0 after a clean stop, 1 when the node could not start or stopped on an error.
int main(int argc, char ** argv)
{
  int result = 1;
  try {
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<positronic_detector::DetectorNode>();
    const std::string backend = node->declare_parameter<std::string>("backend", "tensorrt");
    const std::string engine = node->declare_parameter<std::string>("engine", "");
    std::string error;
    auto inference = make_inference(backend, engine, error);
    if (!inference) {
      RCLCPP_FATAL(node->get_logger(), "No network: %s.", error.c_str());
    } else if (node->start(std::move(inference))) {
      rclcpp::spin(node);
      result = 0;
    }
  } catch (const std::exception & error) {
    // rclcpp throws for an argument it cannot read and for a parameter of another type, as 10
    // where the node wants 10.0: the text names it.
    RCLCPP_FATAL(rclcpp::get_logger("detector"), "%s", error.what());
  }
  rclcpp::shutdown();
  return result;
}
