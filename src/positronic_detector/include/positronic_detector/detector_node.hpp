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

#ifndef POSITRONIC_DETECTOR__DETECTOR_NODE_HPP_
#define POSITRONIC_DETECTOR__DETECTOR_NODE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

#include "positronic_detector/inference.hpp"
#include "positronic_detector/types.hpp"

namespace positronic_detector
{

/// Subscribes to image_raw (bgr8 or rgb8), runs the network on each image and publishes the
/// boxes on `detections`, with the stamp and the frame of the image. Both names are relative.
class DetectorNode : public rclcpp::Node
{
public:
  explicit DetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// Takes the network and starts listening. Call once.
  void start(std::unique_ptr<Inference> inference);

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & image);

  std::unique_ptr<Inference> inference_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr publisher_;

  float score_threshold_{0.25F};
  float iou_threshold_{0.45F};
  std::vector<std::string> class_names_;

  Letterbox letterbox_;
  std::vector<float> input_;
  std::vector<float> output_;
  std::vector<Box> candidates_;
};

}  // namespace positronic_detector

#endif  // POSITRONIC_DETECTOR__DETECTOR_NODE_HPP_
