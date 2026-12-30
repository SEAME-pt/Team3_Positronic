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

#include <chrono>
#include <cstddef>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

#include "positronic_detector/inference.hpp"

namespace positronic_detector
{

/// Subscribes to image_raw (bgr8 or rgb8, rows with no padding), runs the network on the newest
/// image and publishes its boxes on `detections`, with the stamp and the frame of that image.
/// Both names are relative. An image that comes during a run waits, and a newer one replaces it.
/// An empty array says that the network ran and found nothing. For an image the node cannot
/// use, or a run that fails, nothing is published and the log has the error: no message means
/// not known, never "no object".
///
/// Parameters, read by start() (a later change has no effect):
/// - score_threshold, iou_threshold: 0 to 1, as decode() and nms() take them.
/// - class_names: the name of each class of the network, in order. Not given: a class goes out
///   as its number.
/// - reliable: asks for reliable images, not best effort.
/// - stats_period_s: seconds between two lines of timing in the log, 0.1 to 3600. A line comes
///   also when there was no image.
/// - timing_csv: a file for the times of each image, started again by start() and written to
///   disk with each line of timing. A write that fails ends it, with an error in the log.
///   Empty: none.
class DetectorNode : public rclcpp::Node
{
public:
  explicit DetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// Takes the network and starts listening. Call once.
  /// False, with the reason in the log, when a parameter is not as above, class_names is neither
  /// empty nor one name per class, timing_csv cannot be opened, or there is no network or its
  /// input or output size is not positive. A parameter of another type throws, as rclcpp does.
  bool start(std::unique_ptr<Inference> inference);

private:
  void on_image(const sensor_msgs::msg::Image & image);
  void report();

  std::unique_ptr<Inference> inference_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;

  float score_threshold_{0.0F};
  float iou_threshold_{0.0F};
  std::vector<std::string> class_names_;

  // Kept between images: their memory is allocated once.
  std::vector<float> input_;
  std::vector<float> output_;

  // One value per image of the current window, in ms.
  std::vector<double> pre_ms_;
  std::vector<double> infer_ms_;
  std::vector<double> post_ms_;
  std::vector<double> age_ms_;
  std::chrono::steady_clock::time_point window_start_;
  std::size_t windows_{0};
  std::ofstream timing_csv_;
};

}  // namespace positronic_detector

#endif  // POSITRONIC_DETECTOR__DETECTOR_NODE_HPP_
