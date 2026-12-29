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

#include "positronic_detector/detector_node.hpp"

#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "opencv2/core.hpp"
#include "opencv2/imgproc.hpp"

#include "positronic_detector/decode.hpp"
#include "positronic_detector/letterbox.hpp"
#include "positronic_detector/nms.hpp"
#include "positronic_detector/to_msg.hpp"

namespace positronic_detector
{

DetectorNode::DetectorNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("detector", options)
{
  score_threshold_ = static_cast<float>(declare_parameter<double>("score_threshold", 0.25));
  iou_threshold_ = static_cast<float>(declare_parameter<double>("iou_threshold", 0.45));
  class_names_ =
    declare_parameter<std::vector<std::string>>("class_names", std::vector<std::string>{});
}

void DetectorNode::start(std::unique_ptr<Inference> inference)
{
  inference_ = std::move(inference);
  publisher_ = create_publisher<vision_msgs::msg::Detection2DArray>("detections", rclcpp::QoS(10));
  // Only the newest image: one that waited behind another is already old.
  subscription_ = create_subscription<sensor_msgs::msg::Image>(
    "image_raw", rclcpp::SensorDataQoS().keep_last(1),
    [this](const sensor_msgs::msg::Image::ConstSharedPtr & image) {
      on_image(image);
    });
}

void DetectorNode::on_image(const sensor_msgs::msg::Image::ConstSharedPtr & image)
{
  const bool bgr = image->encoding == "bgr8";
  if (
    (!bgr && image->encoding != "rgb8") || image->width == 0 || image->height == 0 ||
    image->step < 3U * image->width ||
    image->data.size() < static_cast<std::size_t>(image->step) * image->height)
  {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000, "Image skipped: %ux%u, encoding %s, step %u, %zu bytes.",
      image->width, image->height, image->encoding.c_str(), image->step, image->data.size());
    return;
  }
  const int width = static_cast<int>(image->width);
  const int height = static_cast<int>(image->height);
  if (width != letterbox_.image_width || height != letterbox_.image_height) {
    if (!make_letterbox(
          width, height, inference_->input_width(), inference_->input_height(), letterbox_))
    {
      return;
    }
  }
  // No copy: the matrix reads the bytes of the message.
  cv::Mat view(
    height, width, CV_8UC3, const_cast<unsigned char *>(image->data.data()), image->step);
  cv::Mat converted;
  if (!bgr) {
    cv::cvtColor(view, converted, cv::COLOR_RGB2BGR);
    view = converted;
  }
  if (!letterbox_image(view, letterbox_, input_)) {
    return;
  }
  if (!inference_->infer(input_, output_)) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Inference failed: image skipped.");
    return;
  }
  if (!decode(output_, inference_->output_shape(), letterbox_, score_threshold_, candidates_)) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000, "Output of %zu values is not the size of the network.",
      output_.size());
    return;
  }
  publisher_->publish(to_msg(image->header, nms(candidates_, iou_threshold_), class_names_));
}

}  // namespace positronic_detector
