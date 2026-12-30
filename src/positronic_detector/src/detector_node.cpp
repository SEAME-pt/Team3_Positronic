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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <limits>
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
#include "positronic_detector/types.hpp"

namespace positronic_detector
{

namespace
{

double ms_between(
  std::chrono::steady_clock::time_point from, std::chrono::steady_clock::time_point to)
{
  return std::chrono::duration<double, std::milli>(to - from).count();
}

bool all_finite(const std::vector<float> & values)
{
  return std::all_of(values.begin(), values.end(), [](float value) {
             return std::isfinite(value);
  });
}

// Nearest rank: the smallest value with at least `percent` % of the values at or under it.
// 0 with no values. `percent` is 1 to 100.
double percentile(std::vector<double> values, std::size_t percent)
{
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  // + 99: the division rounds up.
  return values[(percent * values.size() + 99) / 100 - 1];
}

}  // namespace

DetectorNode::DetectorNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("detector", options)
{
}

bool DetectorNode::start(std::unique_ptr<Inference> inference)
{
  score_threshold_ = static_cast<float>(declare_parameter<double>("score_threshold", 0.25));
  iou_threshold_ = static_cast<float>(declare_parameter<double>("iou_threshold", 0.45));
  class_names_ =
    declare_parameter<std::vector<std::string>>("class_names", std::vector<std::string>{});
  const bool reliable = declare_parameter<bool>("reliable", false);
  const double stats_period_s = declare_parameter<double>("stats_period_s", 5.0);
  const std::string csv = declare_parameter<std::string>("timing_csv", "");

  // The two ranges are written so that a NaN is refused too.
  const auto is_ratio = [](float value) {
      return value >= 0.0F && value <= 1.0F;
    };
  // A period near 0 keeps the timer always due, and the images never get a turn. A long one
  // keeps the times of every image of its window in memory.
  const bool is_period = stats_period_s >= 0.1 && stats_period_s <= 3600.0;
  if (!is_ratio(score_threshold_) || !is_ratio(iou_threshold_) || !is_period) {
    RCLCPP_ERROR(
      get_logger(),
      "score_threshold (%f) and iou_threshold (%f) must be 0 to 1, stats_period_s (%f) 0.1 to "
      "3600.",
      score_threshold_, iou_threshold_, stats_period_s);
    return false;
  }
  if (
    !inference || inference->input_width() <= 0 || inference->input_height() <= 0 ||
    inference->output_shape().size() == 0)
  {
    RCLCPP_ERROR(get_logger(), "No network, or one with no input or no output.");
    return false;
  }
  const OutputShape shape = inference->output_shape();
  if (!class_names_.empty() && class_names_.size() != static_cast<std::size_t>(shape.classes)) {
    RCLCPP_ERROR(
      get_logger(), "class_names has %zu names and the network has %d classes.",
      class_names_.size(), shape.classes);
    return false;
  }
  if (!csv.empty()) {
    timing_csv_.open(csv);
    timing_csv_ << "stamp_s,pre_ms,infer_ms,post_ms,stamp_to_boxes_ms,detections\n";
    if (!timing_csv_) {
      RCLCPP_ERROR(get_logger(), "Cannot open %s.", csv.c_str());
      return false;
    }
  }

  inference_ = std::move(inference);
  publisher_ = create_publisher<vision_msgs::msg::Detection2DArray>("detections", 10);
  // An image that waited behind another is already old.
  rclcpp::QoS qos = rclcpp::SensorDataQoS().keep_last(1);
  if (reliable) {
    qos.reliable();
  }
  subscription_ = create_subscription<sensor_msgs::msg::Image>(
    "image_raw", qos, [this](const sensor_msgs::msg::Image::ConstSharedPtr & image) {
      on_image(*image);
    });
  window_start_ = std::chrono::steady_clock::now();
  // A timer and not the images: a camera that stopped shows as a window with no image.
  timer_ = create_wall_timer(std::chrono::duration<double>(stats_period_s), [this]() {
        report();
  });
  RCLCPP_INFO(
    get_logger(), "Network input %dx%d, %d classes, %d candidates. Score %.2f, IoU %.2f.",
    inference_->input_width(), inference_->input_height(), shape.classes, shape.candidates,
    score_threshold_, iou_threshold_);
  return true;
}

void DetectorNode::on_image(const sensor_msgs::msg::Image & image)
{
  const auto t0 = std::chrono::steady_clock::now();
  const bool bgr = image.encoding == "bgr8";
  const std::size_t row = 3 * static_cast<std::size_t>(image.width);
  Letterbox letterbox;
  // cv::Mat counts in int: the last two terms keep every size it gets inside one.
  if (
    (!bgr && image.encoding != "rgb8") || image.header.stamp.sec < 0 || image.step != row ||
    image.data.size() != row * image.height ||
    image.data.size() > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
    !make_letterbox(
      static_cast<int>(image.width), static_cast<int>(image.height), inference_->input_width(),
      inference_->input_height(), letterbox))
  {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Image skipped: %ux%u, encoding %s, step %u, %zu bytes, stamp %d s.", image.width,
      image.height, image.encoding.c_str(), image.step, image.data.size(), image.header.stamp.sec);
    return;
  }
  // No copy: the matrix reads the bytes of the message.
  const cv::Mat view = cv::Mat(image.data).reshape(3, static_cast<int>(image.height));
  cv::Mat converted;
  if (!bgr) {
    // Into a matrix of its own: written in place, it would change the message.
    cv::cvtColor(view, converted, cv::COLOR_RGB2BGR);
  }
  const bool ready = letterbox_image(bgr ? view : converted, letterbox, input_);
  const auto t1 = std::chrono::steady_clock::now();
  if (!ready || !inference_->infer(input_, output_)) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Run failed: image skipped.");
    return;
  }
  const auto t2 = std::chrono::steady_clock::now();
  // decode() leaves out a candidate with such a value: its box would be missing with no error.
  if (!all_finite(output_)) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000, "Output with a value that is not finite: image skipped.");
    return;
  }
  std::vector<Box> candidates;
  if (!decode(output_, inference_->output_shape(), letterbox, score_threshold_, candidates)) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Output of %zu values is not the size of the network: image skipped.", output_.size());
    return;
  }
  const std::vector<Box> boxes = nms(std::move(candidates), iou_threshold_);
  publisher_->publish(to_msg(image.header, boxes, class_names_));
  const auto t3 = std::chrono::steady_clock::now();

  pre_ms_.push_back(ms_between(t0, t1));
  infer_ms_.push_back(ms_between(t1, t2));
  post_ms_.push_back(ms_between(t2, t3));
  age_ms_.push_back((now() - image.header.stamp).seconds() * 1000.0);
  if (timing_csv_.is_open()) {
    timing_csv_ << image.header.stamp.sec << '.' << std::setw(9) << std::setfill('0')
                << image.header.stamp.nanosec << ',' << pre_ms_.back() << ',' << infer_ms_.back()
                << ',' << post_ms_.back() << ',' << age_ms_.back() << ',' << boxes.size() << '\n';
  }
}

void DetectorNode::report()
{
  const auto now = std::chrono::steady_clock::now();
  const double elapsed = std::chrono::duration<double>(now - window_start_).count();
  ++windows_;
  RCLCPP_INFO(
    get_logger(),
    "window %zu: %.1f fps (%zu frames in %.2f s). ms median/p95: pre %.1f/%.1f, inference "
    "%.1f/%.1f, post %.1f/%.1f, stamp to boxes %.1f/%.1f (max %.1f).",
    windows_, static_cast<double>(pre_ms_.size()) / elapsed, pre_ms_.size(), elapsed,
    percentile(pre_ms_, 50), percentile(pre_ms_, 95), percentile(infer_ms_, 50),
    percentile(infer_ms_, 95), percentile(post_ms_, 50), percentile(post_ms_, 95),
    percentile(age_ms_, 50), percentile(age_ms_, 95), percentile(age_ms_, 100));
  pre_ms_.clear();
  infer_ms_.clear();
  post_ms_.clear();
  age_ms_.clear();
  window_start_ = now;
  // Only the flush says whether the disk took the lines.
  if (timing_csv_.is_open() && !timing_csv_.flush()) {
    RCLCPP_ERROR(get_logger(), "Cannot write the timing file: no more lines go to it.");
    timing_csv_.close();
  }
}

}  // namespace positronic_detector
