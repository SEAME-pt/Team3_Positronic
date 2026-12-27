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

#include "positronic_detector/letterbox.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "opencv2/imgproc.hpp"

namespace positronic_detector
{

bool make_letterbox(
  int image_width, int image_height, int net_width, int net_height, Letterbox & letterbox)
{
  if (image_width <= 0 || image_height <= 0 || net_width <= 0 || net_height <= 0) {
    return false;
  }
  const float scale = std::min(
    static_cast<float>(net_width) / static_cast<float>(image_width),
    static_cast<float>(net_height) / static_cast<float>(image_height));
  letterbox.image_width = image_width;
  letterbox.image_height = image_height;
  letterbox.net_width = net_width;
  letterbox.net_height = net_height;
  letterbox.scale = scale;
  // At least one pixel, and never past the input: rounding can give net + 1 on the tight axis.
  letterbox.scaled_width = std::clamp(
    static_cast<int>(std::lround(static_cast<float>(image_width) * scale)), 1, net_width);
  letterbox.scaled_height = std::clamp(
    static_cast<int>(std::lround(static_cast<float>(image_height) * scale)), 1, net_height);
  letterbox.left = (net_width - letterbox.scaled_width) / 2;
  letterbox.top = (net_height - letterbox.scaled_height) / 2;
  return true;
}

bool letterbox_image(const cv::Mat & bgr, const Letterbox & letterbox, std::vector<float> & tensor)
{
  if (
    bgr.empty() || bgr.type() != CV_8UC3 || bgr.cols != letterbox.image_width ||
    bgr.rows != letterbox.image_height)
  {
    return false;
  }
  cv::Mat scaled;
  cv::resize(
    bgr, scaled, cv::Size(letterbox.scaled_width, letterbox.scaled_height), 0.0, 0.0,
    cv::INTER_LINEAR);
  cv::Mat canvas(letterbox.net_height, letterbox.net_width, CV_8UC3, cv::Scalar(114, 114, 114));
  scaled.copyTo(canvas(
    cv::Rect(letterbox.left, letterbox.top, letterbox.scaled_width, letterbox.scaled_height)));

  const std::size_t plane =
    static_cast<std::size_t>(letterbox.net_height) * static_cast<std::size_t>(letterbox.net_width);
  tensor.resize(3 * plane);
  float * red = tensor.data();
  float * green = tensor.data() + plane;
  float * blue = tensor.data() + 2 * plane;
  const float to_unit = 1.0F / 255.0F;
  for (int row = 0; row < canvas.rows; ++row) {
    const unsigned char * pixel = canvas.ptr<unsigned char>(row);
    for (int col = 0; col < canvas.cols; ++col) {
      *blue++ = static_cast<float>(pixel[0]) * to_unit;
      *green++ = static_cast<float>(pixel[1]) * to_unit;
      *red++ = static_cast<float>(pixel[2]) * to_unit;
      pixel += 3;
    }
  }
  return true;
}

}  // namespace positronic_detector
