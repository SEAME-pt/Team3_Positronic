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

#ifndef POSITRONIC_DETECTOR__TYPES_HPP_
#define POSITRONIC_DETECTOR__TYPES_HPP_

#include <cstddef>

namespace positronic_detector
{

/// A box in pixels of the camera image: (x1, y1) the top left corner, (x2, y2) the bottom right.
struct Box
{
  float x1{0.0F};
  float y1{0.0F};
  float x2{0.0F};
  float y2{0.0F};
  float score{0.0F};
  int class_id{0};
};

/// How an image of image_width x image_height fits in the network input of net_width x
/// net_height: scaled by `scale` (same on both axes), then moved by (left, top) pixels.
struct Letterbox
{
  int image_width{0};
  int image_height{0};
  int net_width{0};
  int net_height{0};
  float scale{0.0F};
  int scaled_width{0};
  int scaled_height{0};
  int left{0};
  int top{0};
};

/// The shape of the output of the network: (4 + classes) rows of `candidates` values, one row
/// after the other.
struct OutputShape
{
  int classes{0};
  int candidates{0};

  /// How many values the output has. 0 when the shape is not positive.
  std::size_t size() const
  {
    if (classes <= 0 || candidates <= 0) {
      return 0;
    }
    return (4 + static_cast<std::size_t>(classes)) * static_cast<std::size_t>(candidates);
  }
};

}  // namespace positronic_detector

#endif  // POSITRONIC_DETECTOR__TYPES_HPP_
