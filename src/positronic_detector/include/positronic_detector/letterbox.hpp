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

#ifndef POSITRONIC_DETECTOR__LETTERBOX_HPP_
#define POSITRONIC_DETECTOR__LETTERBOX_HPP_

#include <vector>

#include "opencv2/core.hpp"

#include "positronic_detector/types.hpp"

namespace positronic_detector
{

/// The scale and the offsets that fit the image in the network input, keeping its proportions.
/// False when a size is not positive.
bool make_letterbox(
  int image_width, int image_height, int net_width, int net_height, Letterbox & letterbox);

/// Writes the network input for a BGR image: RGB, 0 to 1, one plane per channel (CHW), grey
/// around the scaled image. `tensor` is resized to 3 * net_height * net_width.
/// False when the image is empty, is not 8-bit BGR or does not have the size of `letterbox`, or
/// when the scaled image of `letterbox` does not fit in its network input.
bool letterbox_image(const cv::Mat & bgr, const Letterbox & letterbox, std::vector<float> & tensor);

}  // namespace positronic_detector

#endif  // POSITRONIC_DETECTOR__LETTERBOX_HPP_
