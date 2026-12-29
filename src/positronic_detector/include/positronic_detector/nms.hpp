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

#ifndef POSITRONIC_DETECTOR__NMS_HPP_
#define POSITRONIC_DETECTOR__NMS_HPP_

#include <vector>

#include "positronic_detector/types.hpp"

namespace positronic_detector
{

/// Area of the overlap of two boxes over the area of their union, 0 to 1. 0 when they do not touch.
float iou(const Box & a, const Box & b);

/// Non-maximum suppression per class: from the highest score down, a box is kept unless a kept
/// box of the same class overlaps it by more than `iou_threshold`. The result is sorted by score,
/// highest first; equal scores keep the order they came in. The scores must be finite, as
/// decode() gives them.
std::vector<Box> nms(std::vector<Box> boxes, float iou_threshold);

}  // namespace positronic_detector

#endif  // POSITRONIC_DETECTOR__NMS_HPP_
