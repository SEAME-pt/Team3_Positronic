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

#include "positronic_detector/nms.hpp"

#include <algorithm>
#include <vector>

namespace positronic_detector
{

float iou(const Box & a, const Box & b)
{
  const float w = std::min(a.x2, b.x2) - std::max(a.x1, b.x1);
  const float h = std::min(a.y2, b.y2) - std::max(a.y1, b.y1);
  if (w <= 0.0F || h <= 0.0F) {
    return 0.0F;
  }
  const float overlap = w * h;
  const float total = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - overlap;
  return total > 0.0F ? overlap / total : 0.0F;
}

std::vector<Box> nms(std::vector<Box> boxes, float iou_threshold)
{
  std::stable_sort(boxes.begin(), boxes.end(), [](const Box & a, const Box & b) {
      return a.score > b.score;
  });
  std::vector<Box> kept;
  for (const Box & box : boxes) {
    const bool covered =
      std::any_of(kept.begin(), kept.end(), [&box, iou_threshold](const Box & other) {
          return other.class_id == box.class_id && iou(other, box) > iou_threshold;
      });
    if (!covered) {
      kept.push_back(box);
    }
  }
  return kept;
}

}  // namespace positronic_detector
