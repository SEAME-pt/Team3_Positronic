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

#include "positronic_detector/decode.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace positronic_detector
{

bool decode(
  const std::vector<float> & output, const OutputShape & shape, const Letterbox & letterbox,
  float score_threshold, std::vector<Box> & boxes)
{
  boxes.clear();
  // Negated comparison so that a NaN scale is refused too.
  if (
    shape.size() == 0 || output.size() != shape.size() || !(letterbox.scale > 0.0F) ||
    letterbox.image_width <= 0 || letterbox.image_height <= 0)
  {
    return false;
  }
  const auto classes = static_cast<std::size_t>(shape.classes);
  const auto candidates = static_cast<std::size_t>(shape.candidates);
  const auto width = static_cast<float>(letterbox.image_width);
  const auto height = static_cast<float>(letterbox.image_height);
  const auto left = static_cast<float>(letterbox.left);
  const auto top = static_cast<float>(letterbox.top);

  for (std::size_t k = 0; k < candidates; ++k) {
    int best_class = -1;
    float best_score = 0.0F;
    for (std::size_t c = 0; c < classes; ++c) {
      const float score = output[(4 + c) * candidates + k];
      if (best_class < 0 ? score >= score_threshold : score > best_score) {
        best_class = static_cast<int>(c);
        best_score = score;
      }
    }
    if (best_class < 0) {
      continue;
    }
    // Checked here and not in the loop above: few candidates get this far.
    bool finite = true;
    for (std::size_t row = 0; row < 4 + classes; ++row) {
      finite = finite && std::isfinite(output[row * candidates + k]);
    }
    if (!finite) {
      continue;
    }
    const float cx = output[k];
    const float cy = output[candidates + k];
    const float w = output[2 * candidates + k];
    const float h = output[3 * candidates + k];
    Box box;
    box.x1 = std::clamp((cx - 0.5F * w - left) / letterbox.scale, 0.0F, width);
    box.y1 = std::clamp((cy - 0.5F * h - top) / letterbox.scale, 0.0F, height);
    box.x2 = std::clamp((cx + 0.5F * w - left) / letterbox.scale, 0.0F, width);
    box.y2 = std::clamp((cy + 0.5F * h - top) / letterbox.scale, 0.0F, height);
    if (box.x2 <= box.x1 || box.y2 <= box.y1) {
      continue;
    }
    box.score = best_score;
    box.class_id = best_class;
    boxes.push_back(box);
  }
  return true;
}

}  // namespace positronic_detector
