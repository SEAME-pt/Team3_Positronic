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

#ifndef POSITRONIC_DETECTOR__DECODE_HPP_
#define POSITRONIC_DETECTOR__DECODE_HPP_

#include <cstddef>
#include <vector>

#include "positronic_detector/types.hpp"

namespace positronic_detector
{

// Reads the output of a YOLOv8 detection network: (4 + classes) rows of `candidates` values.
// Rows 0 to 3 are the centre x, centre y, width and height of each candidate in pixels of the
// network input; the rows after them are the score of each class.
// Keeps the candidates whose best score is at or above `score_threshold`, and gives their boxes
// in pixels of the camera image, cut at its edges. A candidate with a value that is not finite,
// or with no area after the cut, is left out.
// False, with `boxes` empty, when `size` is not (4 + classes) * candidates or the shape is not
// positive.
bool decode(
  const float * output, std::size_t size, const OutputShape & shape, const Letterbox & letterbox,
  float score_threshold, std::vector<Box> & boxes);

}  // namespace positronic_detector

#endif  // POSITRONIC_DETECTOR__DECODE_HPP_
