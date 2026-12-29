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

#include <vector>

#include "positronic_detector/types.hpp"

namespace positronic_detector
{

/// Reads the output of a YOLOv8 detection network, of the shape `shape` (OutputShape).
/// Rows 0 to 3 are the centre x, centre y, width and height of each candidate in pixels of the
/// network input; the rows after them are the score of each class.
/// Keeps the candidates whose best score is at or above `score_threshold`, and gives their boxes
/// in pixels of the camera image, cut at its edges. A candidate with a value that is not finite,
/// or with no area after the cut, is left out.
/// False, with `boxes` empty, when `output` does not have the size of `shape`, or the shape,
/// or the scale or the image size of `letterbox`, is not positive.
bool decode(
  const std::vector<float> & output, const OutputShape & shape, const Letterbox & letterbox,
  float score_threshold, std::vector<Box> & boxes);

}  // namespace positronic_detector

#endif  // POSITRONIC_DETECTOR__DECODE_HPP_
