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

#ifndef POSITRONIC_DETECTOR__TENSOR_FILE_HPP_
#define POSITRONIC_DETECTOR__TENSOR_FILE_HPP_

#include <string>
#include <vector>

#include "positronic_detector/types.hpp"

namespace positronic_detector
{

/// A network output kept as text, so the repo takes it. Only the candidates whose best score is
/// at or above `min_score` are written; read_tensor() fills the others with zeros.
///
///   # comment lines
///   classes <number of classes>
///   candidates <number of candidates>
///   <candidate> <cx> <cy> <w> <h> <class>:<score> <class>:<score> ...
///
/// Only the scores at or above `min_score` are in a line: the others, a NaN among them, read
/// back as 0.
/// A value that is not finite, when written, gives a file that read_tensor() refuses.
/// False when `output` does not have the size of `shape`, the shape is not positive or the file
/// cannot be written.
bool write_tensor(
  const std::string & path, const std::vector<float> & output, const OutputShape & shape,
  float min_score, const std::string & comment);

/// False when the file cannot be read, a line is not as above, a size is not positive, the
/// sizes ask for more values than a detection network gives, a candidate or a class is past
/// its size or a value is not a finite number. `shape` changes only on true; `output` is not
/// to be used after a false.
bool read_tensor(const std::string & path, std::vector<float> & output, OutputShape & shape);

}  // namespace positronic_detector

#endif  // POSITRONIC_DETECTOR__TENSOR_FILE_HPP_
