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

#include "positronic_detector/fake_inference.hpp"

#include <cstddef>
#include <utility>
#include <vector>

namespace positronic_detector
{

FakeInference::FakeInference(int width, int height, OutputShape shape, std::vector<float> output)
: width_(width),
  height_(height),
  shape_(shape),
  output_(std::move(output))
{
}

bool FakeInference::infer(const std::vector<float> & input, std::vector<float> & output)
{
  if (width_ <= 0 || height_ <= 0 || shape_.classes <= 0 || shape_.candidates <= 0) {
    return false;
  }
  const std::size_t in_size =
    3U * static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);
  const std::size_t out_size =
    (4U + static_cast<std::size_t>(shape_.classes)) * static_cast<std::size_t>(shape_.candidates);
  if (input.size() != in_size || output_.size() != out_size) {
    return false;
  }
  output = output_;
  return true;
}

}  // namespace positronic_detector
