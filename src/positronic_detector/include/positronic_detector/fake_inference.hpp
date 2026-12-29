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

#ifndef POSITRONIC_DETECTOR__FAKE_INFERENCE_HPP_
#define POSITRONIC_DETECTOR__FAKE_INFERENCE_HPP_

#include <vector>

#include "positronic_detector/inference.hpp"

namespace positronic_detector
{

/// An Inference with no network: it gives back the output it was built with, whatever the input.
/// For the tests and for runs with no GPU.
class FakeInference : public Inference
{
public:
  /// `width`, `height` and `shape` must be positive and `output` have the size of `shape`, or
  /// infer() fails.
  FakeInference(int width, int height, OutputShape shape, std::vector<float> output);

  int input_width() const override
  {
    return width_;
  }
  int input_height() const override
  {
    return height_;
  }
  OutputShape output_shape() const override
  {
    return shape_;
  }
  bool infer(const std::vector<float> & input, std::vector<float> & output) override;

private:
  int width_;
  int height_;
  OutputShape shape_;
  std::vector<float> output_;
};

}  // namespace positronic_detector

#endif  // POSITRONIC_DETECTOR__FAKE_INFERENCE_HPP_
