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

#ifndef POSITRONIC_DETECTOR__INFERENCE_HPP_
#define POSITRONIC_DETECTOR__INFERENCE_HPP_

#include <vector>

#include "positronic_detector/types.hpp"

namespace positronic_detector
{

/// The network: the input that letterbox_image() writes in, an output of the shape
/// output_shape() out. The node knows only this interface, so TensorRT can be replaced with the
/// same topics.
class Inference
{
public:
  Inference() = default;
  virtual ~Inference() = default;
  Inference(const Inference &) = delete;
  Inference & operator=(const Inference &) = delete;
  Inference(Inference &&) = delete;
  Inference & operator=(Inference &&) = delete;

  virtual int input_width() const = 0;
  virtual int input_height() const = 0;
  virtual OutputShape output_shape() const = 0;

  /// Runs the network once; one call at a time. `output` is resized to the size of
  /// output_shape().
  /// False, with `output` not to be used, when `input` does not have 3 * height * width values
  /// or the run failed.
  virtual bool infer(const std::vector<float> & input, std::vector<float> & output) = 0;
};

}  // namespace positronic_detector

#endif  // POSITRONIC_DETECTOR__INFERENCE_HPP_
