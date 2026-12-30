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

#ifndef POSITRONIC_DETECTOR__TENSORRT_INFERENCE_HPP_
#define POSITRONIC_DETECTOR__TENSORRT_INFERENCE_HPP_

#include <memory>
#include <string>

#include "positronic_detector/inference.hpp"

namespace positronic_detector
{

/// Loads a TensorRT engine file on the GPU: one float input 1x3xHxW and one float output
/// 1x(4+C)xN of fixed sizes, as an Ultralytics YOLOv8 detection export gives. The network has
/// run once when this returns.
/// nullptr, with the file and the reason in `error`, when the file cannot be read, TensorRT
/// refuses it, the input or the output is not as above, or the run fails. The errors and the
/// warnings of TensorRT and CUDA go to the log, throttled.
/// Only in a build that found TensorRT (CMakeLists.txt): in another, a call does not link.
std::unique_ptr<Inference> load_tensorrt_engine(const std::string & path, std::string & error);

}  // namespace positronic_detector

#endif  // POSITRONIC_DETECTOR__TENSORRT_INFERENCE_HPP_
