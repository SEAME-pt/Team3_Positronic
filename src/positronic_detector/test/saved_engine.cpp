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

// AI-generated (Claude, Anthropic).
// Prompt:
//   Write the engine that test_detect_image.py runs detect_image with, in place of TensorRT: the
//   engine file is a network output saved as text (tensor_file.hpp), and every run gives it back.
//   Three names stand for what no such file gives: "nan" and "inf" an output with that value,
//   "failed run" a run that fails.

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "positronic_detector/fake_inference.hpp"
#include "positronic_detector/tensor_file.hpp"
#include "positronic_detector/tensorrt_inference.hpp"
#include "positronic_detector/types.hpp"

namespace positronic_detector
{

// In a build with TensorRT the library has this function too: the program uses this one, its own.
std::unique_ptr<Inference> load_tensorrt_engine(const std::string & path, std::string & error)
{
  std::vector<float> output;
  OutputShape shape;
  if (path == "nan" || path == "inf") {
    shape = {1, 1};
    output = {1.0F, 1.0F, 1.0F, 1.0F, std::stof(path)};
  } else if (path != "failed run" && !read_tensor(path, output, shape)) {
    error = "engine '" + path + "': not a saved output";
    return nullptr;
  }
  // With no output, as for "failed run", every run fails.
  return std::make_unique<FakeInference>(320, 320, shape, std::move(output));
}

}  // namespace positronic_detector
