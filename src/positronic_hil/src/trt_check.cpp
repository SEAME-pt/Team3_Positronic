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

// Loads a serialized TensorRT engine, runs it once on one image and prints the output shape, the
// inference time and the best class score. A check that the nano image reaches the GPU (#270),
// not a detector: no letterbox, no decoding of the boxes.
//
// Usage: trt_check <engine> <image>

#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <chrono>
#include <cstddef>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "opencv2/core.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"

namespace
{

class Logger : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity <= Severity::kWARNING) {
      std::fprintf(stderr, "TensorRT: %s\n", msg);
    }
  }
};

// 0 when a dimension is dynamic (-1): this check needs an engine built for one fixed size.
std::size_t volume(const nvinfer1::Dims & dims)
{
  std::size_t count = dims.nbDims > 0 ? 1 : 0;
  for (int i = 0; i < dims.nbDims; ++i) {
    count *= dims.d[i] > 0 ? static_cast<std::size_t>(dims.d[i]) : 0;
  }
  return count;
}

std::string shape(const nvinfer1::Dims & dims)
{
  std::string text;
  for (int i = 0; i < dims.nbDims; ++i) {
    text += (i == 0 ? "" : "x") + std::to_string(dims.d[i]);
  }
  return text;
}

bool cuda_ok(cudaError_t status, const char * what)
{
  if (status != cudaSuccess) {
    std::fprintf(stderr, "%s: %s\n", what, cudaGetErrorString(status));
    return false;
  }
  return true;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::fprintf(stderr, "usage: trt_check <engine> <image>\n");
    return 2;
  }
  std::ifstream file(argv[1], std::ios::binary);
  const std::vector<char> blob(
    (std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  if (blob.empty()) {
    std::fprintf(stderr, "cannot read the engine %s\n", argv[1]);
    return 1;
  }
  const cv::Mat image = cv::imread(argv[2], cv::IMREAD_COLOR);
  if (image.empty()) {
    std::fprintf(stderr, "cannot read the image %s\n", argv[2]);
    return 1;
  }

  Logger logger;
  const std::unique_ptr<nvinfer1::IRuntime> runtime(nvinfer1::createInferRuntime(logger));
  const std::unique_ptr<nvinfer1::ICudaEngine> engine(
    runtime ? runtime->deserializeCudaEngine(blob.data(), blob.size()) : nullptr);
  if (!engine) {
    std::fprintf(stderr, "cannot deserialize the engine %s\n", argv[1]);
    return 1;
  }
  const std::unique_ptr<nvinfer1::IExecutionContext> context(engine->createExecutionContext());
  if (!context || engine->getNbBindings() != 2 || !engine->bindingIsInput(0)) {
    std::fprintf(stderr, "expected an execution context, one input and one output\n");
    return 1;
  }
  // An Ultralytics export: binding 0 is the image (1x3xHxW, float), binding 1 the output.
  const nvinfer1::Dims in = engine->getBindingDimensions(0);
  const nvinfer1::Dims out = engine->getBindingDimensions(1);
  const bool floats = engine->getBindingDataType(0) == nvinfer1::DataType::kFLOAT &&
    engine->getBindingDataType(1) == nvinfer1::DataType::kFLOAT;
  if (
    !floats || in.nbDims != 4 || in.d[0] != 1 || in.d[1] != 3 || volume(in) == 0 ||
    out.nbDims != 3 || out.d[0] != 1 || out.d[1] <= 4 || volume(out) == 0)
  {
    std::fprintf(
      stderr,
      "expected float bindings, a static 1x3xHxW input and a 1x(4+C)xN output, got "
      "input %s output %s\n",
      shape(in).c_str(), shape(out).c_str());
    return 1;
  }
  const int height = in.d[2];
  const int width = in.d[3];

  // BGR to RGB, 0 to 1, HWC to CHW: one plane per channel, written straight into the input.
  cv::Mat rgb;
  cv::resize(image, rgb, cv::Size(width, height));
  cv::cvtColor(rgb, rgb, cv::COLOR_BGR2RGB);
  rgb.convertTo(rgb, CV_32FC3, 1.0 / 255.0);
  std::vector<float> input(volume(in));
  const std::size_t plane = static_cast<std::size_t>(height) * static_cast<std::size_t>(width);
  std::vector<cv::Mat> planes;
  for (std::size_t c = 0; c < 3; ++c) {
    planes.emplace_back(height, width, CV_32FC1, input.data() + c * plane);
  }
  cv::split(rgb, planes);
  std::vector<float> output(volume(out));

  const std::size_t in_bytes = input.size() * sizeof(float);
  const std::size_t out_bytes = output.size() * sizeof(float);
  void * bindings[2] = {nullptr, nullptr};
  bool ok =
    cuda_ok(cudaMalloc(&bindings[0], in_bytes), "cudaMalloc") &&
    cuda_ok(cudaMalloc(&bindings[1], out_bytes), "cudaMalloc") &&
    cuda_ok(cudaMemcpy(bindings[0], input.data(), in_bytes, cudaMemcpyHostToDevice), "to GPU");
  double ms = 0.0;
  if (ok) {
    const auto start = std::chrono::steady_clock::now();
    ok = context->executeV2(bindings);
    const auto stop = std::chrono::steady_clock::now();
    ms = std::chrono::duration<double, std::milli>(stop - start).count();
    if (!ok) {
      std::fprintf(stderr, "inference failed\n");
    }
  }
  if (ok) {
    ok = cuda_ok(
      cudaMemcpy(output.data(), bindings[1], out_bytes, cudaMemcpyDeviceToHost), "from GPU");
  }
  cudaFree(bindings[0]);
  cudaFree(bindings[1]);
  if (!ok) {
    return 1;
  }

  std::printf("input  %s %s\n", engine->getBindingName(0), shape(in).c_str());
  std::printf("output %s %s\n", engine->getBindingName(1), shape(out).c_str());
  std::printf("inference %.1f ms (one run, the first, so it includes the warm-up)\n", ms);
  // Rows 0 to 3 are the box, rows 4 on the score of each class, one column per candidate.
  const auto candidates = static_cast<std::size_t>(out.d[2]);
  std::size_t best = 4 * candidates;
  for (std::size_t k = best; k < output.size(); ++k) {
    if (output[k] > output[best]) {
      best = k;
    }
  }
  std::printf(
    "best class %zu, score %.3f, candidate %zu\n", best / candidates - 4, output[best],
    best % candidates);
  return 0;
}
