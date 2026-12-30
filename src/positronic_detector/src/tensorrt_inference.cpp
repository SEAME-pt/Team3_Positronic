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

#include "positronic_detector/tensorrt_inference.hpp"

#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <array>
#include <cstddef>
#include <fstream>
#include <iterator>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "positronic_detector/types.hpp"

namespace positronic_detector
{

namespace
{

// For the _THROTTLE macros: a GPU that stopped working fails again for each image.
rclcpp::Clock & log_clock()
{
  static rclcpp::Clock clock(RCL_STEADY_TIME);
  return clock;
}

class Logger : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity <= Severity::kERROR) {
      RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("detector"), log_clock(), 5000, "TensorRT: %s", msg);
    } else if (severity == Severity::kWARNING) {
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("detector"), log_clock(), 5000, "TensorRT: %s", msg);
    }
  }
};

// False when the CUDA call `what` failed. The reason goes to the log, throttled.
bool cuda_ok(cudaError_t status, const char * what)
{
  if (status != cudaSuccess) {
    RCLCPP_ERROR_THROTTLE(
      rclcpp::get_logger("detector"), log_clock(), 5000, "%s: %s", what,
      cudaGetErrorString(status));
    return false;
  }
  return true;
}

struct GpuFree
{
  void operator()(void * memory) const
  {
    cuda_ok(cudaFree(memory), "cudaFree");
  }
};
using GpuMemory = std::unique_ptr<void, GpuFree>;

// Room for `count` floats on the GPU, or nullptr.
GpuMemory allocate(std::size_t count)
{
  void * memory = nullptr;
  const bool ok = cuda_ok(cudaMalloc(&memory, count * sizeof(float)), "cudaMalloc");
  return GpuMemory(ok ? memory : nullptr);
}

std::string to_text(const nvinfer1::Dims & dims)
{
  std::string text;
  for (int i = 0; i < dims.nbDims; ++i) {
    text += (i == 0 ? "" : "x") + std::to_string(*std::next(dims.d, i));
  }
  return text;
}

class TensorRtInference : public Inference
{
public:
  // Call once, before the others. False with the reason in `error`.
  bool load(const std::string & path, std::string & error);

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
  // Destroyed from the last to the first: each one uses those above it until its end.
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
  GpuMemory gpu_input_;
  GpuMemory gpu_output_;
  int width_{0};
  int height_{0};
  std::size_t input_size_{0};
  OutputShape shape_;
};

bool TensorRtInference::load(const std::string & path, std::string & error)
{
  // On a read error, as when the path is a folder, operator<< fails and stream iterators throw.
  const std::ifstream file(path, std::ios::binary);
  std::ostringstream content;
  if (!(content << file.rdbuf())) {
    error = "the file cannot be read or is empty";
    return false;
  }
  const std::string blob = content.str();
  // Static: TensorRT wants the same logger for every runtime of a process.
  static Logger logger;
  runtime_.reset(nvinfer1::createInferRuntime(logger));
  engine_.reset(runtime_ ? runtime_->deserializeCudaEngine(blob.data(), blob.size()) : nullptr);
  context_.reset(engine_ ? engine_->createExecutionContext() : nullptr);
  if (!context_) {
    error = "TensorRT cannot load it";
    return false;
  }
  if (engine_->getNbBindings() != 2 || !engine_->bindingIsInput(0) || engine_->bindingIsInput(1)) {
    error = "it does not have one input and one output";
    return false;
  }
  const nvinfer1::Dims in = engine_->getBindingDimensions(0);
  const nvinfer1::Dims out = engine_->getBindingDimensions(1);
  const bool floats = engine_->getBindingDataType(0) == nvinfer1::DataType::kFLOAT &&
    engine_->getBindingDataType(1) == nvinfer1::DataType::kFLOAT;
  if (
    !floats || in.nbDims != 4 || in.d[0] != 1 || in.d[1] != 3 || in.d[2] <= 0 || in.d[3] <= 0 ||
    out.nbDims != 3 || out.d[0] != 1 || out.d[1] <= 4 || out.d[2] <= 0)
  {
    error = "it must take 1x3xHxW floats and give 1x(4+C)xN floats, and it has " + to_text(in) +
      " and " + to_text(out) + (floats ? "" : ", not both 32-bit floats");
    return false;
  }
  height_ = in.d[2];
  width_ = in.d[3];
  input_size_ = 3U * static_cast<std::size_t>(height_) * static_cast<std::size_t>(width_);
  shape_ = {out.d[1] - 4, out.d[2]};
  gpu_input_ = allocate(input_size_);
  gpu_output_ = allocate(shape_.size());
  // The first run takes about 1.5 s on the Jetson Nano: here it does not delay an image.
  std::vector<float> output;
  if (!gpu_input_ || !gpu_output_ || !infer(std::vector<float>(input_size_), output)) {
    error = "it does not run on the GPU";
    return false;
  }
  return true;
}

bool TensorRtInference::infer(const std::vector<float> & input, std::vector<float> & output)
{
  if (input.size() != input_size_) {
    return false;
  }
  output.resize(shape_.size());
  std::array<void *, 2> bindings{gpu_input_.get(), gpu_output_.get()};
  const cudaError_t sent =
    cudaMemcpy(bindings[0], input.data(), input.size() * sizeof(float), cudaMemcpyHostToDevice);
  if (!cuda_ok(sent, "cudaMemcpy to the GPU") || !context_->executeV2(bindings.data())) {
    return false;
  }
  const cudaError_t received =
    cudaMemcpy(output.data(), bindings[1], output.size() * sizeof(float), cudaMemcpyDeviceToHost);
  return cuda_ok(received, "cudaMemcpy from the GPU");
}

}  // namespace

std::unique_ptr<Inference> load_tensorrt_engine(const std::string & path, std::string & error)
{
  auto network = std::make_unique<TensorRtInference>();
  if (!network->load(path, error)) {
    error = "engine '" + path + "': " + error;
    return nullptr;
  }
  return network;
}

}  // namespace positronic_detector
