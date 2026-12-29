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
//   Write a GoogleTest for issue #271 that feeds an output tensor recorded on the Jetson through
//   a fake implementation of the inference interface, then the decode and the NMS, and checks
//   the boxes against the ones the Jetson gave in the same run, within 1 px. The tensor is of
//   the yolov8n engine of #270 (320x320, FP16), kept as text in test/data: Ultralytics' bus.jpg
//   (810x1080: a bus and three people). No TensorRT and no CUDA.

#include <gtest/gtest.h>

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "positronic_detector/decode.hpp"
#include "positronic_detector/fake_inference.hpp"
#include "positronic_detector/letterbox.hpp"
#include "positronic_detector/nms.hpp"
#include "positronic_detector/tensor_file.hpp"
#include "positronic_detector/types.hpp"

namespace pd = positronic_detector;

namespace
{

// The network input and the thresholds of the run on the Jetson.
constexpr int NET_SIZE = 320;
constexpr float SCORE_THRESHOLD = 0.25F;
constexpr float IOU_THRESHOLD = 0.45F;

// The boxes for a recorded tensor of an image of image_width x image_height.
std::vector<pd::Box> boxes_of(const std::string & file, int image_width, int image_height)
{
  std::vector<float> recorded;
  pd::OutputShape shape;
  EXPECT_TRUE(pd::read_tensor(std::string(TEST_DATA_DIR) + "/" + file, recorded, shape));
  EXPECT_EQ(shape.classes, 80);
  EXPECT_EQ(shape.candidates, 2100);
  pd::FakeInference network(NET_SIZE, NET_SIZE, shape, std::move(recorded));
  pd::Letterbox letterbox;
  EXPECT_TRUE(pd::make_letterbox(image_width, image_height, NET_SIZE, NET_SIZE, letterbox));
  std::vector<float> output;
  const std::size_t side = NET_SIZE;
  EXPECT_TRUE(network.infer(std::vector<float>(3 * side * side, 0.0F), output));
  std::vector<pd::Box> candidates;
  EXPECT_TRUE(pd::decode(output, shape, letterbox, SCORE_THRESHOLD, candidates));
  return pd::nms(candidates, IOU_THRESHOLD);
}

void expect_boxes(const std::vector<pd::Box> & boxes, const std::vector<pd::Box> & expected)
{
  ASSERT_EQ(boxes.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {
    SCOPED_TRACE("box " + std::to_string(i));
    EXPECT_NEAR(boxes[i].x1, expected[i].x1, 1.0F);
    EXPECT_NEAR(boxes[i].y1, expected[i].y1, 1.0F);
    EXPECT_NEAR(boxes[i].x2, expected[i].x2, 1.0F);
    EXPECT_NEAR(boxes[i].y2, expected[i].y2, 1.0F);
    EXPECT_NEAR(boxes[i].score, expected[i].score, 0.001F);
    EXPECT_EQ(boxes[i].class_id, expected[i].class_id);
  }
}

}  // namespace

// COCO class 0 is a person and class 5 a bus.
TEST(RecordedTensor, BusImageGivesTheBoxesOfTheJetson)
{
  expect_boxes(
    boxes_of("bus_tensor.txt", 810, 1080),
    {pd::Box{47.83F, 394.88F, 226.81F, 906.19F, 0.847F, 0},
      pd::Box{5.27F, 227.81F, 797.98F, 752.63F, 0.837F, 5},
      pd::Box{219.90F, 402.47F, 347.94F, 853.88F, 0.754F, 0},
      pd::Box{669.94F, 414.28F, 810.00F, 872.44F, 0.690F, 0}});
}
