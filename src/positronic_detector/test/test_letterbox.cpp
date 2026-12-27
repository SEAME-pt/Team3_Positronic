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
//   Write a GoogleTest suite for letterbox.hpp (issue #271), with no TensorRT and no CUDA.
//   make_letterbox(): a 480x640 camera image in a 320x320 network input is scaled by 0.5 and
//   centred, 40 px from each side; a network input that is not square (256 wide, 320 high);
//   sizes that are not positive are refused. letterbox_image(): the tensor is three planes, red,
//   green and blue, from 0 to 1, with grey (114) around the image; an empty image, an image of
//   another size and an image that is not 8-bit BGR are refused.

#include <gtest/gtest.h>

#include <cstddef>
#include <vector>

#include "opencv2/core.hpp"

#include "positronic_detector/letterbox.hpp"
#include "positronic_detector/types.hpp"

namespace pd = positronic_detector;

namespace
{

pd::Letterbox camera_letterbox()
{
  pd::Letterbox letterbox;
  EXPECT_TRUE(pd::make_letterbox(480, 640, 320, 320, letterbox));
  return letterbox;
}

}  // namespace

TEST(Letterbox, TallImageIsScaledByHeightAndCentred)
{
  const pd::Letterbox lb = camera_letterbox();
  EXPECT_FLOAT_EQ(lb.scale, 0.5F);
  EXPECT_EQ(lb.scaled_width, 240);
  EXPECT_EQ(lb.scaled_height, 320);
  EXPECT_EQ(lb.left, 40);
  EXPECT_EQ(lb.top, 0);
}

TEST(Letterbox, NetworkThatIsNotSquare)
{
  pd::Letterbox lb;
  ASSERT_TRUE(pd::make_letterbox(480, 640, 256, 320, lb));
  EXPECT_FLOAT_EQ(lb.scale, 0.5F);
  EXPECT_EQ(lb.left, 8);
  EXPECT_EQ(lb.top, 0);
}

TEST(Letterbox, RefusesSizesThatAreNotPositive)
{
  pd::Letterbox lb;
  EXPECT_FALSE(pd::make_letterbox(0, 640, 320, 320, lb));
  EXPECT_FALSE(pd::make_letterbox(480, -1, 320, 320, lb));
  EXPECT_FALSE(pd::make_letterbox(480, 640, 0, 320, lb));
}

TEST(Letterbox, ImageBecomesRgbPlanesWithGreyAround)
{
  const pd::Letterbox lb = camera_letterbox();
  const cv::Mat image(640, 480, CV_8UC3, cv::Scalar(255, 0, 51));  // B, G, R
  std::vector<float> tensor;
  ASSERT_TRUE(pd::letterbox_image(image, lb, tensor));
  ASSERT_EQ(tensor.size(), 3U * 320U * 320U);
  const std::size_t plane = 320U * 320U;
  const std::size_t inside = 10U * 320U + 160U;       // row 10, column 160
  const std::size_t outside = 10U * 320U + 5U;        // row 10, column 5: left of the image
  EXPECT_FLOAT_EQ(tensor[inside], 0.2F);              // red
  EXPECT_FLOAT_EQ(tensor[plane + inside], 0.0F);      // green
  EXPECT_FLOAT_EQ(tensor[2 * plane + inside], 1.0F);  // blue
  EXPECT_FLOAT_EQ(tensor[outside], 114.0F / 255.0F);
  EXPECT_FLOAT_EQ(tensor[2 * plane + outside], 114.0F / 255.0F);
}

TEST(Letterbox, RefusesAnImageOfAnotherSizeOrType)
{
  const pd::Letterbox lb = camera_letterbox();
  std::vector<float> tensor;
  EXPECT_FALSE(pd::letterbox_image(cv::Mat(), lb, tensor));
  EXPECT_FALSE(pd::letterbox_image(cv::Mat(480, 640, CV_8UC3), lb, tensor));
  EXPECT_FALSE(pd::letterbox_image(cv::Mat(640, 480, CV_8UC1), lb, tensor));
}
