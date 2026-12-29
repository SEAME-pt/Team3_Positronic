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
//   centred, 40 px from each side; a wide image (640x480) has its 40 px at the top instead; a
//   network input that is not square (256 wide, 320 high); half a pixel is rounded up; a very
//   thin image keeps one pixel, wide or tall; each size at zero and under it is refused.
//   letterbox_image(): the tensor is three planes, red, green and blue, from 0 to 1, with grey
//   (114) around the image, checked at the first and the last pixel of the image and at the
//   grey pixel next to each, with an image of two colours so that a flip shows, for a tall
//   image and for a wide image in a network input that is not square; a pixel of the scaled
//   image is the mean of the two it comes from; an empty image, an image with one row or one
//   column more, an image that is not 8-bit BGR and a letterbox whose scaled image is empty or
//   does not fit in its network input are refused.

#include <gtest/gtest.h>

#include <cstddef>
#include <vector>

#include "opencv2/core.hpp"

#include "positronic_detector/letterbox.hpp"
#include "positronic_detector/types.hpp"

namespace pd = positronic_detector;

namespace
{

constexpr float GREY = 114.0F / 255.0F;

pd::Letterbox camera_letterbox()
{
  pd::Letterbox letterbox;
  EXPECT_TRUE(pd::make_letterbox(480, 640, 320, 320, letterbox));
  return letterbox;
}

// Checks the red, green and blue of the tensor at (row, col) of a network input 320 wide.
void expect_pixel(
  const std::vector<float> & tensor, std::size_t row, std::size_t col, float red, float green,
  float blue)
{
  const std::size_t plane = tensor.size() / 3;
  const std::size_t at = row * 320 + col;
  EXPECT_FLOAT_EQ(tensor[at], red);
  EXPECT_FLOAT_EQ(tensor[plane + at], green);
  EXPECT_FLOAT_EQ(tensor[2 * plane + at], blue);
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

TEST(Letterbox, WideImageIsScaledByWidthAndCentred)
{
  pd::Letterbox lb;
  ASSERT_TRUE(pd::make_letterbox(640, 480, 320, 320, lb));
  EXPECT_FLOAT_EQ(lb.scale, 0.5F);
  EXPECT_EQ(lb.scaled_width, 320);
  EXPECT_EQ(lb.scaled_height, 240);
  EXPECT_EQ(lb.left, 0);
  EXPECT_EQ(lb.top, 40);
}

TEST(Letterbox, NetworkThatIsNotSquare)
{
  pd::Letterbox lb;
  ASSERT_TRUE(pd::make_letterbox(480, 640, 256, 320, lb));
  EXPECT_FLOAT_EQ(lb.scale, 0.5F);
  EXPECT_EQ(lb.left, 8);
  EXPECT_EQ(lb.top, 0);
}

TEST(Letterbox, HalfAPixelIsRoundedUp)
{
  pd::Letterbox lb;
  ASSERT_TRUE(pd::make_letterbox(640, 425, 320, 320, lb));
  EXPECT_EQ(lb.scaled_height, 213);  // 212.5
  EXPECT_EQ(lb.top, 53);
}

TEST(Letterbox, VeryThinImageKeepsOnePixel)
{
  pd::Letterbox lb;
  ASSERT_TRUE(pd::make_letterbox(4096, 1, 320, 320, lb));
  EXPECT_EQ(lb.scaled_width, 320);
  EXPECT_EQ(lb.scaled_height, 1);
  EXPECT_EQ(lb.top, 159);
  ASSERT_TRUE(pd::make_letterbox(1, 4096, 320, 320, lb));
  EXPECT_EQ(lb.scaled_width, 1);
  EXPECT_EQ(lb.scaled_height, 320);
  EXPECT_EQ(lb.left, 159);
}

TEST(Letterbox, RefusesSizesThatAreNotPositive)
{
  pd::Letterbox lb;
  for (const int bad : {0, -1}) {
    EXPECT_FALSE(pd::make_letterbox(bad, 640, 320, 320, lb));
    EXPECT_FALSE(pd::make_letterbox(480, bad, 320, 320, lb));
    EXPECT_FALSE(pd::make_letterbox(480, 640, bad, 320, lb));
    EXPECT_FALSE(pd::make_letterbox(480, 640, 320, bad, lb));
  }
}

TEST(Letterbox, TallImageBecomesRgbPlanesWithGreyAtTheSides)
{
  // B, G, R: the left half of the image in one colour, the right half in another.
  cv::Mat image(640, 480, CV_8UC3, cv::Scalar(255, 0, 51));
  image.colRange(240, 480).setTo(cv::Scalar(0, 255, 102));
  std::vector<float> tensor;
  ASSERT_TRUE(pd::letterbox_image(image, camera_letterbox(), tensor));
  ASSERT_EQ(tensor.size(), 3U * 320U * 320U);
  for (const std::size_t row : {0U, 160U, 319U}) {
    expect_pixel(tensor, row, 39, GREY, GREY, GREY);
    expect_pixel(tensor, row, 40, 0.2F, 0.0F, 1.0F);
    expect_pixel(tensor, row, 100, 0.2F, 0.0F, 1.0F);
    expect_pixel(tensor, row, 220, 0.4F, 1.0F, 0.0F);
    expect_pixel(tensor, row, 279, 0.4F, 1.0F, 0.0F);
    expect_pixel(tensor, row, 280, GREY, GREY, GREY);
  }
}

TEST(Letterbox, WideImageInANetworkThatIsNotSquareHasGreyAboveAndBelow)
{
  // 640x480 in 320 wide, 256 high: scaled by 0.5 to 320x240, 8 rows of grey above and below.
  pd::Letterbox lb;
  ASSERT_TRUE(pd::make_letterbox(640, 480, 320, 256, lb));
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(255, 0, 51));
  image.rowRange(240, 480).setTo(cv::Scalar(0, 255, 102));  // the bottom half
  std::vector<float> tensor;
  ASSERT_TRUE(pd::letterbox_image(image, lb, tensor));
  ASSERT_EQ(tensor.size(), 3U * 256U * 320U);
  for (const std::size_t col : {0U, 160U, 319U}) {
    expect_pixel(tensor, 7, col, GREY, GREY, GREY);
    expect_pixel(tensor, 8, col, 0.2F, 0.0F, 1.0F);
    expect_pixel(tensor, 68, col, 0.2F, 0.0F, 1.0F);
    expect_pixel(tensor, 188, col, 0.4F, 1.0F, 0.0F);
    expect_pixel(tensor, 247, col, 0.4F, 1.0F, 0.0F);
    expect_pixel(tensor, 248, col, GREY, GREY, GREY);
  }
}

TEST(Letterbox, ScaledPixelIsTheMeanOfTheTwoItComesFrom)
{
  // Columns of 0 and of 200 in turn: at half the size, each pixel is one of each.
  cv::Mat image(640, 480, CV_8UC3, cv::Scalar(0, 0, 0));
  for (int col = 1; col < 480; col += 2) {
    image.col(col).setTo(cv::Scalar(200, 200, 200));
  }
  std::vector<float> tensor;
  ASSERT_TRUE(pd::letterbox_image(image, camera_letterbox(), tensor));
  for (const std::size_t col : {40U, 160U, 279U}) {
    expect_pixel(tensor, 160, col, 100.0F / 255.0F, 100.0F / 255.0F, 100.0F / 255.0F);
  }
}

TEST(Letterbox, RefusesAnImageOfAnotherSizeOrType)
{
  const pd::Letterbox lb = camera_letterbox();
  std::vector<float> tensor;
  EXPECT_FALSE(pd::letterbox_image(cv::Mat(), lb, tensor));
  EXPECT_FALSE(pd::letterbox_image(cv::Mat(641, 480, CV_8UC3), lb, tensor));  // one row more
  EXPECT_FALSE(pd::letterbox_image(cv::Mat(640, 481, CV_8UC3), lb, tensor));  // one column more
  EXPECT_FALSE(pd::letterbox_image(cv::Mat(640, 480, CV_8UC1), lb, tensor));
}

TEST(Letterbox, RefusesALetterboxThatDoesNotFitInItsNetwork)
{
  const cv::Mat image(640, 480, CV_8UC3, cv::Scalar(0, 0, 0));
  std::vector<float> tensor;
  ASSERT_TRUE(pd::letterbox_image(image, camera_letterbox(), tensor));
  pd::Letterbox lb = camera_letterbox();
  lb.left = 81;  // one pixel past the right edge
  EXPECT_FALSE(pd::letterbox_image(image, lb, tensor));
  lb = camera_letterbox();
  lb.top = -1;
  EXPECT_FALSE(pd::letterbox_image(image, lb, tensor));
  lb = camera_letterbox();
  lb.scaled_height = 0;
  EXPECT_FALSE(pd::letterbox_image(image, lb, tensor));
  lb = camera_letterbox();
  lb.net_width = 0;
  EXPECT_FALSE(pd::letterbox_image(image, lb, tensor));
  lb = camera_letterbox();
  lb.left = 0;
  lb.scaled_width = 0;
  lb.scaled_height = 0;  // an empty image at the corner fits everywhere
  EXPECT_FALSE(pd::letterbox_image(image, lb, tensor));
}
