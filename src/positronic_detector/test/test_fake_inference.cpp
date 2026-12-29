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
//   Write a GoogleTest suite for fake_inference.hpp (issue #271). The fake gives back the output
//   it was built with, value by value, and refuses an input that is not 3 x height x width
//   values, an output that does not have the size of its shape, and sizes that are not positive.

#include <gtest/gtest.h>

#include <cstddef>
#include <vector>

#include "positronic_detector/fake_inference.hpp"
#include "positronic_detector/types.hpp"

namespace pd = positronic_detector;

TEST(FakeInference, GivesItsOutputAndRefusesAWrongInput)
{
  std::vector<float> recorded(18);
  for (std::size_t i = 0; i < recorded.size(); ++i) {
    recorded[i] = static_cast<float>(i);
  }
  pd::FakeInference fake(4, 2, pd::OutputShape{2, 3}, recorded);
  EXPECT_EQ(fake.input_width(), 4);
  EXPECT_EQ(fake.input_height(), 2);
  EXPECT_EQ(fake.output_shape().size(), 18U);
  std::vector<float> output{7.0F};
  EXPECT_TRUE(fake.infer(std::vector<float>(24, 0.0F), output));
  EXPECT_EQ(output, recorded);
  EXPECT_FALSE(fake.infer(std::vector<float>(23, 0.0F), output));
  EXPECT_FALSE(fake.infer(std::vector<float>(25, 0.0F), output));
  EXPECT_FALSE(fake.infer({}, output));
}

TEST(FakeInference, RefusesAnOutputOfTheWrongSizeAndSizesThatAreNotPositive)
{
  const std::vector<float> input(24, 0.0F);
  std::vector<float> output;
  EXPECT_FALSE(
    pd::FakeInference(4, 2, pd::OutputShape{2, 3}, std::vector<float>(17)).infer(input, output));
  EXPECT_FALSE(pd::FakeInference(4, 2, pd::OutputShape{0, 3}, {}).infer(input, output));
  EXPECT_FALSE(
    pd::FakeInference(0, 2, pd::OutputShape{2, 3}, std::vector<float>(18)).infer({}, output));
  EXPECT_FALSE(
    pd::FakeInference(4, 0, pd::OutputShape{2, 3}, std::vector<float>(18)).infer({}, output));
}
