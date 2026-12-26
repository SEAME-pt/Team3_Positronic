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
//   it was built with, and refuses an input that is not 3 x height x width values.

#include <gtest/gtest.h>

#include <vector>

#include "positronic_detector/fake_inference.hpp"
#include "positronic_detector/types.hpp"

namespace pd = positronic_detector;

TEST(FakeInference, GivesItsOutputAndRefusesAWrongInput)
{
  pd::FakeInference fake(4, 2, pd::OutputShape{2, 3}, std::vector<float>(18, 0.5F));
  std::vector<float> output;
  EXPECT_TRUE(fake.infer(std::vector<float>(24, 0.0F), output));
  EXPECT_EQ(output.size(), 18U);
  EXPECT_FALSE(fake.infer(std::vector<float>(23, 0.0F), output));
}
