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
//   Write a GoogleTest suite for tensor_file.hpp (issue #271): the text file that keeps a
//   network output recorded on the Jetson. A tensor written and read back has the same floats
//   to the last digit, the candidates and the scores under min_score read back as 0, and the
//   comment lines are skipped. write_tensor() refuses a tensor that does not have the size of
//   its shape, and a folder that does not exist. read_tensor() refuses a missing file, a file
//   with no sizes, and a line with a candidate or a class out of range or with a broken score.

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "positronic_detector/tensor_file.hpp"
#include "positronic_detector/types.hpp"

namespace pd = positronic_detector;

namespace
{

std::string temp_file()
{
  return testing::TempDir() + "positronic_detector_tensor.txt";
}

// What read_tensor() says about a file with this text.
bool reads(const std::string & text)
{
  const std::string path = temp_file();
  std::ofstream(path) << text;
  std::vector<float> output;
  pd::OutputShape shape;
  const bool ok = pd::read_tensor(path, output, shape);
  std::remove(path.c_str());
  return ok;
}

}  // namespace

TEST(TensorFile, WrittenAndReadBackIsTheSameTensor)
{
  // 2 classes, 4 candidates: rows cx, cy, w, h, score of class 0, score of class 1.
  const pd::OutputShape shape{2, 4};
  std::vector<float> output(6 * 4, 0.0F);
  output[1] = 160.0F;
  output[4 + 1] = 100.0F;
  output[8 + 1] = 40.0F;
  output[12 + 1] = 20.0F;
  output[16 + 1] = 0.1F;
  output[20 + 1] = 0.9F;
  output[3] = 160.5F;
  output[4 + 3] = 200.25F;
  output[8 + 3] = 40.125F;
  output[12 + 3] = 20.0F;
  output[16 + 3] = 0.33333334F;
  output[20 + 3] = 0.01F;
  const std::string path = temp_file();
  ASSERT_TRUE(pd::write_tensor(path, output, shape, 0.05F, "two\nlines"));

  std::vector<float> back;
  pd::OutputShape back_shape;
  ASSERT_TRUE(pd::read_tensor(path, back, back_shape));
  std::remove(path.c_str());
  EXPECT_EQ(back_shape.classes, 2);
  EXPECT_EQ(back_shape.candidates, 4);
  ASSERT_EQ(back.size(), output.size());
  output[20 + 3] = 0.0F;  // 0.01 is under min_score: left out, so it reads back as 0
  for (std::size_t i = 0; i < output.size(); ++i) {
    EXPECT_EQ(back[i], output[i]) << "value " << i;
  }
}

TEST(TensorFile, WriteRefusesAWrongSizeAndAMissingFolder)
{
  const std::vector<float> output(6 * 4, 0.0F);
  EXPECT_FALSE(pd::write_tensor(temp_file(), output, pd::OutputShape{2, 5}, 0.05F, ""));
  EXPECT_FALSE(pd::write_tensor(temp_file(), output, pd::OutputShape{0, 4}, 0.05F, ""));
  EXPECT_FALSE(pd::write_tensor(
    testing::TempDir() + "no_such_folder/tensor.txt", output, pd::OutputShape{2, 4}, 0.05F, ""));
}

TEST(TensorFile, ReadRefusesAMissingFileAndBrokenLines)
{
  std::vector<float> output;
  pd::OutputShape shape;
  EXPECT_FALSE(pd::read_tensor(testing::TempDir() + "no_such_tensor.txt", output, shape));
  EXPECT_TRUE(reads("# a comment\nclasses 2\ncandidates 4\n1 160 100 40 20 1:0.9\n"));
  EXPECT_FALSE(reads("# only a comment\n"));
  EXPECT_FALSE(reads("classes 2\n"));
  EXPECT_FALSE(reads("classes 2\ncandidates 0\n"));
  EXPECT_FALSE(reads("classes 2\ncandidates 4\n4 160 100 40 20 1:0.9\n"));   // candidate 4 of 4
  EXPECT_FALSE(reads("classes 2\ncandidates 4\n1 160 100 40 20 2:0.9\n"));   // class 2 of 2
  EXPECT_FALSE(reads("classes 2\ncandidates 4\n1 160 100 40\n"));            // no height
  EXPECT_FALSE(reads("classes 2\ncandidates 4\n1 160 100 40 20 1=0.9\n"));   // no colon
  EXPECT_FALSE(reads("classes 2\ncandidates 4\n1 160 100 40 20 1:high\n"));  // not a number
}
