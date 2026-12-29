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
//   to the last digit, with a box value and a score that need all nine digits, into a vector
//   that was not empty; a candidate with every score under min_score reads back as zeros, box
//   included; a score exactly at min_score is kept, and one under it or a NaN reads back as 0;
//   the comment lines are skipped; a file with Windows line ends is taken; the shape changes
//   only when the file is taken.
//   write_tensor() refuses a tensor that does not have the size of its shape, a shape that is
//   not positive, a folder that does not exist and a disk that is full. read_tensor() refuses a
//   missing file; a file with no sizes, with the sizes in the wrong order, or with a size that
//   is zero, negative, followed by text or too large, with the largest output it takes and one
//   candidate more; and a line with a candidate or a class out of range, a missing value, a
//   broken score, a value that is not finite, or text, a lone sign or a class that no integer
//   holds after a score.

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdio>
#include <fstream>
#include <limits>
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
  EXPECT_EQ(ok, shape.classes != 0);  // the shape changes only when the file is taken
  return ok;
}

}  // namespace

TEST(TensorFile, WrittenAndReadBackIsTheSameTensor)
{
  const pd::OutputShape shape{2, 4};
  const float nan = std::numeric_limits<float>::quiet_NaN();
  // One column per candidate. Candidate 0 has no score at min_score, so it is not written.
  const std::vector<float> output{50.0F, 160.0F, 160.5F, 1000.00006F,         // cx
    60.0F, 100.0F, 200.25F, 0.1F,                                             // cy
    70.0F, 40.0F, 40.125F, 1e-7F,                                             // w
    80.0F, 20.0F, 20.0F, 319.99997F,                                          // h
    0.01F, 0.100000024F, 0.05F, 0.33333334F,                                  // score of class 0
    0.04F, 0.9F, nan, 0.01F};                                                 // score of class 1
  // Candidate 0, then the NaN and the 0.01 of class 1.
  std::vector<float> expected = output;
  for (const std::size_t i : {0U, 4U, 8U, 12U, 16U, 20U, 22U, 23U}) {
    expected[i] = 0.0F;
  }
  const std::string path = temp_file();
  ASSERT_TRUE(pd::write_tensor(path, output, shape, 0.05F, "two\nlines"));

  std::vector<float> back{7.0F};
  pd::OutputShape back_shape;
  ASSERT_TRUE(pd::read_tensor(path, back, back_shape));
  std::remove(path.c_str());
  EXPECT_EQ(back_shape.classes, 2);
  EXPECT_EQ(back_shape.candidates, 4);
  EXPECT_EQ(back, expected);
}

TEST(TensorFile, WriteRefusesAWrongSizeAFolderThatIsNotThereAndAFullDisk)
{
  const pd::OutputShape shape{2, 4};
  const std::vector<float> output(shape.size(), 0.5F);
  EXPECT_FALSE(pd::write_tensor(temp_file(), output, pd::OutputShape{2, 5}, 0.05F, ""));
  EXPECT_FALSE(pd::write_tensor(temp_file(), output, pd::OutputShape{0, 4}, 0.05F, ""));
  EXPECT_FALSE(pd::write_tensor(temp_file(), {}, pd::OutputShape{2, -4}, 0.05F, ""));
  EXPECT_FALSE(
    pd::write_tensor(testing::TempDir() + "no_such_folder/tensor.txt", output, shape, 0.05F, ""));
  // Linux's device that takes no data: every write to it fails as on a full disk.
  EXPECT_FALSE(pd::write_tensor("/dev/full", output, shape, 0.05F, ""));
}

TEST(TensorFile, ReadRefusesAMissingFileAndBrokenSizes)
{
  std::vector<float> output;
  pd::OutputShape shape;
  EXPECT_FALSE(pd::read_tensor(testing::TempDir() + "no_such_tensor.txt", output, shape));
  EXPECT_TRUE(reads("# a comment\n\nclasses 2\ncandidates 4\n"));
  EXPECT_FALSE(reads("# only a comment\n"));
  EXPECT_FALSE(reads("classes 2\n"));
  EXPECT_FALSE(reads("candidates 4\nclasses 2\n"));
  EXPECT_FALSE(reads("classes 2\ncandidates 0\n"));
  EXPECT_FALSE(reads("classes -3\ncandidates 4\n"));
  EXPECT_FALSE(reads("classes 2\ncandidates -1\n"));
  EXPECT_FALSE(reads("classes 2x\ncandidates 4\n"));
  EXPECT_FALSE(reads("classes 2 3\ncandidates 4\n"));
  EXPECT_FALSE(reads("classes 4611686018427387904\ncandidates 4\n"));  // more than an int holds
  EXPECT_FALSE(reads("classes 2000000\ncandidates 2000000\n"));        // too many values to keep
  EXPECT_TRUE(reads("classes 4\ncandidates 2097152\n"));  // 8 rows: the largest output taken
  EXPECT_FALSE(reads("classes 4\ncandidates 2097153\n"));
}

TEST(TensorFile, ReadRefusesBrokenLines)
{
  const std::string sizes = "classes 2\ncandidates 4\n";
  EXPECT_TRUE(reads(sizes + "1 160 100 40 20 1:0.9\n"));
  EXPECT_TRUE(reads(sizes + "3 160 100 40 20 0:0.1 1:0.9\n"));
  EXPECT_TRUE(reads("classes 2\r\ncandidates 4\r\n1 160 100 40 20 1:0.9\r\n"));
  EXPECT_FALSE(reads(sizes + "4 160 100 40 20 1:0.9\n"));  // candidate 4 of 4
  EXPECT_FALSE(reads(sizes + "-1 160 100 40 20 1:0.9\n"));
  EXPECT_FALSE(reads(sizes + "1 160 100 40 20 2:0.9\n"));   // class 2 of 2
  EXPECT_FALSE(reads(sizes + "1 160 100 40\n"));            // no height
  EXPECT_FALSE(reads(sizes + "1 160 100 40 20 1=0.9\n"));   // no colon
  EXPECT_FALSE(reads(sizes + "1 160 100 40 20 1:high\n"));  // not a number
  EXPECT_FALSE(reads(sizes + "1 160 100 40 20 1:\n"));      // no score
  EXPECT_FALSE(reads(sizes + "1 160 100 40 20 1:nan\n"));
  EXPECT_FALSE(reads(sizes + "1 160 inf 40 20 1:0.9\n"));
  EXPECT_FALSE(reads(sizes + "1 160 100 40 20 1:0.9abc\n"));  // text after the score
  EXPECT_FALSE(reads(sizes + "1 160 100 40 20 1:0.9 7\n"));   // a class with no score
  EXPECT_FALSE(reads(sizes + "1 160 100 40 20 1:0.9 -\n"));
  EXPECT_FALSE(reads(sizes + "1 160 100 40 20 1:0.9 99999999999999999999\n"));
}
