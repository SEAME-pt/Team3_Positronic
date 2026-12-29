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

#include "positronic_detector/tensor_file.hpp"

#include <cstddef>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace positronic_detector
{

namespace
{

// Far more than a detection network gives: a file that asks for more is broken.
constexpr std::size_t MAX_VALUES = std::size_t{1} << 24;

// Puts the next line that is not empty and not a comment in `words`. False at the end.
bool next_line(std::istream & file, std::istringstream & words)
{
  for (std::string line; std::getline(file, line); ) {
    if (!line.empty() && line[0] != '#') {
      words.clear();
      words.str(line);
      return true;
    }
  }
  return false;
}

// Reads a line "<key> <positive number>", with nothing after the number.
bool read_size(std::istream & file, const std::string & key, int & value)
{
  std::istringstream words;
  std::string word;
  return next_line(file, words) && (words >> word >> value) && word == key && value > 0 &&
         (words >> std::ws).eof();
}

}  // namespace

bool write_tensor(
  const std::string & path, const std::vector<float> & output, const OutputShape & shape,
  float min_score, const std::string & comment)
{
  if (shape.size() == 0 || output.size() != shape.size()) {
    return false;
  }
  const auto classes = static_cast<std::size_t>(shape.classes);
  const auto candidates = static_cast<std::size_t>(shape.candidates);
  std::ofstream file(path);
  std::istringstream lines(comment);
  for (std::string line; std::getline(lines, line); ) {
    file << "# " << line << '\n';
  }
  file << "classes " << classes << '\n' << "candidates " << candidates << '\n';
  // Enough digits for a float read back from them to be the same float.
  file << std::setprecision(std::numeric_limits<float>::max_digits10);
  for (std::size_t k = 0; k < candidates; ++k) {
    std::ostringstream scores;
    scores << std::setprecision(std::numeric_limits<float>::max_digits10);
    for (std::size_t c = 0; c < classes; ++c) {
      const float score = output[(4 + c) * candidates + k];
      if (score >= min_score) {
        scores << ' ' << c << ':' << score;
      }
    }
    if (scores.tellp() > 0) {
      file << k << ' ' << output[k] << ' ' << output[candidates + k] << ' '
           << output[2 * candidates + k] << ' ' << output[3 * candidates + k] << scores.str()
           << '\n';
    }
  }
  // No check after the open: a file that did not open fails the flush too. A short file is
  // still in the buffer here: only the flush says whether the disk took it.
  return static_cast<bool>(file.flush());
}

bool read_tensor(const std::string & path, std::vector<float> & output, OutputShape & shape)
{
  std::ifstream file(path);
  OutputShape read;
  if (
    !read_size(file, "classes", read.classes) || !read_size(file, "candidates", read.candidates) ||
    read.size() > MAX_VALUES)
  {
    return false;
  }
  const auto classes = static_cast<std::size_t>(read.classes);
  const auto candidates = static_cast<std::size_t>(read.candidates);
  output.assign(read.size(), 0.0F);
  for (std::istringstream words; next_line(file, words); ) {
    std::size_t k = 0;
    if (
      !(words >> k) || k >= candidates ||
      !(words >> output[k] >> output[candidates + k] >> output[2 * candidates + k] >>
      output[3 * candidates + k]))
    {
      return false;
    }
    while (!(words >> std::ws).eof()) {
      std::size_t c = 0;
      char colon = 0;
      if (
        !(words >> c >> colon) || colon != ':' || c >= classes ||
        !(words >> output[(4 + c) * candidates + k]))
      {
        return false;
      }
    }
  }
  shape = read;
  return true;
}

}  // namespace positronic_detector
