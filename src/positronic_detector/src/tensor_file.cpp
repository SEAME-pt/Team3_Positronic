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

bool write_tensor(
  const std::string & path, const std::vector<float> & output, const OutputShape & shape,
  float min_score, const std::string & comment)
{
  if (shape.classes <= 0 || shape.candidates <= 0) {
    return false;
  }
  const auto classes = static_cast<std::size_t>(shape.classes);
  const auto candidates = static_cast<std::size_t>(shape.candidates);
  if (output.size() != (4 + classes) * candidates) {
    return false;
  }
  std::ofstream file(path);
  if (!file) {
    return false;
  }
  std::istringstream lines(comment);
  for (std::string line; std::getline(lines, line); ) {
    file << "# " << line << '\n';
  }
  file << "classes " << classes << '\n' << "candidates " << candidates << '\n';
  // 9 significant digits: a float read back from them is the same float.
  file << std::setprecision(std::numeric_limits<float>::max_digits10);
  for (std::size_t k = 0; k < candidates; ++k) {
    std::ostringstream scores;
    scores << std::setprecision(std::numeric_limits<float>::max_digits10);
    bool any = false;
    for (std::size_t c = 0; c < classes; ++c) {
      const float score = output[(4 + c) * candidates + k];
      if (score >= min_score) {
        scores << ' ' << c << ':' << score;
        any = true;
      }
    }
    if (any) {
      file << k << ' ' << output[k] << ' ' << output[candidates + k] << ' '
           << output[2 * candidates + k] << ' ' << output[3 * candidates + k] << scores.str()
           << '\n';
    }
  }
  return static_cast<bool>(file);
}

bool read_tensor(const std::string & path, std::vector<float> & output, OutputShape & shape)
{
  std::ifstream file(path);
  if (!file) {
    return false;
  }
  std::size_t classes = 0;
  std::size_t candidates = 0;
  bool sized = false;
  for (std::string line; std::getline(file, line); ) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream words(line);
    if (!sized) {
      std::string key;
      std::size_t value = 0;
      if (!(words >> key >> value) || value == 0) {
        return false;
      }
      if (key == "classes") {
        classes = value;
      } else if (key == "candidates") {
        candidates = value;
      } else {
        return false;
      }
      if (classes > 0 && candidates > 0) {
        output.assign((4 + classes) * candidates, 0.0F);
        sized = true;
      }
      continue;
    }
    std::size_t k = 0;
    float box[4] = {0.0F, 0.0F, 0.0F, 0.0F};
    if (!(words >> k >> box[0] >> box[1] >> box[2] >> box[3]) || k >= candidates) {
      return false;
    }
    for (std::size_t row = 0; row < 4; ++row) {
      output[row * candidates + k] = box[row];
    }
    for (std::string pair; words >> pair; ) {
      const std::size_t colon = pair.find(':');
      if (colon == std::string::npos) {
        return false;
      }
      std::size_t c = 0;
      float score = 0.0F;
      std::istringstream left(pair.substr(0, colon));
      std::istringstream right(pair.substr(colon + 1));
      if (!(left >> c) || !(right >> score) || c >= classes) {
        return false;
      }
      output[(4 + c) * candidates + k] = score;
    }
  }
  if (!sized) {
    return false;
  }
  shape.classes = static_cast<int>(classes);
  shape.candidates = static_cast<int>(candidates);
  return true;
}

}  // namespace positronic_detector
