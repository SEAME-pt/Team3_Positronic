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

// Runs the detector once on a saved image and writes the output of the network and the boxes the
// node would publish. It records the data of the tests (test/data).
//
// Usage: detect_image <engine> <image> <out> [score_threshold] [iou_threshold] [min_score]
//   engine           the engine file, as load_tensorrt_engine() takes it
//   image            an image file, in a format that OpenCV reads
//   out              a folder that exists; the two files in it are replaced
//   score_threshold  0 to 1, as decode() takes it; the default is the one of the node
//   iou_threshold    0 to 1, as nms() takes it; the default is the one of the node
//   min_score        0 to score_threshold: the scores under it are not in tensor.txt. Needed
//                    when score_threshold is under the default of min_score
//
// <out>/tensor.txt: the output of the network (tensor_file.hpp). Read back, it gives the same
// boxes with the same thresholds.
// <out>/boxes.txt: a comment line, then one line per box, highest score first, in pixels of the
// image: <x1> <y1> <x2> <y2> <score> <class>
//
// Exit code: 0 when both files are complete, 2 when there are too few or too many arguments or one
// of the last three is not a number in its range, 1 for any other failure. Not 0: the reason is on
// stderr and the files are not to be used.

#include <algorithm>
#include <cmath>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "opencv2/core.hpp"
#include "opencv2/imgcodecs.hpp"

#include "positronic_detector/decode.hpp"
#include "positronic_detector/letterbox.hpp"
#include "positronic_detector/nms.hpp"
#include "positronic_detector/tensor_file.hpp"
#include "positronic_detector/tensorrt_inference.hpp"
#include "positronic_detector/types.hpp"

namespace
{

struct Arguments
{
  std::string engine;
  std::string image;
  std::string out;
  float score_threshold{0.25F};
  float iou_threshold{0.45F};
  float min_score{0.05F};
};

// False when `text` is anything but one number from 0 to 1.
bool read_ratio(const std::string & text, float & value)
{
  std::istringstream words(text);
  return (words >> value) && (words >> std::ws).eof() && value >= 0.0F && value <= 1.0F;
}

// `words` is the command line, the name of the program first. False when it is not as in the usage.
bool read_arguments(const std::vector<std::string> & words, Arguments & arguments)
{
  if (words.size() < 4 || words.size() > 7) {
    return false;
  }
  arguments.engine = words[1];
  arguments.image = words[2];
  arguments.out = words[3];
  return (words.size() < 5 || read_ratio(words[4], arguments.score_threshold)) &&
         (words.size() < 6 || read_ratio(words[5], arguments.iou_threshold)) &&
         (words.size() < 7 || read_ratio(words[6], arguments.min_score)) &&
         arguments.min_score <= arguments.score_threshold;
}

// Writes boxes.txt at `path`. False when the file is not complete.
bool write_boxes(
  const std::string & path, const std::vector<positronic_detector::Box> & boxes,
  const Arguments & arguments)
{
  std::ofstream file(path);
  file << "# x1 y1 x2 y2 score class, score threshold " << arguments.score_threshold
       << ", IoU threshold " << arguments.iou_threshold << '\n';
  // The digits and the flush are for the same reasons as in write_tensor().
  file << std::setprecision(std::numeric_limits<float>::max_digits10);
  for (const auto & box : boxes) {
    file << box.x1 << ' ' << box.y1 << ' ' << box.x2 << ' ' << box.y2 << ' ' << box.score << ' '
         << box.class_id << '\n';
  }
  return static_cast<bool>(file.flush());
}

// Runs the network and writes the two files. False with the reason in `error`.
bool detect(const Arguments & arguments, std::string & error)
{
  const cv::Mat image = cv::imread(arguments.image, cv::IMREAD_COLOR);
  if (image.empty()) {
    error = "image '" + arguments.image + "': the file cannot be read or is not an image";
    return false;
  }
  const auto network = positronic_detector::load_tensorrt_engine(arguments.engine, error);
  if (!network) {
    return false;
  }
  const std::string run = "engine '" + arguments.engine + "' on image '" + arguments.image + "': ";
  positronic_detector::Letterbox letterbox;
  std::vector<float> input;
  std::vector<float> output;
  if (
    !positronic_detector::make_letterbox(
      image.cols, image.rows, network->input_width(), network->input_height(), letterbox) ||
    !positronic_detector::letterbox_image(image, letterbox, input) ||
    !network->infer(input, output))
  {
    error = run + "the run failed";
    return false;
  }
  // As in the node: decode() leaves out a candidate with such a value, with no error.
  const bool finite = std::all_of(output.begin(), output.end(), [](float value) {
        return std::isfinite(value);
  });
  if (!finite) {
    error = run + "the output has a value that is not finite";
    return false;
  }
  std::vector<positronic_detector::Box> candidates;
  if (!positronic_detector::decode(
        output, network->output_shape(), letterbox, arguments.score_threshold, candidates))
  {
    error = run + "the output does not have the size of the network";
    return false;
  }
  const std::vector<positronic_detector::Box> boxes =
    positronic_detector::nms(std::move(candidates), arguments.iou_threshold);

  const std::string tensor_path = arguments.out + "/tensor.txt";
  const std::string comment = "Output of the network for one image.\nimage " +
    std::to_string(image.cols) + "x" + std::to_string(image.rows) +
    ", network input " + std::to_string(letterbox.net_width) + "x" +
    std::to_string(letterbox.net_height) + "\nscores under " +
    std::to_string(arguments.min_score) + " left out";
  if (!positronic_detector::write_tensor(
        tensor_path, output, network->output_shape(), arguments.min_score, comment))
  {
    error = "cannot write " + tensor_path;
    return false;
  }
  const std::string boxes_path = arguments.out + "/boxes.txt";
  if (!write_boxes(boxes_path, boxes, arguments)) {
    error = "cannot write " + boxes_path;
    return false;
  }
  std::cout << boxes.size() << " boxes in " << boxes_path << '\n';
  return true;
}

}  // namespace

int main(int argc, char ** argv)
{
  Arguments arguments;
  if (!read_arguments({argv, std::next(argv, argc)}, arguments)) {
    const Arguments defaults;
    std::cerr << "usage: detect_image <engine> <image> <out> [score_threshold] [iou_threshold] "
              << "[min_score]\nThe last three are 0 to 1, by default " << defaults.score_threshold
              << ", " << defaults.iou_threshold << " and " << defaults.min_score
              << ", and min_score is not above score_threshold.\n";
    return 2;
  }
  std::string error;
  try {
    if (detect(arguments, error)) {
      return 0;
    }
  } catch (const std::exception & exception) {
    // OpenCV throws for an image with more pixels than it takes.
    error =
      "engine '" + arguments.engine + "' on image '" + arguments.image + "': " + exception.what();
  }
  std::cerr << "detect_image: " << error << '\n';
  return 1;
}
