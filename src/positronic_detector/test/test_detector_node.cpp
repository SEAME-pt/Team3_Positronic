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
//   Write a GoogleTest for the detector node of issue #271 with a fake implementation of the
//   inference interface, so it runs in CI with no GPU. The fake gives the tensor recorded on the
//   Jetson for Ultralytics' bus.jpg (810x1080), keeps the input the node gave it, can be told to
//   fail or to give a broken output, and can call the test during its first run. Run the node in
//   a namespace. Check that: an image published on image_raw comes out on detections with the
//   stamp and the frame of that image, in the array and in each detection, and with the boxes of
//   the recorded tensor; the network gets each bgr8 and rgb8 image as red, green, blue, also when
//   its input is not square; each image the node cannot use (no pixels, another encoding, a byte
//   less or more than its size says, rows shorter or longer than their pixels, a stamp before
//   1970, a width that wraps in 32 bits) publishes nothing and does not reach the network, the
//   log has the error, and the next good image comes out; a failed run, a short output and an
//   output with a NaN or an infinity publish nothing and are in the log; of two images that come
//   during a run only the newer one is run; the thresholds and the class names come from the
//   parameters, as they were at the start; an image with no object gives an empty array; the
//   boxes follow a change of image size; the subscription is best effort unless `reliable` is
//   set; start() refuses each parameter out of its range, class names that are not one per class,
//   a timing file it cannot open and a network it cannot use, with the reason in the log, takes
//   the ends of the range, and throws for a parameter of another type; the times of an image are
//   in a new timing file and in the log, with the time of the network as inference; a window in
//   the log has its number and the rate, the median, the p95 and the maximum of its own images
//   only; a timing file on a full disk is reported once.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"
#include "sensor_msgs/msg/image.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

#include "positronic_detector/detector_node.hpp"
#include "positronic_detector/fake_inference.hpp"
#include "positronic_detector/tensor_file.hpp"
#include "positronic_detector/types.hpp"

namespace pd = positronic_detector;
using namespace std::chrono_literals;

namespace
{

// A message crosses one process in milliseconds. The rest is for a loaded CI runner: a test
// that passes never waits this long, it leaves the loop as soon as the message is there.
constexpr auto WAIT = 5s;
// Long enough for the node to take an image and publish, were it to accept it: the callback
// with the fake takes a few milliseconds. Used only where nothing must come out.
constexpr auto QUIET = 300ms;

// The fake, which also keeps the input the node gave it and can break as a network could.
class WatchedInference : public pd::FakeInference
{
public:
  using FakeInference::FakeInference;
  bool infer(const std::vector<float> & input, std::vector<float> & output) override
  {
    ++runs;
    if (runs == 1 && during_first_run) {
      during_first_run();
    }
    last_input = input;
    const bool ok = FakeInference::infer(input, output);
    if (short_output) {
      output.pop_back();
    }
    if (!std::isfinite(last_value)) {
      output.back() = last_value;
    }
    return ok && !fail;
  }
  std::function<void()> during_first_run;
  std::vector<float> last_input;
  int runs{0};
  bool fail{false};
  bool short_output{false};
  float last_value{0.0F};
};

// The text of every line logged while one of these lives, after "ERROR " for an error.
class LogCapture
{
public:
  LogCapture()
  : previous_(rcutils_logging_get_output_handler())
  {
    lines_.clear();
    rcutils_logging_set_output_handler(keep);
  }
  ~LogCapture()
  {
    rcutils_logging_set_output_handler(previous_);
  }
  LogCapture(const LogCapture &) = delete;
  LogCapture & operator=(const LogCapture &) = delete;

  static std::vector<std::string> lines_with(const std::string & text)
  {
    std::vector<std::string> found;
    for (const std::string & line : lines_) {
      if (line.find(text) != std::string::npos) {
        found.push_back(line);
      }
    }
    return found;
  }

private:
  inline static std::vector<std::string> lines_;
  static void keep(
    const rcutils_log_location_t *, int severity, const char *, rcutils_time_point_value_t,
    const char * format, va_list * args)
  {
    char text[1024];
    va_list copy;
    va_copy(copy, *args);
    std::vsnprintf(text, sizeof(text), format, copy);
    va_end(copy);
    const bool error = severity == RCUTILS_LOG_SEVERITY_ERROR;
    lines_.push_back((error ? "ERROR " : "") + std::string(text));
  }
  rcutils_logging_output_handler_t previous_;
};

// The numbers of the line the node logs for a window.
struct Window
{
  std::size_t frames{0};
  double fps{0.0};
  double seconds{0.0};
  double pre_median{0.0};
  double pre_p95{0.0};
  double infer_median{0.0};
  double infer_p95{0.0};
  double post_median{0.0};
  double post_p95{0.0};
  double age_median{0.0};
  double age_p95{0.0};
  double age_max{0.0};
};

Window window_of(const std::string & line)
{
  Window window;
  EXPECT_EQ(
    std::sscanf(
      line.c_str(),
      "window %*u: %lf fps (%zu frames in %lf s). ms median/p95: pre %lf/%lf, inference "
      "%lf/%lf, post %lf/%lf, stamp to boxes %lf/%lf (max %lf).",
      &window.fps, &window.frames, &window.seconds, &window.pre_median, &window.pre_p95,
      &window.infer_median, &window.infer_p95, &window.post_median, &window.post_p95,
      &window.age_median, &window.age_p95, &window.age_max),
    12)
    << line;
  return window;
}

std::vector<std::string> lines_of(const std::string & path)
{
  std::vector<std::string> lines;
  std::ifstream file(path);
  for (std::string line; std::getline(file, line); ) {
    lines.push_back(line);
  }
  return lines;
}

class DetectorNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    helper_ = std::make_shared<rclcpp::Node>("detector_node_test", "wrist");
    // As the wrist camera publishes: reliable, depth 5.
    images_ = helper_->create_publisher<sensor_msgs::msg::Image>("image_raw", 5);
    detections_ = helper_->create_subscription<vision_msgs::msg::Detection2DArray>(
      "detections", 10, [this](const vision_msgs::msg::Detection2DArray::ConstSharedPtr & msg) {
        received_.push_back(*msg);
      });
    executor_.add_node(helper_);
  }

  static std::unique_ptr<WatchedInference> recorded_network(int height = 320)
  {
    pd::OutputShape shape;
    std::vector<float> output;
    EXPECT_TRUE(pd::read_tensor(std::string(TEST_DATA_DIR) + "/bus_tensor.txt", output, shape));
    return std::make_unique<WatchedInference>(320, height, shape, std::move(output));
  }

  // Starts the node with these parameters and the recorded output, in place of the one before.
  void start_detector(
    const std::vector<rclcpp::Parameter> & parameters = {}, int network_height = 320)
  {
    if (detector_) {
      executor_.remove_node(detector_);
      detector_.reset();
      ASSERT_TRUE(spin_until([this]() {
          return images_->get_subscription_count() == 0;
      }));
    }
    auto network = recorded_network(network_height);
    network_ = network.get();
    // In the namespace of helper_: both names of the node are relative.
    detector_ =
      std::make_shared<pd::DetectorNode>(rclcpp::NodeOptions()
        .parameter_overrides(parameters)
        .arguments({"--ros-args", "-r", "__ns:=/wrist"}));
    ASSERT_TRUE(detector_->start(std::move(network)));
    executor_.add_node(detector_);
    ASSERT_TRUE(spin_until([this]() {
        return images_->get_subscription_count() == 1 && detections_->get_publisher_count() == 1;
    }));
  }

  // What start() says for a node with these parameters and this network.
  static bool starts(
    const std::vector<rclcpp::Parameter> & parameters, std::unique_ptr<pd::Inference> network)
  {
    pd::DetectorNode node(rclcpp::NodeOptions().parameter_overrides(parameters));
    return node.start(std::move(network));
  }
  // True when start() says false and the log has an error that starts with this text.
  static bool refuses(
    const std::string & text, const std::vector<rclcpp::Parameter> & parameters,
    std::unique_ptr<pd::Inference> network = recorded_network())
  {
    const LogCapture log;
    return !starts(parameters, std::move(network)) &&
           !LogCapture::lines_with("ERROR " + text).empty();
  }

  bool spin_until(const std::function<bool()> & done, std::chrono::nanoseconds limit = WAIT)
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!done()) {
      if (std::chrono::steady_clock::now() >= end) {
        return false;
      }
      executor_.spin_once(10ms);
    }
    return true;
  }

  // The detections of one image. An empty message and a failed test when none come.
  vision_msgs::msg::Detection2DArray detections_of(const sensor_msgs::msg::Image & sent)
  {
    received_.clear();
    images_->publish(sent);
    EXPECT_TRUE(spin_until([this]() {
        return !received_.empty();
    }));
    return received_.empty() ? vision_msgs::msg::Detection2DArray() : received_.front();
  }

  bool nothing_comes_out_of(const sensor_msgs::msg::Image & sent)
  {
    received_.clear();
    images_->publish(sent);
    return !spin_until(
      [this]() {
        return !received_.empty();
      },
      QUIET);
  }

  static sensor_msgs::msg::Image image(
    const std::string & encoding, std::int32_t stamp_sec, std::uint32_t width = 810,
    std::uint32_t height = 1080)
  {
    sensor_msgs::msg::Image msg;
    msg.header.stamp.sec = stamp_sec;
    msg.header.stamp.nanosec = 123456789U;
    msg.header.frame_id = "camera_link";
    msg.width = width;
    msg.height = height;
    msg.encoding = encoding;
    msg.step = 3 * width;
    msg.data.assign(static_cast<std::size_t>(msg.step) * height, 100);
    return msg;
  }

  std::shared_ptr<pd::DetectorNode> detector_;
  WatchedInference * network_{nullptr};  // Of detector_.
  rclcpp::Node::SharedPtr helper_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr images_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detections_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::vector<vision_msgs::msg::Detection2DArray> received_;
};

}  // namespace

TEST_F(DetectorNodeTest, DetectionsCarryTheStampAndTheFrameOfTheImage)
{
  start_detector();
  const sensor_msgs::msg::Image sent = image("bgr8", 42);
  const vision_msgs::msg::Detection2DArray got = detections_of(sent);

  EXPECT_EQ(got.header, sent.header);
  ASSERT_EQ(got.detections.size(), 4U);
  for (const auto & detection : got.detections) {
    EXPECT_EQ(detection.header, sent.header);
    ASSERT_EQ(detection.results.size(), 1U);
  }
  // A person (COCO class 0), then the bus (class 5): the boxes of the recorded tensor, highest
  // score first.
  EXPECT_EQ(got.detections[0].results[0].hypothesis.class_id, "0");
  EXPECT_NEAR(got.detections[0].results[0].hypothesis.score, 0.847, 0.001);
  EXPECT_NEAR(got.detections[0].bbox.center.position.x, 137.32, 1.0);
  EXPECT_NEAR(got.detections[0].bbox.center.position.y, 650.54, 1.0);
  EXPECT_NEAR(got.detections[0].bbox.size_x, 178.98, 1.0);
  EXPECT_NEAR(got.detections[0].bbox.size_y, 511.31, 1.0);
  EXPECT_EQ(got.detections[1].results[0].hypothesis.class_id, "5");
}

TEST_F(DetectorNodeTest, NetworkGetsEachImageAsRedGreenBlue)
{
  // The image fills the network input, with no grey around it.
  start_detector({}, 160);
  for (const bool bgr : {true, false}) {
    sensor_msgs::msg::Image sent = image(bgr ? "bgr8" : "rgb8", 1, 320, 160);
    SCOPED_TRACE(sent.encoding);
    // Not the same red in both: the input of the image before would pass.
    const std::uint8_t red = bgr ? 200 : 150;
    for (std::size_t k = bgr ? 2 : 0; k < sent.data.size(); k += 3) {
      sent.data[k] = red;
    }
    detections_of(sent);
    // One plane after the other: the first value is a red and the last a blue.
    ASSERT_FALSE(network_->last_input.empty());
    EXPECT_NEAR(network_->last_input.front(), red / 255.0, 1e-5);
    EXPECT_NEAR(network_->last_input.back(), 100.0 / 255.0, 1e-5);
  }
}

TEST_F(DetectorNodeTest, EachImageItCannotUsePublishesNothing)
{
  const LogCapture log;
  start_detector();
  sensor_msgs::msg::Image no_pixels = image("bgr8", 1, 0, 0);
  sensor_msgs::msg::Image other_encoding = image("mono8", 2);
  sensor_msgs::msg::Image a_byte_less = image("bgr8", 3);
  a_byte_less.data.pop_back();
  sensor_msgs::msg::Image a_byte_more = image("bgr8", 4);
  a_byte_more.data.push_back(100);
  sensor_msgs::msg::Image short_rows = image("bgr8", 5);
  short_rows.step -= 1;
  sensor_msgs::msg::Image long_rows = image("bgr8", 6);
  long_rows.step += 1;
  sensor_msgs::msg::Image before_1970 = image("bgr8", -1);
  // 3 * width is 2 in 32 bits: one row of 2 bytes.
  sensor_msgs::msg::Image wrapped = image("bgr8", 8, 0, 0);
  wrapped.width = 1431655766U;
  wrapped.height = 1;
  wrapped.step = 2;
  wrapped.data.assign(2, 100);
  // One at a time: the subscription keeps only the newest image.
  for (const sensor_msgs::msg::Image & bad :
    {no_pixels, other_encoding, a_byte_less, a_byte_more, short_rows, long_rows, before_1970,
      wrapped})
  {
    EXPECT_TRUE(nothing_comes_out_of(bad)) << "image " << bad.header.stamp.sec;
  }
  EXPECT_EQ(network_->runs, 0);
  EXPECT_FALSE(LogCapture::lines_with("ERROR Image skipped").empty());
  EXPECT_EQ(detections_of(image("bgr8", 9)).header.stamp.sec, 9);
}

TEST_F(DetectorNodeTest, FailedRunPublishesNothing)
{
  const LogCapture log;
  start_detector();
  detections_of(image("bgr8", 1));
  network_->fail = true;
  EXPECT_TRUE(nothing_comes_out_of(image("bgr8", 2)));
  network_->fail = false;
  network_->short_output = true;
  EXPECT_TRUE(nothing_comes_out_of(image("bgr8", 3)));
  network_->short_output = false;
  for (const float bad :
    {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()})
  {
    network_->last_value = bad;
    EXPECT_TRUE(nothing_comes_out_of(image("bgr8", 4))) << bad;
  }
  network_->last_value = 0.0F;
  EXPECT_EQ(detections_of(image("bgr8", 5)).header.stamp.sec, 5);
  EXPECT_EQ(network_->runs, 6);
  EXPECT_EQ(LogCapture::lines_with("ERROR Run failed").size(), 1U);
  EXPECT_EQ(LogCapture::lines_with("ERROR Output of ").size(), 1U);
  EXPECT_EQ(LogCapture::lines_with("ERROR Output with a value that is not finite").size(), 1U);
}

TEST_F(DetectorNodeTest, OnlyTheNewestImageWaitsDuringARun)
{
  start_detector();
  // The run goes on after the two images, for both to reach the subscription before it ends:
  // inside one process that takes a few milliseconds.
  network_->during_first_run = [this]() {
      images_->publish(image("bgr8", 2, 81, 108));
      images_->publish(image("bgr8", 3, 81, 108));
      std::this_thread::sleep_for(200ms);
    };
  received_.clear();
  images_->publish(image("bgr8", 1, 81, 108));
  ASSERT_TRUE(spin_until([this]() {
      return received_.size() == 2;
  }));
  EXPECT_EQ(received_[0].header.stamp.sec, 1);
  EXPECT_EQ(received_[1].header.stamp.sec, 3);
  EXPECT_EQ(network_->runs, 2);
}

TEST_F(DetectorNodeTest, ThresholdsAndNamesComeFromTheParameters)
{
  std::vector<std::string> names(80, "other");
  names[0] = "person";
  names[5] = "bus";
  // The scores are 0.847, 0.837, 0.754 and 0.690.
  start_detector({{"score_threshold", 0.8}, {"class_names", names}});
  const vision_msgs::msg::Detection2DArray two = detections_of(image("bgr8", 1));
  ASSERT_EQ(two.detections.size(), 2U);
  EXPECT_EQ(two.detections[0].results[0].hypothesis.class_id, "person");
  EXPECT_EQ(two.detections[1].results[0].hypothesis.class_id, "bus");
  // Two of the people overlap by 0.02.
  start_detector({{"iou_threshold", 0.01}});
  detector_->set_parameter({"score_threshold", 0.9});  // Too late: start() has read it.
  EXPECT_EQ(detections_of(image("bgr8", 2)).detections.size(), 3U);
}

TEST_F(DetectorNodeTest, ImageWithNoObjectGivesAnEmptyArray)
{
  start_detector({{"score_threshold", 0.9}});
  const sensor_msgs::msg::Image sent = image("bgr8", 1);
  const vision_msgs::msg::Detection2DArray got = detections_of(sent);
  EXPECT_EQ(got.header, sent.header);
  EXPECT_TRUE(got.detections.empty());
}

TEST_F(DetectorNodeTest, BoxesFollowAChangeOfImageSize)
{
  start_detector();
  detections_of(image("bgr8", 1));
  // Half the height: the image now fills the width of the network input, and the first person
  // is cut at the bottom edge.
  const vision_msgs::msg::Detection2DArray got = detections_of(image("bgr8", 2, 810, 540));
  ASSERT_EQ(got.detections.size(), 4U);
  EXPECT_NEAR(got.detections[0].bbox.center.position.x, 204.24, 1.0);
  EXPECT_NEAR(got.detections[0].bbox.center.position.y, 351.00, 1.0);
}

TEST_F(DetectorNodeTest, SubscriptionIsBestEffortUnlessReliableIsSet)
{
  for (const bool reliable : {false, true}) {
    start_detector(
      reliable ? std::vector<rclcpp::Parameter>{{"reliable", true}} :
                 std::vector<rclcpp::Parameter>{});
    EXPECT_TRUE(spin_until([this, reliable]() {
        const auto found = detector_->get_subscriptions_info_by_topic("image_raw");
        return found.size() == 1 && found[0].qos_profile().reliability() ==
               (reliable ? rclcpp::ReliabilityPolicy::Reliable :
               rclcpp::ReliabilityPolicy::BestEffort);
    }))
      << reliable;
  }
}

TEST_F(DetectorNodeTest, StartRefusesWhatItCannotUse)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const char * ratio : {"score_threshold", "iou_threshold"}) {
    for (const double bad : {-0.01, 1.01, nan, inf, -inf}) {
      EXPECT_TRUE(refuses("score_threshold", {{ratio, bad}})) << ratio << " " << bad;
    }
    for (const double good : {0.0, 1.0}) {
      EXPECT_TRUE(starts({{ratio, good}}, recorded_network())) << ratio << " " << good;
    }
  }
  for (const double bad : {0.0, -1.0, 0.099, 3600.1, nan, inf, -inf}) {
    EXPECT_TRUE(refuses("score_threshold", {{"stats_period_s", bad}})) << bad;
  }
  for (const double good : {0.1, 3600.0}) {
    EXPECT_TRUE(starts({{"stats_period_s", good}}, recorded_network())) << good;
  }
  // One name less and one more than the classes of the network.
  for (const std::size_t names : {79, 81}) {
    EXPECT_TRUE(
      refuses("class_names has", {{"class_names", std::vector<std::string>(names, "name")}}));
  }
  EXPECT_TRUE(refuses("Cannot open", {{"timing_csv", "/no/such/folder/timing.csv"}}));
  // An integer is another type, also inside the range.
  EXPECT_THROW(
    starts({{"score_threshold", 1}}, recorded_network()),
    rclcpp::exceptions::InvalidParameterTypeException);

  const pd::OutputShape one{1, 1};
  const std::vector<float> output(one.size(), 0.0F);
  const auto network = [&output](int width, int height, pd::OutputShape shape) {
      return std::make_unique<pd::FakeInference>(width, height, shape, output);
    };
  EXPECT_TRUE(refuses("No network", {}, nullptr));
  for (const int bad : {0, -1}) {
    EXPECT_TRUE(refuses("No network", {}, network(bad, 320, one))) << bad;
    EXPECT_TRUE(refuses("No network", {}, network(320, bad, one))) << bad;
  }
  EXPECT_TRUE(refuses("No network", {}, network(320, 320, {0, 1})));
  EXPECT_TRUE(starts({}, network(320, 320, one)));
}

TEST_F(DetectorNodeTest, TimesOfAnImageAreInTheFileAndInTheLog)
{
  const LogCapture log;
  const std::string path = testing::TempDir() + "detector_timing.csv";
  std::ofstream(path) << "A line of the run before.\n";
  // The file is flushed with each window.
  start_detector({{"timing_csv", path}, {"stats_period_s", 0.1}});
  // The work before and after the run, on this small image, takes far less than 1 ms: it stays
  // under the time of the run even when the runner stops the test for tens of ms.
  network_->during_first_run = []() {
      std::this_thread::sleep_for(100ms);
    };
  sensor_msgs::msg::Image sent = image("bgr8", 42, 81, 108);
  sent.header.stamp.nanosec = 5;  // Nine digits in the file: 42.5 would be another time.
  const std::size_t boxes = detections_of(sent).detections.size();
  ASSERT_TRUE(spin_until([&path]() {
      return lines_of(path).size() == 2 && !LogCapture::lines_with("(1 frames").empty();
  }));
  const std::vector<std::string> lines = lines_of(path);
  EXPECT_EQ(lines[0], "stamp_s,pre_ms,infer_ms,post_ms,stamp_to_boxes_ms,detections");
  EXPECT_EQ(lines[1].substr(0, 13), "42.000000005,");
  double pre = 0.0;
  double infer = 0.0;
  double post = 0.0;
  double age = 0.0;
  std::size_t count = 0;
  ASSERT_EQ(
    std::sscanf(lines[1].c_str(), "%*d.%*d,%lf,%lf,%lf,%lf,%zu", &pre, &infer, &post, &age, &count),
    5)
    << lines[1];
  EXPECT_LT(pre, 100.0);
  EXPECT_GE(infer, 100.0);
  EXPECT_LT(post, 100.0);
  EXPECT_GT(age, 1e12);  // From 1970 to today.
  EXPECT_EQ(count, boxes);
  const Window window = window_of(LogCapture::lines_with("(1 frames")[0]);
  EXPECT_LT(window.pre_median, 100.0);
  EXPECT_LT(window.pre_p95, 100.0);
  EXPECT_GE(window.infer_median, 100.0);
  EXPECT_GE(window.infer_p95, 100.0);
  EXPECT_LT(window.post_median, 100.0);
  EXPECT_LT(window.post_p95, 100.0);
}

TEST_F(DetectorNodeTest, WindowHasTheNumbersOfItsOwnImagesOnly)
{
  // The images take some tens of ms, far less than the window that starts with the node: they
  // are all in the first one, also on a loaded runner.
  const LogCapture log;
  start_detector({{"stats_period_s", 2.0}});
  // The ages, in no order, are far above what the node adds.
  const auto now_s = static_cast<std::int32_t>(helper_->now().seconds());
  for (int k = 0; k < 21 && !HasFailure(); ++k) {
    detections_of(image("bgr8", now_s - 100 * ((k * 8) % 21 + 1), 81, 108));
  }
  ASSERT_TRUE(spin_until([]() {
      return LogCapture::lines_with("window 2: ").size() == 1;
  }));
  ASSERT_EQ(LogCapture::lines_with("window 1: ").size(), 1U);
  const Window first = window_of(LogCapture::lines_with("window 1: ")[0]);
  EXPECT_EQ(first.frames, 21U);
  EXPECT_NEAR(first.seconds, 2.0, 1.0);
  EXPECT_NEAR(first.fps, 21.0 / first.seconds, 0.1);
  EXPECT_NEAR(first.age_median, 1100e3, 5e3);
  EXPECT_NEAR(first.age_p95, 2000e3, 5e3);
  EXPECT_NEAR(first.age_max, 2100e3, 5e3);
  const std::string second = LogCapture::lines_with("window 2: ")[0];
  EXPECT_NEAR(window_of(second).seconds, 2.0, 1.0);
  EXPECT_NE(second.find(": 0.0 fps (0 frames in "), std::string::npos) << second;
  EXPECT_NE(
    second.find("pre 0.0/0.0, inference 0.0/0.0, post 0.0/0.0, stamp to boxes 0.0/0.0 (max 0.0)."),
    std::string::npos)
    << second;
}

TEST_F(DetectorNodeTest, TimingFileOnAFullDiskIsReportedOnce)
{
  const LogCapture log;
  // /dev/full takes the open and refuses every write.
  start_detector({{"timing_csv", "/dev/full"}, {"stats_period_s", 0.1}});
  ASSERT_TRUE(spin_until([]() {
      return LogCapture::lines_with("window ").size() >= 3;
  }));
  EXPECT_EQ(LogCapture::lines_with("ERROR Cannot write the timing file").size(), 1U);
}
