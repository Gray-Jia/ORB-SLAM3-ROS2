#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "Settings.h"
#include "System.h"
#include "slam_node.hpp"

namespace
{
namespace fs = std::filesystem;
namespace enc = sensor_msgs::image_encodings;
using Image = sensor_msgs::msg::Image;
using Imu = sensor_msgs::msg::Imu;
using Pose = geometry_msgs::msg::PoseStamped;
using Status = diagnostic_msgs::msg::DiagnosticArray;
using namespace std::chrono_literals;

class ScratchDirectory
{
public:
  ScratchDirectory()
  {
    auto pattern = (fs::temp_directory_path() / "orb-slam3-test-XXXXXX").string();
    const auto path = mkdtemp(pattern.data());
    if (!path) {
      throw std::runtime_error("Could not create a temporary test directory");
    }
    path_ = path;
  }

  ~ScratchDirectory()
  {
    std::error_code error;
    fs::remove_all(path_, error);
  }

  fs::path operator/(const char * file) const {return path_ / file;}

private:
  fs::path path_;
};

builtin_interfaces::msg::Time stamp(int64_t ns)
{
  builtin_interfaces::msg::Time result;
  result.sec = ns / 1000000000;
  result.nanosec = ns % 1000000000;
  return result;
}

int64_t stamp_ns(const builtin_interfaces::msg::Time & time)
{
  return static_cast<int64_t>(time.sec) * 1000000000 + time.nanosec;
}

fs::path calibration_for(const std::string & mode, const ScratchDirectory & scratch)
{
  const fs::path settings = ORB_TEST_SETTINGS;
  if (mode == "rgbd") {
    return settings / "RGB-D/TUM1.yaml";
  }
  if (mode == "stereo") {
    return settings / "Stereo/KITTI00-02.yaml";
  }

  const bool stereo_imu = mode == "stereo_inertial";
  const auto original = settings / (stereo_imu ? "Stereo/KITTI00-02.yaml" :
    mode == "mono" ? "Monocular/EuRoC.yaml" : "Monocular-Inertial/EuRoC.yaml");
  std::ifstream input(original);
  if (!input) {
    throw std::runtime_error("Missing test calibration " + original.string());
  }
  const auto output = scratch / "synthetic.yaml";
  std::ofstream file(output);
  file.exceptions(std::ios::failbit | std::ios::badbit);
  std::string line;
  while (std::getline(input, line)) {
    if (line.rfind("Camera1.k", 0) == 0 || line.rfind("Camera1.p", 0) == 0) {
      file << line.substr(0, line.find(':') + 1) << " 0.0\n";
    } else {
      file << line << '\n';
    }
  }
  if (stereo_imu) {
    file << R"(
IMU.T_b_c1: !!opencv-matrix
  rows: 4
  cols: 4
  dt: f
  data: [1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.]
IMU.NoiseGyro: 1.7e-4
IMU.NoiseAcc: 2.0e-3
IMU.GyroWalk: 1.9393e-5
IMU.AccWalk: 3.0e-3
IMU.Frequency: 200.0
)";
  }
  return output;
}

cv::Mat generate_frame(const cv::Mat & texture, int frame, bool mono)
{
  cv::Mat image;
  if (!mono) {
    cv::warpAffine(texture, image, cv::Matx23f(1, 0, frame * 2, 0, 1, 0), texture.size());
    return image;
  }

  // Move alternating planes at different pixel speeds to generate monocular parallax.
  image = cv::Mat::zeros(texture.size(), CV_8UC1);
  for (int slab = 0; slab < 7; ++slab) {
    const int first = slab * texture.cols / 7;
    const int last = (slab + 1) * texture.cols / 7;
    const int shift = (slab % 2 == 0 ? 5 : 2) * frame;
    const int width = std::min(last - first, texture.cols - first - shift);
    if (width > 0) {
      texture(cv::Rect(first, 0, width, texture.rows)).copyTo(
        image(cv::Rect(first + shift, 0, width, texture.rows)));
    }
  }
  return image;
}

size_t check_trajectory(const fs::path & path)
{
  std::ifstream file(path);
  EXPECT_TRUE(file.is_open()) << path;
  std::string line;
  size_t rows = 0;
  double previous_time = -std::numeric_limits<double>::infinity();
  while (std::getline(file, line)) {
    std::istringstream stream(line);
    std::array<double, 8> values{};
    for (double & value : values) {
      EXPECT_TRUE(static_cast<bool>(stream >> value)) << line;
      EXPECT_TRUE(std::isfinite(value)) << line;
    }
    std::string extra;
    EXPECT_FALSE(static_cast<bool>(stream >> extra)) << line;
    EXPECT_GT(values[0], previous_time);
    const auto x = values[4], y = values[5], z = values[6], w = values[7];
    EXPECT_NEAR(x * x + y * y + z * z + w * w, 1.0, 1e-5);
    previous_time = values[0];
    ++rows;
  }
  return rows;
}

class SlamNodeTest : public testing::Test
{
protected:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}

  void check_mode(const std::string & mode, bool use_viewer = false)
  {
    constexpr int64_t imu_offset = 4000000;
    const bool mono = mode == "mono" || mode == "mono_inertial";
    const bool rgbd = mode == "rgbd";
    const bool inertial = mode.find("inertial") != std::string::npos;
    const auto calibration = calibration_for(mode, scratch_);
    const auto output = scratch_ / "run";
    const auto topic_root = "/orb_slam3_test_" + std::to_string(getpid());

    auto options = rclcpp::NodeOptions().use_intra_process_comms(true);
    auto feeder = std::make_shared<rclcpp::Node>("slam_test_feeder", topic_root, options);
    options.arguments({"--ros-args", "-r", "__ns:=" + topic_root});
    options.parameter_overrides({
      {"mode", mode}, {"settings", calibration.string()}, {"vocabulary", ORB_TEST_VOCABULARY},
      {"output_dir", output.string()}, {"image_topic", "left"},
      {"second_image_topic", "right"}, {"imu_topic", "imu"},
      {"camera_to_imu_offset_sec", 0.004}, {"use_viewer", use_viewer},
    });
    auto slam = orb_slam3_ros2::make_slam_node(options);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(feeder);
    executor.add_node(slam);

    size_t statuses = 0, poses = 0;
    int64_t last_pose = -1;
    const auto diagnostic = feeder->create_subscription<Status>(
      "orb_slam3/tracking", 10, [&](Status::ConstSharedPtr msg) {
        EXPECT_EQ(msg->status.size(), 1U);
        if (!msg->status.empty()) {
          const auto & values = msg->status.front().values;
          EXPECT_TRUE(std::any_of(values.begin(), values.end(), [](const auto & entry) {
            return entry.key == "tracking_ms";
          }));
        }
        ++statuses;
      });
    const auto pose = feeder->create_subscription<Pose>(
      "orb_slam3/pose", 10, [&](Pose::ConstSharedPtr msg) {
        EXPECT_EQ(msg->header.frame_id, "orb_map");
        const auto time = stamp_ns(msg->header.stamp);
        EXPECT_GT(time, last_pose);
        const auto & q = msg->pose.orientation;
        EXPECT_NEAR(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w, 1.0, 1e-5);
        last_pose = time;
        ++poses;
      });
    const auto left = feeder->create_publisher<Image>("left", rclcpp::SensorDataQoS());
    const auto right = feeder->create_publisher<Image>("right", rclcpp::SensorDataQoS());
    const auto imu = feeder->create_publisher<Imu>("imu", rclcpp::SensorDataQoS());

    auto spin = [&executor]() {
      for (int cycle = 0; cycle < 3; ++cycle) {
        executor.spin_some();
        std::this_thread::sleep_for(2ms);
      }
    };
    auto image_message = [](const cv::Mat & pixels, const std::string & encoding, int64_t time) {
      std_msgs::msg::Header header;
      header.stamp = stamp(time);
      header.frame_id = "camera_optical";
      return cv_bridge::CvImage(header, encoding, pixels).toImageMsg();
    };
    auto imu_sample = [&](int64_t time, double acceleration) {
      Imu sample;
      sample.header.stamp = stamp(time + imu_offset);
      sample.linear_acceleration.x = acceleration;
      sample.linear_acceleration.z = 9.81;
      imu->publish(sample);
      executor.spin_some();
    };

    cv::FileStorage settings(calibration.string(), cv::FileStorage::READ);
    const cv::Size size(static_cast<int>(settings["Camera.width"]),
      static_cast<int>(settings["Camera.height"]));
    ASSERT_GT(size.area(), 0);
    cv::Mat texture(size, CV_8UC1);
    cv::RNG(101).fill(texture, cv::RNG::UNIFORM, 0, 255);
    cv::GaussianBlur(texture, texture, {3, 3}, 0.45);

    if (rgbd) {
      const cv::Mat invalid_depth(size, CV_32FC1, cv::Scalar(std::numeric_limits<float>::infinity()));
      left->publish(*image_message(texture, enc::MONO8, 950000000));
      right->publish(*image_message(invalid_depth, enc::TYPE_32FC1, 950000000));
      spin();
      EXPECT_EQ(statuses, 1U);
      EXPECT_EQ(poses, 0U);
    }
    if (!mono && !inertial && !rgbd) {
      left->publish(*image_message(texture, enc::MONO8, 950000000));
      right->publish(*image_message(texture, enc::MONO8, 960000000));
      spin();
      EXPECT_EQ(statuses, 0U);  // Outside the 5 ms pairing tolerance.
    }

    const cv::Mat depth(size, CV_16UC1, cv::Scalar(15000));
    for (int frame = 0; frame < 12; ++frame) {
      const int64_t ns = 1000000000 + frame * 50000000;
      const auto before = statuses;
      if (inertial) {
        for (int step = -9; step < 0; ++step) {
          imu_sample(ns + step * 5000000, 2.0 * std::sin(frame));
        }
      }

      const auto first = generate_frame(texture, frame, mono);
      left->publish(*image_message(first, enc::MONO8, ns));
      if (!mono) {
        if (rgbd) {
          right->publish(*image_message(depth, enc::TYPE_16UC1, ns + 1000000));
        } else {
          cv::Mat second;
          cv::warpAffine(first, second, cv::Matx23f(1, 0, -22, 0, 1, 0), size);
          right->publish(*image_message(second, enc::MONO8, ns + 1000000));
        }
      }
      spin();
      if (inertial) {
        EXPECT_EQ(statuses, before);  // Wait for IMU coverage after applying the offset.
        imu_sample(ns + 1000000, 2.0 * std::sin(frame));
        spin();
      }
      EXPECT_EQ(statuses, before + 1);
    }

    if (mode != "mono_inertial") {
      EXPECT_GT(poses, 0U);
    }

    executor.remove_node(slam);
    slam.reset();  // Stop the back end and export the final trajectories.
    EXPECT_EQ(check_trajectory(output / "trajectory_online.tum"), poses);
    const auto optimized = check_trajectory(output / "trajectory_optimized.tum");
    const auto keyframes = check_trajectory(output / "trajectory_keyframes.tum");
    if (!inertial) {
      EXPECT_GT(optimized, 0U);
      EXPECT_GT(keyframes, 0U);
    }
  }

  ScratchDirectory scratch_;
};

TEST_F(SlamNodeTest, Mono) {check_mode("mono");}
TEST_F(SlamNodeTest, Stereo) {check_mode("stereo");}
TEST_F(SlamNodeTest, Rgbd) {check_mode("rgbd");}
TEST_F(SlamNodeTest, MonoInertial) {check_mode("mono_inertial");}
TEST_F(SlamNodeTest, StereoInertial) {check_mode("stereo_inertial");}

TEST_F(SlamNodeTest, ViewerUnavailable)
{
  ASSERT_EQ(setenv("PANGOLIN_WINDOW_URI", "orb-test-unavailable://", 1), 0);
  check_mode("mono", true);
}

TEST(CalibrationTest, Fisheye)
{
  const auto path = fs::path(ORB_TEST_SETTINGS) / "Stereo-Inertial/TUM-VI.yaml";
  ORB_SLAM3::Settings settings(path.string(), ORB_SLAM3::System::IMU_STEREO);
  cv::FileStorage data(path.string(), cv::FileStorage::READ);
  for (int coefficient = 1; coefficient <= 4; ++coefficient) {
    const auto suffix = ".k" + std::to_string(coefficient);
    EXPECT_FLOAT_EQ(settings.camera1()->getParameter(coefficient + 3),
      static_cast<float>(data["Camera1" + suffix]));
    EXPECT_FLOAT_EQ(settings.camera2()->getParameter(coefficient + 3),
      static_cast<float>(data["Camera2" + suffix]));
  }
}

TEST(CalibrationTest, BundledSettings)
{
  using Sensor = ORB_SLAM3::System::eSensor;
  const std::array<std::pair<const char *, Sensor>, 5> modes{{
    {"Monocular", Sensor::MONOCULAR}, {"Stereo", Sensor::STEREO},
    {"RGB-D", Sensor::RGBD}, {"Monocular-Inertial", Sensor::IMU_MONOCULAR},
    {"Stereo-Inertial", Sensor::IMU_STEREO},
  }};
  for (const auto & [directory, sensor] : modes) {
    size_t checked = 0;
    for (const auto & file : fs::directory_iterator(fs::path(ORB_TEST_SETTINGS) / directory)) {
      if (file.path().extension() == ".yaml") {
        try {
          ORB_SLAM3::Settings settings(file.path().string(), sensor);
        } catch (const std::exception & error) {
          ADD_FAILURE() << file.path() << ": " << error.what();
        }
        ++checked;
      }
    }
    EXPECT_GT(checked, 0U) << directory;
  }
}

TEST_F(SlamNodeTest, InvalidSettings)
{
  const auto path = scratch_ / "invalid.yaml";
  const auto output = scratch_ / "run";
  std::ofstream(path) << "%YAML:1.0\nFile.version: \"1.0\"\nCamera.type: \"invalid\"\n";
  auto options = rclcpp::NodeOptions().parameter_overrides({
    {"settings", path.string()}, {"vocabulary", ORB_TEST_VOCABULARY},
    {"output_dir", output.string()},
  });
  EXPECT_THROW(orb_slam3_ros2::make_slam_node(options), std::invalid_argument);
  EXPECT_FALSE(fs::exists(output));
}
}  // namespace
