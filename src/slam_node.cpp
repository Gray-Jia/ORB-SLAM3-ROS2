#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <cv_bridge/cv_bridge.h>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "System.h"
#include "slam_node.hpp"

namespace
{
using Image = sensor_msgs::msg::Image;
using Imu = sensor_msgs::msg::Imu;
using Pose = geometry_msgs::msg::PoseStamped;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using Sensor = ORB_SLAM3::System::eSensor;
namespace enc = sensor_msgs::image_encodings;
namespace fs = std::filesystem;

Sensor parse_mode(const std::string & mode)
{
  if (mode == "mono") {return Sensor::MONOCULAR;}
  if (mode == "stereo") {return Sensor::STEREO;}
  if (mode == "rgbd") {return Sensor::RGBD;}
  if (mode == "mono_inertial") {return Sensor::IMU_MONOCULAR;}
  if (mode == "stereo_inertial") {return Sensor::IMU_STEREO;}
  throw std::invalid_argument("Unsupported mode: " + mode);
}

int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000) {
    return -1;
  }
  return static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
}

double stamp_seconds(int64_t stamp)
{
  return static_cast<double>(stamp) * 1e-9;
}

struct Rectification
{
  cv::Mat x;
  cv::Mat y;

  void load(cv::FileStorage & settings, const std::string & prefix)
  {
    cv::Mat camera, distortion, rotation, projection;
    settings[prefix + ".K"] >> camera;
    settings[prefix + ".D"] >> distortion;
    settings[prefix + ".R"] >> rotation;
    settings[prefix + ".P"] >> projection;
    const int width = static_cast<int>(settings[prefix + ".width"]);
    const int height = static_cast<int>(settings[prefix + ".height"]);
    if (camera.empty() || rotation.empty() || projection.rows != 3 ||
      projection.cols < 3 || width <= 0 || height <= 0)
    {
      throw std::invalid_argument("Incomplete legacy calibration for " + prefix);
    }
    cv::initUndistortRectifyMap(camera, distortion, rotation, projection.colRange(0, 3),
      {width, height}, CV_32FC1, x, y);
  }

  cv::Mat apply(const cv::Mat & image) const
  {
    if (x.empty()) {
      return image;
    }
    if (image.size() != x.size()) {
      throw std::invalid_argument("Stereo image size differs from legacy calibration");
    }
    cv::Mat rectified;
    cv::remap(image, rectified, x, y, cv::INTER_LINEAR);
    return rectified;
  }
};

class SlamNode final : public rclcpp::Node
{
public:
  explicit SlamNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("orb_slam3", options),
    mode_(parameter("mode", std::string("mono"))),
    sensor_(parse_mode(mode_)),
    stereo_(sensor_ == Sensor::STEREO || sensor_ == Sensor::IMU_STEREO),
    rgbd_(sensor_ == Sensor::RGBD),
    inertial_(sensor_ == Sensor::IMU_MONOCULAR || sensor_ == Sensor::IMU_STEREO),
    world_frame_(parameter("world_frame", std::string("orb_map"))),
    image_limit_(queue_size(parameter("image_queue_size", 10), "image_queue_size")),
    imu_limit_(queue_size(parameter("imu_queue_size", 1000), "imu_queue_size")),
    pair_tolerance_ns_(duration_ns(parameter("pair_tolerance_sec", 0.005),
        "pair_tolerance_sec", 0.0, 1.0)),
    imu_offset_ns_(duration_ns(parameter("camera_to_imu_offset_sec", 0.0),
        "camera_to_imu_offset_sec", -10.0, 10.0))
  {
    const auto vocabulary = parameter("vocabulary", std::string(""));
    const auto settings_file = parameter("settings", std::string(""));
    const auto output_dir = parameter("output_dir", std::string(""));
    const auto use_viewer = parameter("use_viewer", false);
    const auto equalize = parameter("equalize", false);
    const auto rectify = parameter("legacy_rectify", false);
    if (!fs::is_regular_file(vocabulary) || !fs::is_regular_file(settings_file)) {
      throw std::invalid_argument("vocabulary and settings must be existing files");
    }
    if (world_frame_.empty()) {
      throw std::invalid_argument("world_frame must be nonempty");
    }

    cv::FileStorage settings(settings_file, cv::FileStorage::READ);
    if (!settings.isOpened()) {
      throw std::invalid_argument("Could not read the ORB-SLAM3 settings");
    }
    image_size_ = cv::Size(static_cast<int>(settings["Camera.width"]),
        static_cast<int>(settings["Camera.height"]));
    if (rectify) {
      const auto version = settings["File.version"];
      if (!stereo_ || (!version.empty() && version.isString() && version.string() == "1.0")) {
        throw std::invalid_argument("legacy_rectify requires stereo and a legacy settings file");
      }
      rectification_[0].load(settings, "LEFT");
      rectification_[1].load(settings, "RIGHT");
    }
    if (equalize) {
      clahe_ = cv::createCLAHE(3.0, {8, 8});
    }

    pose_pub_ = create_publisher<Pose>("~/pose", 10);
    status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/tracking", 10);
    const auto first_topic = parameter("image_topic", stereo_ ? std::string("/camera/left/image_raw") :
        rgbd_ ? std::string("/camera/rgb/image_raw") : std::string("/camera/image_raw"));
    const auto second_topic = parameter("second_image_topic",
        stereo_ ? std::string("/camera/right/image_raw") :
        std::string("/camera/depth_registered/image_raw"));
    const auto imu_topic = parameter("imu_topic", std::string("/imu"));

    auto image_qos = rclcpp::SensorDataQoS().keep_last(image_limit_);
    first_sub_ = create_subscription<Image>(first_topic, image_qos,
      [this](Image::ConstSharedPtr image) {receive_image(std::move(image), 0);});
    if (stereo_ || rgbd_) {
      second_sub_ = create_subscription<Image>(second_topic, image_qos,
        [this](Image::ConstSharedPtr image) {receive_image(std::move(image), 1);});
    }
    if (inertial_) {
      auto imu_qos = rclcpp::SensorDataQoS().keep_last(imu_limit_);
      imu_sub_ = create_subscription<Imu>(imu_topic, imu_qos,
        [this](Imu::ConstSharedPtr data) {receive_imu(*data);});
    }
    slam_ = std::make_unique<ORB_SLAM3::System>(vocabulary, settings_file, sensor_, use_viewer);
    if (!output_dir.empty()) {
      try {
        open_trajectories(output_dir);
      } catch (...) {
        slam_->Shutdown();
        throw;
      }
    }
    RCLCPP_INFO(get_logger(), "ORB-SLAM3 ready in %s mode", mode_.c_str());
  }

  ~SlamNode() override
  {
    try {
      finish();
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "Shutdown/export failed: %s", error.what());
    }
  }

  void finish()
  {
    if (finished_) {
      return;
    }
    finished_ = true;
    slam_->Shutdown();
    if (online_.is_open()) {
      online_.close();
      slam_->SaveCameraTrajectoryTUM((output_dir_ / "trajectory_optimized.tum").string(), false);
      slam_->SaveCameraTrajectoryTUM((output_dir_ / "trajectory_keyframes.tum").string(), true);
    }
    RCLCPP_INFO(get_logger(), "Frames tracked: %zu/%zu, images dropped: %zu, IMU dropped: %zu",
      tracked_, submitted_, dropped_images_, dropped_imu_);
  }

private:
  template<typename T>
  T parameter(const std::string & name, const T & initial_value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, initial_value, descriptor);
  }

  static size_t queue_size(int size, const char * name)
  {
    if (size < 2 || size > 100000) {
      throw std::invalid_argument(std::string(name) + " must be between 2 and 100000");
    }
    return static_cast<size_t>(size);
  }

  static int64_t duration_ns(double seconds, const char * name, double min, double max)
  {
    if (!std::isfinite(seconds) || seconds < min || seconds > max) {
      throw std::invalid_argument(std::string("Out-of-range parameter: ") + name);
    }
    return std::llround(seconds * 1e9);
  }

  void open_trajectories(const fs::path & directory)
  {
    if (!fs::create_directories(directory)) {
      throw std::invalid_argument("Trajectory output directory already exists: " + directory.string());
    }
    output_dir_ = directory;
    online_.exceptions(std::ios::failbit | std::ios::badbit);
    online_.open(output_dir_ / "trajectory_online.tum");
    online_.imbue(std::locale::classic());
    online_ << std::fixed << std::setprecision(9);
  }

  void receive_image(Image::ConstSharedPtr image, size_t stream)
  {
    const int64_t time = stamp_ns(image->header.stamp);
    if (time < 0 || time <= last_image_received_[stream]) {
      ++dropped_images_;
      RCLCPP_WARN_ONCE(get_logger(), "Discarded a non-increasing or invalid image timestamp");
      return;
    }
    last_image_received_[stream] = time;
    auto & queue = images_[stream];
    if (queue.size() == image_limit_) {
      queue.pop_front();
      ++dropped_images_;
      RCLCPP_WARN_ONCE(get_logger(), "Image queue overflow, dropping its oldest image");
    }
    queue.push_back({time, std::move(image)});
    drain();
  }

  void receive_imu(const Imu & msg)
  {
    const int64_t raw_time = stamp_ns(msg.header.stamp);
    const int64_t time = raw_time - imu_offset_ns_;
    const Eigen::Vector3f acceleration(msg.linear_acceleration.x, msg.linear_acceleration.y,
      msg.linear_acceleration.z);
    const Eigen::Vector3f gyro(msg.angular_velocity.x, msg.angular_velocity.y,
      msg.angular_velocity.z);
    if (raw_time < 0 || time <= last_imu_received_ ||
      !acceleration.allFinite() || !gyro.allFinite())
    {
      ++dropped_imu_;
      RCLCPP_WARN_ONCE(get_logger(), "Discarded a non-increasing or invalid IMU measurement");
      return;
    }
    last_imu_received_ = time;
    if (imu_.size() == imu_limit_) {
      imu_.pop_front();
      ++dropped_imu_;
      imu_overflow_ = true;
      RCLCPP_WARN_ONCE(get_logger(), "IMU queue overflow, active tracking will be reset");
    }
    imu_.emplace_back(acceleration.x(), acceleration.y(), acceleration.z(),
      gyro.x(), gyro.y(), gyro.z(), stamp_seconds(time));
    drain();
  }

  void drain()
  {
    const bool paired = stereo_ || rgbd_;
    while (!images_[0].empty() && (!paired || !images_[1].empty())) {
      const auto & first = images_[0].front();
      if (paired) {
        const int64_t difference = images_[1].front().stamp - first.stamp;
        if (std::abs(difference) > pair_tolerance_ns_) {
          images_[difference > 0 ? 0 : 1].pop_front();
          ++dropped_images_;
          continue;
        }
      }

      const double time = stamp_seconds(first.stamp);
      if (inertial_ && (imu_.empty() || imu_.back().t < time)) {
        // The core interpolates using the IMU sample at or after the image.
        return;
      }
      const auto image = first.message;
      const auto second = paired ? images_[1].front().message : Image::ConstSharedPtr();
      images_[0].pop_front();
      if (paired) {
        images_[1].pop_front();
      }

      if (inertial_ && (!have_imu_history_ || imu_overflow_) && imu_.front().t > time) {
        ++dropped_images_;
        continue;
      }
      process(image, second, time);
    }
  }

  cv::Mat intensity(const Image::ConstSharedPtr & image, size_t stream)
  {
    auto frame = cv_bridge::toCvShare(image, enc::MONO8)->image;
    if (frame.empty() || (image_size_.area() > 0 && frame.size() != image_size_)) {
      throw std::invalid_argument("Image dimensions differ from ORB-SLAM3 calibration");
    }
    frame = rectification_[stream].apply(frame);
    if (clahe_) {
      cv::Mat equalized;
      clahe_->apply(frame, equalized);
      return equalized;
    }
    return frame;
  }

  void process(const Image::ConstSharedPtr & image, const Image::ConstSharedPtr & second, double time)
  {
    cv::Mat left, right;
    try {
      left = intensity(image, 0);
      if (stereo_) {
        right = intensity(second, 1);
      } else if (rgbd_) {
        if (second->encoding != enc::TYPE_16UC1 && second->encoding != enc::TYPE_32FC1) {
          throw std::invalid_argument("Depth requires 16UC1 or 32FC1 encoding");
        }
        right = cv_bridge::toCvShare(second)->image;
      }
      if (second && left.size() != right.size()) {
        throw std::invalid_argument("Paired images must have matching dimensions");
      }
    } catch (const std::exception & error) {
      ++dropped_images_;
      RCLCPP_WARN(get_logger(), "Discarded image input: %s", error.what());
      return;
    }

    std::vector<ORB_SLAM3::IMU::Point> measurements;
    if (inertial_) {
      if (imu_overflow_) {
        slam_->ResetActiveMap();
        imu_overflow_ = false;
      }
      // The core keeps the interpolation endpoint until the next frame. Feed it only once.
      do {
        measurements.push_back(imu_.front());
        imu_.pop_front();
      } while (measurements.back().t < time && !imu_.empty());
      have_imu_history_ = true;
    }

    const auto start = std::chrono::steady_clock::now();
    const auto camera_from_world = stereo_ ? slam_->TrackStereo(left, right, time, measurements) :
      rgbd_ ? slam_->TrackRGBD(left, right, time) : slam_->TrackMonocular(left, time, measurements);
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
    ++submitted_;

    const auto state = slam_->GetTrackingState();
    const bool tracked = state == ORB_SLAM3::Tracking::OK && camera_from_world.matrix().allFinite();
    if (tracked) {
      ++tracked_;
      publish_pose(*image, camera_from_world.inverse(), time);
    }
    publish_status(*image, tracked, state, elapsed_ms);
  }

  void publish_pose(const Image & image, const Sophus::SE3f & world_from_camera, double time)
  {
    Pose pose;
    pose.header.stamp = image.header.stamp;
    pose.header.frame_id = world_frame_;
    const auto position = world_from_camera.translation();
    const auto orientation = world_from_camera.unit_quaternion();
    pose.pose.position.x = position.x();
    pose.pose.position.y = position.y();
    pose.pose.position.z = position.z();
    pose.pose.orientation.x = orientation.x();
    pose.pose.orientation.y = orientation.y();
    pose.pose.orientation.z = orientation.z();
    pose.pose.orientation.w = orientation.w();
    pose_pub_->publish(pose);
    if (online_.is_open()) {
      online_ << time << ' ' << position.x() << ' ' << position.y() << ' ' << position.z()
              << ' ' << orientation.x() << ' ' << orientation.y() << ' ' << orientation.z()
              << ' ' << orientation.w() << '\n';
    }
  }

  void publish_status(const Image & image, bool tracked, int state, double runtime_ms)
  {
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header = image.header;
    auto & status = message.status.emplace_back();
    status.name = get_fully_qualified_name();
    status.hardware_id = image.header.frame_id;
    status.level = tracked ? Status::OK : Status::WARN;
    switch (state) {
      case ORB_SLAM3::Tracking::OK: status.message = tracked ? "tracking" : "invalid pose"; break;
      case ORB_SLAM3::Tracking::NOT_INITIALIZED: status.message = "initializing"; break;
      case ORB_SLAM3::Tracking::RECENTLY_LOST: status.message = "recently lost"; break;
      case ORB_SLAM3::Tracking::LOST: status.message = "lost"; break;
      default: status.message = "waiting for images"; break;
    }

    auto add = [&status](const char * key, auto value) {
        auto & field = status.values.emplace_back();
        field.key = key;
        field.value = std::to_string(value);
      };
    add("tracking_state", state);
    add("feature_count", slam_->GetTrackedKeyPointsUn().size());
    add("inliers", tracked ? slam_->GetTrackingInliers() : 0);
    add("tracking_ms", runtime_ms);
    add("frames_submitted", submitted_);
    add("frames_tracked", tracked_);
    add("images_dropped", dropped_images_);
    add("imu_dropped", dropped_imu_);
    status_pub_->publish(message);
  }

  struct QueuedImage
  {
    int64_t stamp;
    Image::ConstSharedPtr message;
  };

  const std::string mode_;
  const Sensor sensor_;
  const bool stereo_;
  const bool rgbd_;
  const bool inertial_;
  const std::string world_frame_;
  const size_t image_limit_;
  const size_t imu_limit_;
  const int64_t pair_tolerance_ns_;
  const int64_t imu_offset_ns_;

  std::array<int64_t, 2> last_image_received_{-1, -1};
  int64_t last_imu_received_ = std::numeric_limits<int64_t>::min();
  std::array<std::deque<QueuedImage>, 2> images_;
  std::deque<ORB_SLAM3::IMU::Point> imu_;
  bool have_imu_history_ = false;
  bool imu_overflow_ = false;
  bool finished_ = false;
  size_t submitted_ = 0;
  size_t tracked_ = 0;
  size_t dropped_images_ = 0;
  size_t dropped_imu_ = 0;
  cv::Size image_size_;
  std::array<Rectification, 2> rectification_;
  cv::Ptr<cv::CLAHE> clahe_;
  fs::path output_dir_;
  std::ofstream online_;
  std::unique_ptr<ORB_SLAM3::System> slam_;
  rclcpp::Publisher<Pose>::SharedPtr pose_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
  rclcpp::Subscription<Image>::SharedPtr first_sub_, second_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
};
}  // namespace

namespace orb_slam3_ros2
{
rclcpp::Node::SharedPtr make_slam_node(const rclcpp::NodeOptions & options)
{
  return std::make_shared<SlamNode>(options);
}

int run_slam_node(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<SlamNode>();
    rclcpp::spin(node);
    node->finish();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("orb_slam3"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
}  // namespace orb_slam3_ros2
