// Adds Gaussian noise to the stereo images.
//
// Gazebo Fortress's own camera <noise> has no effect in this setup, so the
// noise is applied here, with the same model: each pixel channel, in
// normalized intensity [0, 1], gets independent N(0, stddev) noise and is
// clipped.
//
//   /stereo/left/image_clean   (from the gz bridge)  ->  /stereo/left/image_raw
//   /stereo/right/image_clean  (from the gz bridge)  ->  /stereo/right/image_raw
//
// The header is kept, so stereo synchronization is not affected. With
// stddev = 0 the images are passed through unchanged.
//
// To keep up with 2 x 30 Hz images, the noise is drawn once into a bank of
// N_BANK frames (rounded to integers); each image uses a random bank frame
// at a random offset, so consecutive images get different noise.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

using sensor_msgs::msg::Image;

class CameraNoise : public rclcpp::Node
{
public:
  CameraNoise()
  : Node("camera_noise")
  {
    stddev_ = declare_parameter<double>("stddev", 0.007);
    const int seed = declare_parameter<int>("seed", 0);  // 0 -> random
    sigma_ = stddev_ * 255.0;

    const std::array<std::string, 2> sides{"left", "right"};
    for (size_t k = 0; k < sides.size(); ++k) {
      auto & cam = cams_[k];
      cam.name = sides[k];
      cam.rng.seed(seed == 0 ? std::random_device{}() : static_cast<unsigned>(seed + k));
      cam.pub = create_publisher<Image>("/stereo/" + sides[k] + "/image_raw", 10);
      cam.sub = create_subscription<Image>(
        "/stereo/" + sides[k] + "/image_clean", 10,
        [this, k](Image::UniquePtr msg) {callback(std::move(msg), cams_[k]);});
    }
    timer_ = create_wall_timer(std::chrono::seconds(10), [this]() {report();});
    t_report_ = now_wall();
    RCLCPP_INFO(get_logger(), "camera noise stddev = %.4f (normalized)", stddev_);
  }

private:
  static constexpr int N_BANK = 16;

  struct Camera
  {
    std::string name;
    std::mt19937 rng;
    std::vector<int16_t> bank;   // N_BANK * 2n values
    size_t n = 0;                // bytes per image
    int count = 0;
    rclcpp::Publisher<Image>::SharedPtr pub;
    rclcpp::Subscription<Image>::SharedPtr sub;
  };

  static double now_wall()
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void make_bank(Camera & cam, size_t n)
  {
    std::normal_distribution<float> dist(0.0f, static_cast<float>(sigma_));
    cam.n = n;
    cam.bank.resize(static_cast<size_t>(N_BANK) * 2 * n);
    for (auto & v : cam.bank) {
      v = static_cast<int16_t>(std::lround(dist(cam.rng)));
    }
  }

  void callback(Image::UniquePtr msg, Camera & cam)
  {
    const bool supported = msg->encoding == "rgb8" || msg->encoding == "bgr8" ||
      msg->encoding == "mono8" || msg->encoding == "rgba8" || msg->encoding == "bgra8";
    if (sigma_ > 0.0 && supported && !msg->data.empty()) {
      const size_t n = msg->data.size();
      if (cam.n != n) {
        make_bank(cam, n);
      }
      std::uniform_int_distribution<size_t> pick_frame(0, N_BANK - 1);
      std::uniform_int_distribution<size_t> pick_off(0, n - 1);
      const int16_t * noise = cam.bank.data() + pick_frame(cam.rng) * 2 * n + pick_off(cam.rng);
      uint8_t * px = msg->data.data();
      for (size_t i = 0; i < n; ++i) {
        const int v = static_cast<int>(px[i]) + noise[i];
        px[i] = static_cast<uint8_t>(std::clamp(v, 0, 255));
      }
    }
    cam.pub->publish(std::move(msg));
    ++cam.count;
  }

  void report()
  {
    const double t = now_wall();
    const double dt = t - t_report_;
    t_report_ = t;
    if (dt <= 0.0) {
      return;
    }
    RCLCPP_INFO(get_logger(), "images processed per second: left %.1f, right %.1f",
      cams_[0].count / dt, cams_[1].count / dt);
    cams_[0].count = cams_[1].count = 0;
  }

  double stddev_ = 0.0;
  double sigma_ = 0.0;
  double t_report_ = 0.0;
  std::array<Camera, 2> cams_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraNoise>());
  rclcpp::shutdown();
  return 0;
}
