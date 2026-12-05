#pragma once

#include <array>
#include <deque>
#include <future>
#include <string>
#include <unordered_map>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace auto_sound {

class AutoSoundNode : public rclcpp::Node {
 public:
  explicit AutoSoundNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

 private:
  struct SoundClip {
    std::string path{};
    std::string label{};
  };

  void OnPlateNumber(const std_msgs::msg::String::SharedPtr msg);
  void OnTimer();
  bool StartSoundAsync(const SoundClip& clip);
  void FinishSoundIfReady();

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr plate_number_sub_{};
  rclcpp::TimerBase::SharedPtr timer_{};
  bool enable_sound_{true};
  std::string audio_player_{};
  std::string plate_number_topic_{};
  double plate_repeat_suppression_sec_{1800.0};
  bool plate_sound_ready_{false};
  std::string plate_prefix_sound_path_{};
  std::string plate_suffix_sound_path_{};
  std::array<std::string, 10> digit_sound_paths_{};
  std::deque<SoundClip> plate_sound_queue_{};
  std::unordered_map<std::string, double> plate_last_queued_sec_{};
  std::future<int> sound_future_{};
};

}  // namespace auto_sound
