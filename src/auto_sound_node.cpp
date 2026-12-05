#include "auto_sound/auto_sound_node.hpp"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace auto_sound {
namespace {

bool FileExists(const std::string& path) {
  std::ifstream file(path);
  return file.good();
}

std::string ShellQuote(const std::string& input) {
  std::string out = "'";
  for (const char c : input) {
    out += (c == '\'') ? "'\\''" : std::string(1, c);
  }
  return out + "'";
}

std::string ResolveSoundPath(const std::string& input,
                             const std::string& package_share) {
  if (input.empty() || input.front() == '/') {
    return input;
  }
  if (input.rfind("sounds/", 0) == 0) {
    return package_share + "/" + input;
  }
  return package_share + "/sounds/" + input;
}

std::string ExtractCommandName(const std::string& command) {
  const auto start = command.find_first_not_of(" \t");
  if (start == std::string::npos) {
    return {};
  }
  const auto end = command.find_first_of(" \t", start);
  return command.substr(start, end - start);
}

bool CommandExists(const std::string& command) {
  const std::string name = ExtractCommandName(command);
  if (name.empty()) {
    return false;
  }
  if (name.find('/') != std::string::npos) {
    return FileExists(name);
  }
  const std::string check = "command -v " + ShellQuote(name) + " >/dev/null 2>&1";
  return std::system(check.c_str()) == 0;
}

std::string DetectAudioPlayer() {
  struct Candidate {
    const char* binary;
    const char* command;
  };
  const Candidate candidates[] = {
      {"ffplay", "ffplay -nodisp -autoexit -loglevel error"},
      {"gst-play-1.0", "gst-play-1.0 --quiet --no-interactive"},
      {"mpg123", "mpg123 -q"},
      {"mpv", "mpv --no-video --really-quiet"},
      {"cvlc", "cvlc --intf dummy --play-and-exit --quiet"},
      {"play", "play -q"},
  };
  for (const auto& candidate : candidates) {
    if (CommandExists(candidate.binary)) {
      return candidate.command;
    }
  }
  return {};
}

}  // namespace

AutoSoundNode::AutoSoundNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("auto_sound_node", options) {
  enable_sound_ = declare_parameter<bool>("enable_sound", true);
  audio_player_ = declare_parameter<std::string>("audio_player", "auto");
  plate_number_topic_ =
      declare_parameter<std::string>("plate_number_topic", "plate_number");
  plate_repeat_suppression_sec_ =
      declare_parameter<double>("plate_repeat_suppression_sec", 1800.0);
  const auto plate_prefix_sound =
      declare_parameter<std::string>("plate_prefix_sound", "plate_prefix.mp3");
  const auto plate_suffix_sound =
      declare_parameter<std::string>("plate_suffix_sound", "plate_suffix.mp3");
  const auto digit_sound_directory =
      declare_parameter<std::string>("digit_sound_directory", "number");

  if (!std::isfinite(plate_repeat_suppression_sec_) ||
      plate_repeat_suppression_sec_ < 0.0) {
    RCLCPP_WARN(get_logger(),
                "plate_repeat_suppression_sec must be >= 0. Using 1800 seconds.");
    plate_repeat_suppression_sec_ = 1800.0;
  }

  if (enable_sound_ && audio_player_ == "auto") {
    audio_player_ = DetectAudioPlayer();
  }
  if (enable_sound_ &&
      (audio_player_.empty() || !CommandExists(audio_player_))) {
    RCLCPP_WARN(get_logger(),
                "No supported audio player found; plate announcements are disabled.");
    enable_sound_ = false;
  }

  const std::string package_share =
      ament_index_cpp::get_package_share_directory("auto_sound");
  plate_prefix_sound_path_ = ResolveSoundPath(plate_prefix_sound, package_share);
  plate_suffix_sound_path_ = ResolveSoundPath(plate_suffix_sound, package_share);
  plate_sound_ready_ = FileExists(plate_prefix_sound_path_) &&
                       FileExists(plate_suffix_sound_path_);
  for (std::size_t digit = 0; digit < digit_sound_paths_.size(); ++digit) {
    digit_sound_paths_[digit] = ResolveSoundPath(
        digit_sound_directory + "/" + std::to_string(digit) + ".mp3",
        package_share);
    plate_sound_ready_ = plate_sound_ready_ && FileExists(digit_sound_paths_[digit]);
  }
  if (!plate_sound_ready_) {
    RCLCPP_WARN(get_logger(),
                "Plate announcement files are incomplete; announcements are disabled.");
  }

  plate_number_sub_ = create_subscription<std_msgs::msg::String>(
      plate_number_topic_, rclcpp::QoS(10),
      [this](const std_msgs::msg::String::SharedPtr msg) { OnPlateNumber(msg); });
  timer_ = create_wall_timer(std::chrono::milliseconds(20),
                             std::bind(&AutoSoundNode::OnTimer, this));

  RCLCPP_INFO(get_logger(), "Listening for 3-digit plate numbers on '%s'.",
              plate_number_topic_.c_str());
}

void AutoSoundNode::OnPlateNumber(const std_msgs::msg::String::SharedPtr msg) {
  if (!msg || !enable_sound_ || !plate_sound_ready_) {
    return;
  }

  const std::string& number = msg->data;
  if (number.size() != 3 ||
      !std::all_of(number.begin(), number.end(),
                   [](unsigned char c) { return std::isdigit(c) != 0; })) {
    RCLCPP_WARN(get_logger(), "Ignoring invalid plate number '%s'; expected 3 digits.",
                number.c_str());
    return;
  }

  const double now_sec = now().seconds();
  const auto previous = plate_last_queued_sec_.find(number);
  if (previous != plate_last_queued_sec_.end() && now_sec >= previous->second &&
      now_sec - previous->second < plate_repeat_suppression_sec_) {
    return;
  }

  plate_sound_queue_.push_back({plate_prefix_sound_path_, "plate_prefix"});
  for (const char digit : number) {
    plate_sound_queue_.push_back(
        {digit_sound_paths_[static_cast<std::size_t>(digit - '0')],
         "plate_digit_" + std::string(1, digit)});
  }
  plate_sound_queue_.push_back({plate_suffix_sound_path_, "plate_suffix"});
  plate_last_queued_sec_[number] = now_sec;
  RCLCPP_INFO(get_logger(), "Queued plate announcement for %s.", number.c_str());
}

bool AutoSoundNode::StartSoundAsync(const SoundClip& clip) {
  if (sound_future_.valid() || clip.path.empty()) {
    return false;
  }
  const std::string command = audio_player_ + " " + ShellQuote(clip.path);
  const auto logger = get_logger();
  sound_future_ = std::async(std::launch::async, [logger, command, clip]() {
    RCLCPP_INFO(logger, "Playing %s: %s", clip.label.c_str(), clip.path.c_str());
    const int result = std::system(command.c_str());
    if (result != 0) {
      RCLCPP_WARN(logger, "Sound command failed (%s), code %d.",
                  clip.label.c_str(), result);
    }
    return result;
  });
  return true;
}

void AutoSoundNode::FinishSoundIfReady() {
  if (sound_future_.valid() &&
      sound_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    sound_future_.get();
    sound_future_ = std::future<int>();
  }
}

void AutoSoundNode::OnTimer() {
  FinishSoundIfReady();
  if (!sound_future_.valid() && !plate_sound_queue_.empty() &&
      StartSoundAsync(plate_sound_queue_.front())) {
    plate_sound_queue_.pop_front();
  }
}

}  // namespace auto_sound
