// Copyright 2026 voidrobot
// SPDX-License-Identifier: Apache-2.0

#ifdef BUILD_WITH_QIRP
#include <qrb_ros_transport_image_type/image.hpp>
#include <qrb_ros_transport_point_cloud2_type/point_cloud2.hpp>
#endif
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <realsense_benchmark/msg/stream_metrics.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace realsense_benchmark {

struct TopicMetrics {
  uint64_t count{0};
  uint64_t valid_fd_count{0};
  int last_width{0};
  int last_height{0};
  std::vector<double> delays_ms;
};

struct WindowSample {
  int64_t steady_ns{0};
  double interval_ms{-1.0};
  double latency_ms{0.0};
};

struct WindowStats {
  uint64_t frame_count{0};
  double hz{0.0};
  double jitter_ms{0.0};
  double max_interval_ms{0.0};
  double latency_ms{0.0};
  double latency_jitter_ms{0.0};
};

class LiveWindow {
public:
  void push(int64_t steady_ns, double latency_ms, double window_sec) {
    double interval_ms = -1.0;
    if (has_last_ && steady_ns >= last_steady_ns_) {
      interval_ms = static_cast<double>(steady_ns - last_steady_ns_) * 1e-6;
    }
    last_steady_ns_ = steady_ns;
    has_last_ = true;
    ++total_count_;
    samples_.push_back(WindowSample{steady_ns, interval_ms, latency_ms});
    prune(steady_ns, window_sec);
  }

  WindowStats snapshot(int64_t now_steady_ns, double window_sec) {
    prune(now_steady_ns, window_sec);
    WindowStats out;
    out.frame_count = total_count_;
    if (samples_.empty()) {
      return out;
    }
    if (samples_.size() >= 2) {
      const double span_sec =
          static_cast<double>(samples_.back().steady_ns - samples_.front().steady_ns) * 1e-9;
      if (span_sec > 1e-6) {
        out.hz = static_cast<double>(samples_.size() - 1) / span_sec;
      }
    }
    double iv_sum = 0.0, iv_sq = 0.0, iv_max = 0.0;
    size_t iv_cnt = 0;
    double lat_sum = 0.0, lat_sq = 0.0;
    for (const auto& s : samples_) {
      if (s.interval_ms >= 0.0) {
        iv_sum += s.interval_ms;
        iv_sq += s.interval_ms * s.interval_ms;
        if (s.interval_ms > iv_max) iv_max = s.interval_ms;
        ++iv_cnt;
      }
      lat_sum += s.latency_ms;
      lat_sq += s.latency_ms * s.latency_ms;
    }
    if (iv_cnt > 0) {
      const double mean = iv_sum / static_cast<double>(iv_cnt);
      out.jitter_ms = std::sqrt(std::max(0.0, (iv_sq / static_cast<double>(iv_cnt)) - mean * mean));
      out.max_interval_ms = iv_max;
    }
    const double lat_mean = lat_sum / static_cast<double>(samples_.size());
    out.latency_ms = lat_mean;
    out.latency_jitter_ms = std::sqrt(
        std::max(0.0, (lat_sq / static_cast<double>(samples_.size())) - lat_mean * lat_mean));
    return out;
  }

private:
  void prune(int64_t now_steady_ns, double window_sec) {
    const int64_t cutoff_ns = now_steady_ns - static_cast<int64_t>(window_sec * 1e9);
    while (!samples_.empty() && samples_.front().steady_ns < cutoff_ns) {
      samples_.pop_front();
    }
  }

  uint64_t total_count_{0};
  bool has_last_{false};
  int64_t last_steady_ns_{0};
  std::deque<WindowSample> samples_;
};

struct CpuSnapshot {
  double camera_cpu_pct{0.0};
  double system_cpu_pct{0.0};
  int32_t camera_pid{-1};
  std::string camera_process_name;
  uint32_t cpu_core_count{1};
};

class CpuSampler {
public:
  CpuSampler()
      : clk_tck_(static_cast<double>(::sysconf(_SC_CLK_TCK))),
        core_count_(std::max<uint32_t>(1u, std::thread::hardware_concurrency())),
        self_pid_(static_cast<int32_t>(::getpid())) {
    if (clk_tck_ <= 0.0) clk_tck_ = 100.0;
    cached_.cpu_core_count = core_count_;
  }

  CpuSnapshot sample(int64_t now_steady_ns) {
    if (last_sample_ns_ != 0 && (now_steady_ns - last_sample_ns_) < 450000000LL) {
      return cached_;
    }
    const double dt_sec =
        last_sample_ns_ != 0 ? static_cast<double>(now_steady_ns - last_sample_ns_) * 1e-9 : 0.0;
    last_sample_ns_ = now_steady_ns;

    uint64_t sys_busy = 0, sys_total = 0;
    if (read_system_ticks(sys_busy, sys_total)) {
      if (has_prev_sys_ && sys_total > prev_sys_total_) {
        const uint64_t d_busy = sys_busy >= prev_sys_busy_ ? (sys_busy - prev_sys_busy_) : 0;
        cached_.system_cpu_pct = std::clamp(
            static_cast<double>(d_busy) / static_cast<double>(sys_total - prev_sys_total_) * 100.0,
            0.0, 100.0);
      }
      prev_sys_busy_ = sys_busy;
      prev_sys_total_ = sys_total;
      has_prev_sys_ = true;
    }

    uint64_t proc_ticks = 0;
    bool pid_alive = (tracked_pid_ > 0) && read_proc_ticks(tracked_pid_, proc_ticks);
    if (!pid_alive) {
      if (tracked_pid_ > 0) {
        tracked_pid_ = -1;
        tracked_name_.clear();
        has_prev_proc_ = false;
        cached_.camera_cpu_pct = 0.0;
        cached_.camera_pid = -1;
        cached_.camera_process_name.clear();
      }
      if (last_scan_ns_ == 0 || (now_steady_ns - last_scan_ns_) >= 2000000000LL) {
        last_scan_ns_ = now_steady_ns;
        discover_camera_process();
        if (tracked_pid_ > 0) {
          pid_alive = read_proc_ticks(tracked_pid_, proc_ticks);
        }
      }
    }

    if (pid_alive) {
      uint64_t combined_ticks = proc_ticks;
      std::string display_name = tracked_name_;
      if (tracked_pid_ != self_pid_) {
        uint64_t self_ticks = 0;
        if (read_proc_ticks(self_pid_, self_ticks)) {
          combined_ticks += self_ticks;
        }
        display_name += " + consumer";
      } else {
        display_name += " (intra)";
      }
      if (has_prev_proc_ && dt_sec > 0.05 && combined_ticks >= prev_proc_ticks_) {
        cached_.camera_cpu_pct = std::max(
            0.0, (static_cast<double>(combined_ticks - prev_proc_ticks_) / clk_tck_) / dt_sec * 100.0);
      }
      prev_proc_ticks_ = combined_ticks;
      has_prev_proc_ = true;
      cached_.camera_pid = tracked_pid_;
      cached_.camera_process_name = display_name;
    }

    cached_.cpu_core_count = core_count_;
    return cached_;
  }

private:
  static bool read_system_ticks(uint64_t& busy_out, uint64_t& total_out) {
    std::ifstream f("/proc/stat");
    std::string label;
    uint64_t user = 0, nice = 0, system = 0, idle = 0, iowait = 0, irq = 0, softirq = 0, steal = 0;
    if (!(f >> label >> user >> nice >> system >> idle >> iowait >> irq >> softirq >> steal) || label != "cpu") {
      return false;
    }
    const uint64_t non_idle = user + nice + system + irq + softirq + steal;
    busy_out = non_idle;
    total_out = idle + iowait + non_idle;
    return true;
  }

  static bool read_proc_ticks(int32_t pid, uint64_t& ticks_out) {
    std::ifstream f("/proc/" + std::to_string(pid) + "/stat");
    std::string line;
    if (!std::getline(f, line)) return false;
    const auto rparen = line.rfind(')');
    if (rparen == std::string::npos || rparen + 2 >= line.size()) return false;
    std::istringstream iss(line.substr(rparen + 2));
    std::string tok;
    uint64_t utime = 0, stime = 0;
    for (int i = 0; i <= 12; ++i) {
      if (!(iss >> tok)) return false;
      if (i == 11) utime = std::stoull(tok);
      else if (i == 12) stime = std::stoull(tok);
    }
    ticks_out = utime + stime;
    return true;
  }

  static bool is_all_digits(const std::string& s) {
    return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) { return std::isdigit(c); });
  }

  static std::string inspect_container_maps(int32_t pid) {
    std::ifstream f("/proc/" + std::to_string(pid) + "/maps");
    std::string line;
    bool has_rsros = false;
    while (std::getline(f, line)) {
      if (line.find("librealsense_qcom_bolt") != std::string::npos) return "realsense_qcom_bolt";
      if (line.find("librealsense2_camera") != std::string::npos) has_rsros = true;
    }
    return has_rsros ? "realsense2_camera" : "";
  }

  void discover_camera_process() {
    // Prefer own process first in Intra-Process (component_container_mt) cases.
    if (self_pid_ > 0) {
      std::string self_detected = inspect_container_maps(self_pid_);
      if (!self_detected.empty()) {
        tracked_pid_ = self_pid_;
        tracked_name_ = self_detected;
        has_prev_proc_ = false;
        return;
      }
    }

    namespace fs = std::filesystem;
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator("/proc", ec)) {
      const std::string name = entry.path().filename().string();
      if (!is_all_digits(name)) continue;
      int32_t pid = -1;
      try {
        pid = std::stoi(name);
      } catch (...) {
        continue;
      }
      std::ifstream cf(entry.path() / "comm");
      std::string comm;
      if (!std::getline(cf, comm)) continue;
      if (comm.rfind("realsense_qcom_", 0) == 0) {
        tracked_pid_ = pid;
        tracked_name_ = "realsense_qcom_bolt";
        has_prev_proc_ = false;
        return;
      }
      if (comm.rfind("realsense2_came", 0) == 0) {
        tracked_pid_ = pid;
        tracked_name_ = "realsense2_camera";
        has_prev_proc_ = false;
        return;
      }
      if (comm.rfind("component_conta", 0) == 0) {
        std::string detected = inspect_container_maps(pid);
        if (!detected.empty()) {
          tracked_pid_ = pid;
          tracked_name_ = detected;
          has_prev_proc_ = false;
          return;
        }
      }
    }
  }

  double clk_tck_{100.0};
  uint32_t core_count_{1};
  int32_t self_pid_{-1};
  int64_t last_sample_ns_{0};
  int64_t last_scan_ns_{0};
  bool has_prev_sys_{false};
  uint64_t prev_sys_busy_{0};
  uint64_t prev_sys_total_{0};
  int32_t tracked_pid_{-1};
  std::string tracked_name_;
  bool has_prev_proc_{false};
  uint64_t prev_proc_ticks_{0};
  CpuSnapshot cached_;
};

static std::string json_escape(const std::string& input) {
  std::string out;
  out.reserve(input.size() + 8);
  for (unsigned char c : input) {
    switch (c) {
      case '"':  out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", c);
          out += buf;
        } else {
          out.push_back(static_cast<char>(c));
        }
    }
  }
  return out;
}

class RealsenseBenchNode : public rclcpp::Node {
public:
  explicit RealsenseBenchNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("realsense_bench", options) {
    warmup_sec_ = this->declare_parameter<double>("warmup_sec", 8.0);
    measure_sec_ = this->declare_parameter<double>("measure_sec", 30.0);
    out_json_ = this->declare_parameter<std::string>(
        "out_json", "/tmp/bench_realsense.json");
    stream_mode_ = this->declare_parameter<std::string>("stream_mode", "rgbd");
    color_topic_ = this->declare_parameter<std::string>("color_topic", "/camera/camera/color/image_raw");
    aligned_topic_ = this->declare_parameter<std::string>(
        "aligned_depth_topic", "/camera/camera/aligned_depth_to_color/image_raw");
    pc_topic_ = this->declare_parameter<std::string>("pointcloud_topic", "/camera/camera/depth/color/points");
    infra1_topic_ = this->declare_parameter<std::string>("infra1_topic", "/camera/camera/infra1/image_rect_raw");
    infra2_topic_ = this->declare_parameter<std::string>("infra2_topic", "/camera/camera/infra2/image_rect_raw");
    metrics_topic_ = this->declare_parameter<std::string>("metrics_topic", "/monitor/stream_metrics");
    use_standard_msgs_ = this->declare_parameter<bool>("use_standard_msgs", false);
    aligned_use_standard_msgs_ = this->declare_parameter<bool>("aligned_depth_use_standard_msgs", true);
    use_best_effort_ = this->declare_parameter<bool>("use_best_effort", false);
    enable_preview_ = this->declare_parameter<bool>("enable_preview", false);
    preview_image_topic_ = this->declare_parameter<std::string>(
        "preview_image_topic", "/preview/color/image_raw");
    preview_pc_topic_ = this->declare_parameter<std::string>(
        "preview_pointcloud_topic", "/preview/points");
    preview_image_hz_ = this->declare_parameter<double>("preview_image_hz", 30.0);
    preview_image_stride_ = std::max<int>(
        1, static_cast<int>(this->declare_parameter<int>("preview_image_stride", 2)));
    preview_pc_hz_ = this->declare_parameter<double>("preview_pc_hz", 30.0);
    preview_pc_stride_ = std::max<int>(
        1, static_cast<int>(this->declare_parameter<int>("preview_pc_stride", 19)));

#ifndef BUILD_WITH_QIRP
    if (!use_standard_msgs_) {
      RCLCPP_WARN(
          this->get_logger(),
          "use_standard_msgs=false requested, but realsense_benchmark was built with BUILD_WITH_QIRP=OFF; "
          "falling back to standard sensor_msgs.");
      use_standard_msgs_ = true;
    }
#endif

    if (stream_mode_ != "rgbd" && stream_mode_ != "color" && stream_mode_ != "ir_stereo") {
      throw std::invalid_argument("Unsupported stream_mode: " + stream_mode_ + " (expected rgbd|color|ir_stereo)");
    }

    cb_group_color_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cb_group_aligned_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cb_group_pc_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::QoS qos = use_best_effort_
        ? rclcpp::QoS(rclcpp::KeepLast(2)).best_effort().durability_volatile()
        : rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();

    pub_metrics_ = this->create_publisher<realsense_benchmark::msg::StreamMetrics>(
        metrics_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile());

    if (enable_preview_) {
      const rclcpp::QoS preview_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
      if (preview_image_hz_ > 0.0 && !preview_image_topic_.empty() && stream_mode_ != "ir_stereo") {
        cb_group_preview_img_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        pub_preview_img_ = this->create_publisher<sensor_msgs::msg::Image>(preview_image_topic_, preview_qos);
        const auto img_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / preview_image_hz_));
        timer_preview_img_ = this->create_wall_timer(
            img_period, std::bind(&RealsenseBenchNode::on_preview_image_timer, this), cb_group_preview_img_);
      }
      if (preview_pc_hz_ > 0.0 && !preview_pc_topic_.empty() && stream_mode_ == "rgbd") {
        cb_group_preview_pc_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        pub_preview_pc_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(preview_pc_topic_, preview_qos);
        const auto pc_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / preview_pc_hz_));
        timer_preview_pc_ = this->create_wall_timer(
            pc_period, std::bind(&RealsenseBenchNode::on_preview_pc_timer, this), cb_group_preview_pc_);
      }
    }

    rclcpp::SubscriptionOptions color_opt;
    color_opt.callback_group = cb_group_color_;
    rclcpp::SubscriptionOptions aligned_opt;
    aligned_opt.callback_group = cb_group_aligned_;
    rclcpp::SubscriptionOptions pc_opt;
    pc_opt.callback_group = cb_group_pc_;

    if (stream_mode_ == "ir_stereo") {
      sub_std_infra1_ = this->create_subscription<sensor_msgs::msg::Image>(
          infra1_topic_, qos,
          [this](sensor_msgs::msg::Image::UniquePtr msg) {
            record_metric(
                infra1_m_, infra1_mu_, &color_win_, msg->header.stamp, false,
                static_cast<int>(msg->width), static_cast<int>(msg->height));
          },
          color_opt);

      sub_std_infra2_ = this->create_subscription<sensor_msgs::msg::Image>(
          infra2_topic_, qos,
          [this](sensor_msgs::msg::Image::UniquePtr msg) {
            record_metric(
                infra2_m_, infra2_mu_, &pc_win_, msg->header.stamp, false,
                static_cast<int>(msg->width), static_cast<int>(msg->height));
          },
          aligned_opt);
    } else if (stream_mode_ == "color") {
      if (use_standard_msgs_) {
        sub_std_color_ = this->create_subscription<sensor_msgs::msg::Image>(
            color_topic_, qos,
            [this](sensor_msgs::msg::Image::UniquePtr msg) {
              record_metric(
                  color_m_, color_mu_, &color_win_, msg->header.stamp, false,
                  static_cast<int>(msg->width), static_cast<int>(msg->height));
              if (pub_preview_img_) {
                sensor_msgs::msg::Image::UniquePtr old;
                std::lock_guard<std::mutex> lk(preview_img_mu_);
                old = std::exchange(latest_std_image_, std::move(msg));
              }
            },
            color_opt);
      }
#ifdef BUILD_WITH_QIRP
      else {
        sub_color_ = this->create_subscription<qrb_ros::transport::type::Image>(
            color_topic_, qos,
            [this](std::unique_ptr<qrb_ros::transport::type::Image> msg) {
              record_metric(
                  color_m_, color_mu_, &color_win_, msg->header.stamp, msg->dmabuf && msg->dmabuf->fd() > 0,
                  msg->width, msg->height);
              if (pub_preview_img_) {
                std::unique_ptr<qrb_ros::transport::type::Image> old;
                std::lock_guard<std::mutex> lk(preview_img_mu_);
                old = std::exchange(latest_qirp_image_, std::move(msg));
              }
            },
            color_opt);
      }
#endif
    } else if (use_standard_msgs_) {
      sub_std_color_ = this->create_subscription<sensor_msgs::msg::Image>(
          color_topic_, qos,
          [this](sensor_msgs::msg::Image::UniquePtr msg) {
            record_metric(
                color_m_, color_mu_, &color_win_, msg->header.stamp, false,
                static_cast<int>(msg->width), static_cast<int>(msg->height));
            if (pub_preview_img_) {
              sensor_msgs::msg::Image::UniquePtr old;
              std::lock_guard<std::mutex> lk(preview_img_mu_);
              old = std::exchange(latest_std_image_, std::move(msg));
            }
          },
          color_opt);

      sub_std_aligned_ = this->create_subscription<sensor_msgs::msg::Image>(
          aligned_topic_, qos,
          [this](sensor_msgs::msg::Image::UniquePtr msg) {
            record_metric(
                aligned_m_, aligned_mu_, &aligned_win_, msg->header.stamp, false,
                static_cast<int>(msg->width), static_cast<int>(msg->height));
          },
          aligned_opt);

      sub_std_pc_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          pc_topic_, qos,
          [this](sensor_msgs::msg::PointCloud2::UniquePtr msg) {
            record_metric(
                pc_m_, pc_mu_, &pc_win_, msg->header.stamp, false,
                static_cast<int>(msg->width), static_cast<int>(msg->height));
            if (pub_preview_pc_) {
              sensor_msgs::msg::PointCloud2::UniquePtr old;
              std::lock_guard<std::mutex> lk(preview_pc_mu_);
              old = std::exchange(latest_std_pc_, std::move(msg));
            }
          },
          pc_opt);
    }
#ifdef BUILD_WITH_QIRP
    else {
      sub_color_ = this->create_subscription<qrb_ros::transport::type::Image>(
          color_topic_, qos,
          [this](std::unique_ptr<qrb_ros::transport::type::Image> msg) {
            record_metric(
                color_m_, color_mu_, &color_win_, msg->header.stamp, msg->dmabuf && msg->dmabuf->fd() > 0,
                msg->width, msg->height);
            if (pub_preview_img_) {
              std::unique_ptr<qrb_ros::transport::type::Image> old;
              std::lock_guard<std::mutex> lk(preview_img_mu_);
              old = std::exchange(latest_qirp_image_, std::move(msg));
            }
          },
          color_opt);

      if (aligned_use_standard_msgs_) {
        sub_std_aligned_ = this->create_subscription<sensor_msgs::msg::Image>(
            aligned_topic_, qos,
            [this](sensor_msgs::msg::Image::UniquePtr msg) {
              record_metric(
                  aligned_m_, aligned_mu_, &aligned_win_, msg->header.stamp, false,
                  static_cast<int>(msg->width), static_cast<int>(msg->height));
            },
            aligned_opt);
      } else {
        sub_aligned_ = this->create_subscription<qrb_ros::transport::type::Image>(
            aligned_topic_, qos,
            [this](std::unique_ptr<qrb_ros::transport::type::Image> msg) {
              record_metric(
                  aligned_m_, aligned_mu_, &aligned_win_, msg->header.stamp, msg->dmabuf && msg->dmabuf->fd() > 0,
                  msg->width, msg->height);
            },
            aligned_opt);
      }

      sub_pc_ = this->create_subscription<qrb_ros::transport::type::PointCloud2>(
          pc_topic_, qos,
          [this](std::unique_ptr<qrb_ros::transport::type::PointCloud2> msg) {
            record_metric(
                pc_m_, pc_mu_, &pc_win_, msg->header.stamp, msg->data_fd && msg->data_fd->fd() > 0,
                static_cast<int>(msg->width), static_cast<int>(msg->height));
            if (pub_preview_pc_) {
              std::unique_ptr<qrb_ros::transport::type::PointCloud2> old;
              std::lock_guard<std::mutex> lk(preview_pc_mu_);
              old = std::exchange(latest_qirp_pc_, std::move(msg));
            }
          },
          pc_opt);
    }
#endif

    start_time_ = std::chrono::steady_clock::now();
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(200),
        std::bind(&RealsenseBenchNode::on_timer, this));

    RCLCPP_INFO(
        this->get_logger(),
        "RealsenseBenchNode started (stream_mode=%s, mode=%s, preview=%s, warmup=%.1fs, measure=%.1fs, out=%s)",
        stream_mode_.c_str(),
        use_standard_msgs_ ? "standard_msgs" : "qirp_zero_copy",
        enable_preview_ ? "on" : "off",
        warmup_sec_, measure_sec_, out_json_.c_str());
  }

private:
  static int64_t steady_now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  void record_metric(
      TopicMetrics& m, std::mutex& mu, LiveWindow* win,
      const builtin_interfaces::msg::Time& stamp, bool fd_ok, int w, int h) {
    const auto now_steady = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now_steady - start_time_).count();
    const auto now_t = this->now();
    const rclcpp::Time msg_t(stamp, this->get_clock()->get_clock_type());
    const double delay_ms = (now_t - msg_t).seconds() * 1000.0;

    if (win != nullptr) {
      const int64_t ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             now_steady.time_since_epoch())
                             .count();
      std::lock_guard<std::mutex> lk(win_mu_);
      win->push(ns, delay_ms, 2.0);
    }

    if (elapsed < warmup_sec_ || finished_.load(std::memory_order_acquire)) {
      return;
    }

    std::lock_guard<std::mutex> lk(mu);
    m.count++;
    if (fd_ok) m.valid_fd_count++;
    m.last_width = w;
    m.last_height = h;
    m.delays_ms.push_back(delay_ms);
  }

  void publish_live_telemetry() {
    const int64_t now_ns = steady_now_ns();
    WindowStats c_stats, a_stats, p_stats;
    {
      std::lock_guard<std::mutex> lk(win_mu_);
      c_stats = color_win_.snapshot(now_ns, 2.0);
      a_stats = aligned_win_.snapshot(now_ns, 2.0);
      p_stats = pc_win_.snapshot(now_ns, 2.0);
    }
    const CpuSnapshot cpu = cpu_sampler_.sample(now_ns);

    realsense_benchmark::msg::StreamMetrics msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "realsense_bench";
    msg.window_sec = 2.0;
    msg.color_frame_count = c_stats.frame_count;
    msg.color_hz = c_stats.hz;
    msg.color_jitter_ms = c_stats.jitter_ms;
    msg.color_max_interval_ms = c_stats.max_interval_ms;
    msg.color_latency_ms = c_stats.latency_ms;
    msg.color_latency_jitter_ms = c_stats.latency_jitter_ms;
    msg.aligned_frame_count = a_stats.frame_count;
    msg.aligned_hz = a_stats.hz;
    msg.aligned_jitter_ms = a_stats.jitter_ms;
    msg.aligned_max_interval_ms = a_stats.max_interval_ms;
    msg.aligned_latency_ms = a_stats.latency_ms;
    msg.aligned_latency_jitter_ms = a_stats.latency_jitter_ms;
    msg.pc_frame_count = p_stats.frame_count;
    msg.pc_hz = p_stats.hz;
    msg.pc_jitter_ms = p_stats.jitter_ms;
    msg.pc_max_interval_ms = p_stats.max_interval_ms;
    msg.pc_latency_ms = p_stats.latency_ms;
    msg.pc_latency_jitter_ms = p_stats.latency_jitter_ms;
    msg.camera_cpu_pct = cpu.camera_cpu_pct;
    msg.system_cpu_pct = cpu.system_cpu_pct;
    msg.camera_pid = cpu.camera_pid;
    msg.camera_process_name = cpu.camera_process_name;
    msg.cpu_core_count = cpu.cpu_core_count;
    pub_metrics_->publish(msg);
  }

  static double avg_v(const std::vector<double>& v) {
    if (v.empty()) return 0.0;
    return std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
  }

  static double p95_v(std::vector<double> v) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    size_t idx = static_cast<size_t>(0.95 * static_cast<double>(v.size() - 1));
    return v[idx];
  }

  static size_t bytes_per_pixel(const std::string& enc) {
    if (enc == "rgb8" || enc == "bgr8") return 3;
    if (enc == "rgba8" || enc == "bgra8") return 4;
    if (enc == "mono8" || enc == "8UC1") return 1;
    if (enc == "16UC1" || enc == "mono16") return 2;
    return 0;
  }

  void publish_strided_image(const sensor_msgs::msg::Image& msg) {
    if (!pub_preview_img_ || msg.width == 0 || msg.height == 0) return;
    const size_t bpp = bytes_per_pixel(msg.encoding);
    const size_t stride = static_cast<size_t>(preview_image_stride_);
    if (stride <= 1 || bpp == 0 || msg.step < msg.width * bpp) {
      pub_preview_img_->publish(msg);
      return;
    }

    const size_t dst_w = (static_cast<size_t>(msg.width) + stride - 1) / stride;
    const size_t dst_h = (static_cast<size_t>(msg.height) + stride - 1) / stride;
    const size_t dst_step = dst_w * bpp;

    auto out = std::make_unique<sensor_msgs::msg::Image>();
    out->header = msg.header;
    out->encoding = msg.encoding;
    out->is_bigendian = msg.is_bigendian;
    out->width = static_cast<uint32_t>(dst_w);
    out->height = static_cast<uint32_t>(dst_h);
    out->step = static_cast<uint32_t>(dst_step);
    out->data.resize(dst_h * dst_step);

    const uint8_t* src = msg.data.data();
    const size_t src_size = msg.data.size();
    uint8_t* dst = out->data.data();

    for (size_t dy = 0; dy < dst_h; ++dy) {
      const size_t sy = dy * stride;
      const size_t src_row_off = sy * static_cast<size_t>(msg.step);
      if (src_row_off + static_cast<size_t>(msg.width) * bpp > src_size) break;
      const uint8_t* src_row = src + src_row_off;
      uint8_t* dst_row = dst + dy * dst_step;
      for (size_t dx = 0; dx < dst_w; ++dx) {
        std::memcpy(dst_row + dx * bpp, src_row + (dx * stride) * bpp, bpp);
      }
    }

    pub_preview_img_->publish(std::move(out));
  }

  void on_preview_image_timer() {
    if (!pub_preview_img_ || finished_.load(std::memory_order_acquire)) return;
    if (use_standard_msgs_) {
      sensor_msgs::msg::Image::UniquePtr msg;
      {
        std::lock_guard<std::mutex> lk(preview_img_mu_);
        msg = std::exchange(latest_std_image_, nullptr);
      }
      if (!msg) return;
      publish_strided_image(*msg);
      return;
    }
#ifdef BUILD_WITH_QIRP
    std::unique_ptr<qrb_ros::transport::type::Image> qmsg;
    {
      std::lock_guard<std::mutex> lk(preview_img_mu_);
      qmsg = std::exchange(latest_qirp_image_, nullptr);
    }
    if (!qmsg || !qmsg->dmabuf || qmsg->width <= 0 || qmsg->height <= 0) return;

    sensor_msgs::msg::Image converted;
    rclcpp::TypeAdapter<qrb_ros::transport::type::Image, sensor_msgs::msg::Image>::convert_to_ros_message(
        *qmsg, converted);
    publish_strided_image(converted);
#endif
  }

  void publish_strided_pc_buffer(
      const std_msgs::msg::Header& header,
      uint32_t width, uint32_t height,
      const std::vector<sensor_msgs::msg::PointField>& fields,
      bool is_bigendian, uint32_t point_step, uint32_t row_step, bool is_dense,
      const uint8_t* src_ptr, size_t src_bytes) {
    if (!pub_preview_pc_ || point_step == 0 || src_ptr == nullptr || src_bytes == 0) return;
    const size_t stride = static_cast<size_t>(preview_pc_stride_);
    const size_t pstep = point_step;

    auto out = std::make_unique<sensor_msgs::msg::PointCloud2>();
    out->header = header;
    out->fields = fields;
    out->is_bigendian = is_bigendian;
    out->point_step = point_step;
    out->is_dense = is_dense;

    if (height > 1 && stride > 1) {
      // Ordered 2D point cloud: uniform horizontal and vertical striding.
      const size_t step_2d = std::max<size_t>(
          2, static_cast<size_t>(std::lround(std::sqrt(static_cast<double>(stride)))));
      const size_t rstep = row_step >= width * pstep ? static_cast<size_t>(row_step) : static_cast<size_t>(width) * pstep;
      const size_t dst_w = (static_cast<size_t>(width) + step_2d - 1) / step_2d;
      const size_t dst_h = (static_cast<size_t>(height) + step_2d - 1) / step_2d;
      const size_t dst_rstep = dst_w * pstep;
      out->width = static_cast<uint32_t>(dst_w);
      out->height = static_cast<uint32_t>(dst_h);
      out->row_step = static_cast<uint32_t>(dst_rstep);
      out->data.resize(dst_h * dst_rstep);
      uint8_t* dst_ptr = out->data.data();
      for (size_t dy = 0; dy < dst_h; ++dy) {
        const size_t sy = dy * step_2d;
        const size_t src_row_off = sy * rstep;
        if (src_row_off + static_cast<size_t>(width) * pstep > src_bytes) break;
        const uint8_t* src_row = src_ptr + src_row_off;
        uint8_t* dst_row = dst_ptr + dy * dst_rstep;
        for (size_t dx = 0; dx < dst_w; ++dx) {
          std::memcpy(dst_row + dx * pstep, src_row + (dx * step_2d) * pstep, pstep);
        }
      }
      pub_preview_pc_->publish(std::move(out));
      return;
    }

    // Unordered 1D point cloud (or stride == 1): uniform 1D striding (coprime stride avoids vertical striping).
    const size_t total_points = static_cast<size_t>(width) * static_cast<size_t>(height);
    const size_t max_points = src_bytes / pstep;
    const size_t valid_points = std::min(total_points, max_points);
    const size_t out_points = (stride <= 1) ? valid_points : ((valid_points + stride - 1) / stride);

    out->height = (stride <= 1) ? height : 1;
    out->width = (stride <= 1) ? width : static_cast<uint32_t>(out_points);
    out->row_step = static_cast<uint32_t>(out->width * pstep);
    out->data.resize(out_points * pstep);

    uint8_t* dst_ptr = out->data.data();
    if (stride <= 1) {
      std::memcpy(dst_ptr, src_ptr, valid_points * pstep);
    } else {
      for (size_t i = 0, j = 0; i < valid_points; i += stride, ++j) {
        std::memcpy(dst_ptr + j * pstep, src_ptr + i * pstep, pstep);
      }
    }
    pub_preview_pc_->publish(std::move(out));
  }

  void publish_strided_pc(const sensor_msgs::msg::PointCloud2& msg) {
    publish_strided_pc_buffer(
        msg.header, msg.width, msg.height, msg.fields, msg.is_bigendian,
        msg.point_step, msg.row_step, msg.is_dense,
        msg.data.data(), msg.data.size());
  }

  void on_preview_pc_timer() {
    if (!pub_preview_pc_ || finished_.load(std::memory_order_acquire)) return;
    if (use_standard_msgs_) {
      sensor_msgs::msg::PointCloud2::UniquePtr msg;
      {
        std::lock_guard<std::mutex> lk(preview_pc_mu_);
        msg = std::exchange(latest_std_pc_, nullptr);
      }
      if (!msg) return;
      publish_strided_pc(*msg);
      return;
    }
#ifdef BUILD_WITH_QIRP
    std::unique_ptr<qrb_ros::transport::type::PointCloud2> qmsg;
    {
      std::lock_guard<std::mutex> lk(preview_pc_mu_);
      qmsg = std::exchange(latest_qirp_pc_, nullptr);
    }
    if (!qmsg || !qmsg->data_fd || qmsg->width == 0 || qmsg->height == 0 || qmsg->point_step == 0) {
      return;
    }

    auto& dmabuf = qmsg->data_fd;
    const bool already_mapped = (dmabuf->addr() != nullptr);
    if (!already_mapped && !dmabuf->map()) {
      return;
    }
    dmabuf->sync_start();

    publish_strided_pc_buffer(
        qmsg->header, qmsg->width, qmsg->height, qmsg->fields, qmsg->is_bigendian,
        qmsg->point_step, qmsg->row_step, qmsg->is_dense,
        static_cast<const uint8_t*>(dmabuf->addr()), static_cast<size_t>(dmabuf->size()));

    dmabuf->sync_end();
    if (!already_mapped) {
      dmabuf->unmap();
    }
#endif
  }

  void on_timer() {
    publish_live_telemetry();

    auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time_).count();
    if (elapsed < warmup_sec_ + measure_sec_ || finished_.exchange(true, std::memory_order_acq_rel)) {
      return;
    }
    timer_->cancel();
    if (timer_preview_img_) timer_preview_img_->cancel();
    if (timer_preview_pc_) timer_preview_pc_->cancel();
    {
      std::lock_guard<std::mutex> lk(preview_img_mu_);
      latest_std_image_.reset();
#ifdef BUILD_WITH_QIRP
      latest_qirp_image_.reset();
#endif
    }
    {
      std::lock_guard<std::mutex> lk(preview_pc_mu_);
      latest_std_pc_.reset();
#ifdef BUILD_WITH_QIRP
      latest_qirp_pc_.reset();
#endif
    }

    std::scoped_lock lk(color_mu_, aligned_mu_, pc_mu_, infra1_mu_, infra2_mu_);
    double dur = elapsed - warmup_sec_;

    auto calc_hz = [dur](uint64_t count) {
      return dur > 0.0 ? static_cast<double>(count) / dur : 0.0;
    };

    auto write_topic = [&](std::ostream& os, const std::string& name, const TopicMetrics& m, bool comma) {
      double hz = calc_hz(m.count);
      os << "    \"" << json_escape(name) << "\": {\n"
         << "      \"width\": " << m.last_width << ",\n"
         << "      \"height\": " << m.last_height << ",\n"
         << "      \"count\": " << m.count << ",\n"
         << "      \"valid_dmabuf_fd_count\": " << m.valid_fd_count << ",\n"
         << "      \"hz\": " << std::fixed << std::setprecision(2) << hz << ",\n"
         << "      \"delay_ms_avg\": " << std::setprecision(3) << avg_v(m.delays_ms) << ",\n"
         << "      \"delay_ms_p95\": " << std::setprecision(3) << p95_v(m.delays_ms) << "\n"
         << "    }" << (comma ? "," : "") << "\n";
    };

    const std::string tmp_json = out_json_ + ".tmp";
    std::ofstream jf(tmp_json);
    if (!jf.is_open()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open output JSON file: %s", tmp_json.c_str());
    } else {
      jf << "{\n"
         << "  \"measure_sec\": " << std::fixed << std::setprecision(2) << dur << ",\n"
         << "  \"stream_mode\": \"" << json_escape(stream_mode_) << "\",\n"
         << "  \"mode\": \"" << (use_standard_msgs_ ? "standard_msgs" : "qirp_zero_copy") << "\",\n"
         << "  \"topics\": {\n";
      if (stream_mode_ == "color") {
        write_topic(jf, color_topic_, color_m_, false);
      } else if (stream_mode_ == "ir_stereo") {
        write_topic(jf, infra1_topic_, infra1_m_, true);
        write_topic(jf, infra2_topic_, infra2_m_, false);
      } else {
        write_topic(jf, color_topic_, color_m_, true);
        write_topic(jf, aligned_topic_, aligned_m_, true);
        write_topic(jf, pc_topic_, pc_m_, false);
      }
      jf << "  }\n}\n";
      jf.close();
      if (std::rename(tmp_json.c_str(), out_json_.c_str()) != 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to rename %s -> %s", tmp_json.c_str(), out_json_.c_str());
      }
    }

    if (stream_mode_ == "color") {
      RCLCPP_INFO(
          this->get_logger(),
          "BENCH_DONE | Color(%dx%d)=%.2fHz (fd=%lu, avg=%.2fms)",
          color_m_.last_width, color_m_.last_height, calc_hz(color_m_.count),
          static_cast<unsigned long>(color_m_.valid_fd_count), avg_v(color_m_.delays_ms));
    } else if (stream_mode_ == "ir_stereo") {
      RCLCPP_INFO(
          this->get_logger(),
          "BENCH_DONE | IR1(%dx%d)=%.2fHz (avg=%.2fms) | IR2(%dx%d)=%.2fHz (avg=%.2fms)",
          infra1_m_.last_width, infra1_m_.last_height, calc_hz(infra1_m_.count), avg_v(infra1_m_.delays_ms),
          infra2_m_.last_width, infra2_m_.last_height, calc_hz(infra2_m_.count), avg_v(infra2_m_.delays_ms));
    } else {
      RCLCPP_INFO(
          this->get_logger(),
          "BENCH_DONE | Color(%dx%d)=%.2fHz (fd=%lu, avg=%.2fms) | Aligned(%dx%d)=%.2fHz (fd=%lu, avg=%.2fms) | PC(%dx%d)=%.2fHz (fd=%lu, avg=%.2fms)",
          color_m_.last_width, color_m_.last_height, calc_hz(color_m_.count),
          static_cast<unsigned long>(color_m_.valid_fd_count), avg_v(color_m_.delays_ms),
          aligned_m_.last_width, aligned_m_.last_height, calc_hz(aligned_m_.count),
          static_cast<unsigned long>(aligned_m_.valid_fd_count), avg_v(aligned_m_.delays_ms),
          pc_m_.last_width, pc_m_.last_height, calc_hz(pc_m_.count),
          static_cast<unsigned long>(pc_m_.valid_fd_count), avg_v(pc_m_.delays_ms));
    }
  }

  double warmup_sec_{8.0};
  double measure_sec_{30.0};
  std::string out_json_;
  std::string stream_mode_{"rgbd"};
  std::string color_topic_;
  std::string aligned_topic_;
  std::string pc_topic_;
  std::string infra1_topic_;
  std::string infra2_topic_;
  std::string metrics_topic_;
  bool use_standard_msgs_{false};
  bool aligned_use_standard_msgs_{true};
  bool use_best_effort_{false};
  bool enable_preview_{false};
  std::string preview_image_topic_;
  std::string preview_pc_topic_;
  double preview_image_hz_{30.0};
  int preview_image_stride_{2};
  double preview_pc_hz_{30.0};
  int preview_pc_stride_{19};
  std::atomic<bool> finished_{false};
  std::chrono::steady_clock::time_point start_time_;

  rclcpp::CallbackGroup::SharedPtr cb_group_color_;
  rclcpp::CallbackGroup::SharedPtr cb_group_aligned_;
  rclcpp::CallbackGroup::SharedPtr cb_group_pc_;
  rclcpp::CallbackGroup::SharedPtr cb_group_preview_img_;
  rclcpp::CallbackGroup::SharedPtr cb_group_preview_pc_;

  std::mutex preview_img_mu_;
  sensor_msgs::msg::Image::UniquePtr latest_std_image_;
#ifdef BUILD_WITH_QIRP
  std::unique_ptr<qrb_ros::transport::type::Image> latest_qirp_image_;
#endif
  std::mutex preview_pc_mu_;
  sensor_msgs::msg::PointCloud2::UniquePtr latest_std_pc_;
#ifdef BUILD_WITH_QIRP
  std::unique_ptr<qrb_ros::transport::type::PointCloud2> latest_qirp_pc_;
#endif

  std::mutex color_mu_;
  std::mutex aligned_mu_;
  std::mutex pc_mu_;
  std::mutex infra1_mu_;
  std::mutex infra2_mu_;
  TopicMetrics color_m_;
  TopicMetrics aligned_m_;
  TopicMetrics pc_m_;
  TopicMetrics infra1_m_;
  TopicMetrics infra2_m_;

  std::mutex win_mu_;
  LiveWindow color_win_;
  LiveWindow aligned_win_;
  LiveWindow pc_win_;
  CpuSampler cpu_sampler_;

  rclcpp::Publisher<realsense_benchmark::msg::StreamMetrics>::SharedPtr pub_metrics_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_preview_img_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_preview_pc_;
  rclcpp::TimerBase::SharedPtr timer_preview_img_;
  rclcpp::TimerBase::SharedPtr timer_preview_pc_;
#ifdef BUILD_WITH_QIRP
  rclcpp::Subscription<qrb_ros::transport::type::Image>::SharedPtr sub_color_;
  rclcpp::Subscription<qrb_ros::transport::type::Image>::SharedPtr sub_aligned_;
  rclcpp::Subscription<qrb_ros::transport::type::PointCloud2>::SharedPtr sub_pc_;
#endif
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_std_color_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_std_aligned_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_std_pc_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_std_infra1_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_std_infra2_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace realsense_benchmark

RCLCPP_COMPONENTS_REGISTER_NODE(realsense_benchmark::RealsenseBenchNode)
