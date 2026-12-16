// ps4_link_node (14 Dec): the PS4 Bluetooth link heartbeat of run_test.py LinkWatch (source 'hidraw') in C++.
// Opens hidraw_path READ-ONLY (never written, no ioctl: hidraw gives every open file its own copy of each report, so
// joy_node and the controller's report mode are untouched), reads it in its own thread (poll + read; one read = one
// input report), counts reports by (length, report id) and publishes /ps4/hidraw_link (std_msgs/String, JSON) at
// 100 Hz:
//   {"path", "open", "count", "last_report_mono_ns" (CLOCK_MONOTONIC = Python time.monotonic(), null before the
//    first report), "max_gap_ms" (largest report-to-report gap completed since the previous message, null if none),
//    "reports" {"<length>:<report id>": count}, "error" (last open / read error or null), "mono_ns" (publish time)}
// Device lost / read error -> open false, retried every 0.5 s, never exits. 13 Dec 163012: the Python reader thread
// missed reports under CPU load (5 false CONTROLLER_LOST); this thread does nothing else.
#include <fcntl.h>
#include <poll.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

static int64_t mono_ns()
{
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

static std::string jstr(const std::string & s)
{
  std::string o = "\"";
  for (const char ch : s) {
    const unsigned char c = static_cast<unsigned char>(ch);
    if (c == '"' || c == '\\') {
      o += '\\';
      o += static_cast<char>(c);
    } else if (c < 0x20) {
      char b[8];
      std::snprintf(b, sizeof(b), "\\u%04x", c);
      o += b;
    } else {
      o += static_cast<char>(c);
    }
  }
  return o + "\"";
}

class Ps4LinkNode : public rclcpp::Node
{
public:
  Ps4LinkNode()
  : Node("ps4_link")
  {
    path_ = declare_parameter("hidraw_path", std::string(""));
    publish_hz_ = declare_parameter("publish_hz", 100.0);
    retry_s_ = declare_parameter("retry_s", 0.5);
  }

  int setup()
  {
    if (path_.empty()) {
      RCLCPP_FATAL(get_logger(), "REFUSED: parameter hidraw_path is required (session.sh passes the controller's "
        "/dev/hidrawN found by run_test.ps4_hidraw)");
      return 2;
    }
    if (!(publish_hz_ >= 10.0 && publish_hz_ <= 1000.0) || !(retry_s_ > 0.0 && retry_s_ <= 5.0)) {
      RCLCPP_FATAL(get_logger(), "REFUSED: publish_hz %.1f (10..1000) / retry_s %.2f (0..5]", publish_hz_, retry_s_);
      return 2;
    }
    pub_ = create_publisher<std_msgs::msg::String>("/ps4/hidraw_link", rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    timer_ = create_wall_timer(std::chrono::nanoseconds(static_cast<int64_t>(1e9 / publish_hz_)),
        [this] {publish();});
    health_ = create_wall_timer(10s, [this] {health();});
    reader_ = std::thread([this] {read_loop();});
    RCLCPP_INFO(get_logger(), "ps4_link_node: %s read-only (no write, no ioctl), /ps4/hidraw_link at %.0f Hz, reopen "
      "every %.1f s when lost", path_.c_str(), publish_hz_, retry_s_);
    return 0;
  }

  ~Ps4LinkNode() override
  {
    stop_ = true;
    if (reader_.joinable()) {
      reader_.join();
    }
  }

private:
  void set_open(bool open, const std::string & err)
  {
    std::lock_guard<std::mutex> lk(mu_);
    open_ = open;
    if (!err.empty()) {
      error_ = err;
      errors_++;
    }
  }

  void read_loop()
  {
    unsigned char buf[4096];
    int fd = -1;
    while (!stop_) {
      if (fd < 0) {
        fd = ::open(path_.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);   // read-only, never written
        if (fd < 0) {
          set_open(false, std::string("open: ") + std::strerror(errno));
          sleep_retry();
          continue;
        }
        set_open(true, "");
      }
      pollfd p{fd, POLLIN, 0};
      const int r = ::poll(&p, 1, 100);
      if (r < 0) {
        if (errno == EINTR) {continue;}
        set_open(false, std::string("poll: ") + std::strerror(errno));
        ::close(fd);
        fd = -1;
        sleep_retry();
        continue;
      }
      if (r == 0) {
        continue;
      }
      const ssize_t n = ::read(fd, buf, sizeof(buf));
      if (n > 0) {
        const int64_t t = mono_ns();
        std::lock_guard<std::mutex> lk(mu_);
        if (last_ns_ > 0) {
          const int64_t gap = t - last_ns_;
          if (gap > gap_since_msg_ns_) {gap_since_msg_ns_ = gap;}
          if (gap > gap_health_ns_) {gap_health_ns_ = gap;}
        }
        last_ns_ = t;
        count_++;
        reports_[std::to_string(n) + ":" + std::to_string(static_cast<int>(buf[0]))]++;
        continue;
      }
      if (n < 0 && (errno == EAGAIN || errno == EINTR)) {
        continue;
      }
      set_open(false, n == 0 ? std::string("device closed") : std::string("read: ") + std::strerror(errno));
      ::close(fd);
      fd = -1;
      sleep_retry();
    }
    if (fd >= 0) {
      ::close(fd);
    }
  }

  void sleep_retry()
  {
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(retry_s_);
    while (!stop_ && std::chrono::steady_clock::now() < until) {
      std::this_thread::sleep_for(10ms);
    }
  }

  void publish()
  {
    std::string s;
    {
      std::lock_guard<std::mutex> lk(mu_);
      char b[160];
      s = "{\"path\": " + jstr(path_) + ", \"open\": " + (open_ ? "true" : "false");
      std::snprintf(b, sizeof(b), ", \"count\": %llu", static_cast<unsigned long long>(count_));
      s += b;
      if (last_ns_ > 0) {
        std::snprintf(b, sizeof(b), ", \"last_report_mono_ns\": %lld", static_cast<long long>(last_ns_));
      } else {
        std::snprintf(b, sizeof(b), ", \"last_report_mono_ns\": null");
      }
      s += b;
      if (gap_since_msg_ns_ > 0) {
        std::snprintf(b, sizeof(b), ", \"max_gap_ms\": %.3f", gap_since_msg_ns_ * 1e-6);
      } else {
        std::snprintf(b, sizeof(b), ", \"max_gap_ms\": null");
      }
      s += b;
      gap_since_msg_ns_ = 0;
      s += ", \"reports\": {";
      bool first = true;
      for (const auto & kv : reports_) {
        std::snprintf(b, sizeof(b), "%s%s: %llu", first ? "" : ", ", jstr(kv.first).c_str(),
          static_cast<unsigned long long>(kv.second));
        s += b;
        first = false;
      }
      s += "}, \"error\": " + (error_.empty() ? std::string("null") : jstr(error_));
      std::snprintf(b, sizeof(b), ", \"mono_ns\": %lld}", static_cast<long long>(mono_ns()));
      s += b;
    }
    std_msgs::msg::String m;
    m.data = s;
    pub_->publish(m);
    published_++;
  }

  void health()
  {
    uint64_t c, e;
    int64_t g;
    bool o;
    std::string err;
    {
      std::lock_guard<std::mutex> lk(mu_);
      c = count_;
      e = errors_;
      g = gap_health_ns_;
      gap_health_ns_ = 0;
      o = open_;
      err = error_;
    }
    const double now = mono_ns() * 1e-9;
    const double span = health_at_ > 0 ? now - health_at_ : 10.0;
    RCLCPP_INFO(get_logger(), "health (%.1f s): %s open %s, %.0f reports/s, max report gap %.1f ms, published %.0f "
      "msg/s, open/read errors %llu%s%s", span, path_.c_str(), o ? "yes" : "NO",
      span > 0 ? (c - count_at_health_) / span : 0.0, g * 1e-6, span > 0 ? (published_ - pub_at_health_) / span : 0.0,
      static_cast<unsigned long long>(e), err.empty() ? "" : ", last error: ", err.c_str());
    health_at_ = now;
    count_at_health_ = c;
    pub_at_health_ = published_;
  }

  std::string path_;
  double publish_hz_ = 100.0, retry_s_ = 0.5;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_, health_;
  std::thread reader_;
  std::atomic<bool> stop_{false};
  std::mutex mu_;
  bool open_ = false;
  std::string error_;
  uint64_t errors_ = 0, count_ = 0;
  int64_t last_ns_ = 0, gap_since_msg_ns_ = 0, gap_health_ns_ = 0;
  std::map<std::string, uint64_t> reports_;
  double health_at_ = 0.0;
  uint64_t count_at_health_ = 0, published_ = 0, pub_at_health_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  {
    auto node = std::make_shared<Ps4LinkNode>();
    rc = node->setup();
    if (rc == 0) {
      rclcpp::spin(node);
    }
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return rc;
}
