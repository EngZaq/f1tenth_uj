// ekf_inputs_node (node name ekf_shadow_inputs): C++ port of tools/real_car_tests/ekf_shadow_inputs.py main()
// (14 Dec). Same subscriptions, publications, QoS, frames and numbers; chosen with the launch argument
// ekf_inputs:=cpp (default python). Differences on purpose:
//   A2 never dies on one bad message: every callback / publish in try/catch, logged at most 1/s with an error count.
//   A3 calibration reuse ONLY after a respawn: parameter launch_id (default empty) equal to the one in
//      /tmp/f1tenth_ekf_inputs_calib.json -> "CALIBRATION REUSED (respawn)", publish at once.
//   A4 health line every 10 s.
//   degeneracy_mode is NOT ported: true -> error, exit 2.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <exception>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>

#include "f1tenth_ekf_inputs/core.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/string.hpp"
#include "vesc_msgs/msg/vesc_state_stamped.hpp"

namespace fei = f1tenth_ekf_inputs;
using namespace std::chrono_literals;

static const char * CALIB_FILE = "/tmp/f1tenth_ekf_inputs_calib.json";

class EkfInputsNode : public rclcpp::Node
{
public:
  EkfInputsNode()
  : Node("ekf_shadow_inputs")
  {
    declare_parameter("speed_to_erpm_gain", rclcpp::ParameterType::PARAMETER_DOUBLE);
    declare_parameter("launch_id", std::string(""));
    declare_parameter("rf2o_stamp", std::string("source"));
    declare_parameter("no_rf2o", false);
    declare_parameter("degeneracy_mode", false);
    declare_parameter("calib_file", std::string(CALIB_FILE));
  }

  // -> 0 ok, else the exit code (refused)
  int setup()
  {
    rclcpp::Parameter gp;
    if (!get_parameter("speed_to_erpm_gain", gp) || gp.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
      RCLCPP_FATAL(get_logger(), "REFUSED: parameter speed_to_erpm_gain is required (the launch passes "
        "drivetrain.speed_to_erpm_gain from tools/real_car_tests/params.py, e.g. -p speed_to_erpm_gain:=8414.0)");
      return 2;
    }
    gain_ = gp.as_double();
    if (!(gain_ > 0.0) || !std::isfinite(gain_)) {
      RCLCPP_FATAL(get_logger(), "REFUSED: speed_to_erpm_gain %g must be > 0", gain_);
      return 2;
    }
    if (get_parameter("degeneracy_mode").as_bool()) {
      RCLCPP_FATAL(get_logger(), "REFUSED: degeneracy_mode is not ported to the C++ node (use ekf_inputs:=python "
        "with ekf_degeneracy_mode:=true)");
      return 2;
    }
    std::string stamp = get_parameter("rf2o_stamp").as_string();
    for (auto & ch : stamp) {ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));}
    const auto b = stamp.find_first_not_of(" \t"), e = stamp.find_last_not_of(" \t");
    stamp = b == std::string::npos ? std::string() : stamp.substr(b, e - b + 1);
    if (stamp != "source" && stamp != "arrival") {
      RCLCPP_FATAL(get_logger(), "REFUSED: rf2o_stamp must be source or arrival, got '%s'",
        get_parameter("rf2o_stamp").as_string().c_str());
      return 2;
    }
    no_rf2o_ = get_parameter("no_rf2o").as_bool();
    launch_id_ = get_parameter("launch_id").as_string();
    calib_file_ = get_parameter("calib_file").as_string();

    const auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable();     // py create_publisher(..., 20)
    pub_vesc_ = create_publisher<nav_msgs::msg::Odometry>("/ekf_shadow/in/vesc", pub_qos);
    pub_vesc_dw_ = create_publisher<nav_msgs::msg::Odometry>("/ekf_shadow/in/vesc_dw", pub_qos);
    pub_imu_ = create_publisher<sensor_msgs::msg::Imu>("/ekf_shadow/in/imu", pub_qos);
    if (!no_rf2o_) {
      pub_rf2o_ = create_publisher<nav_msgs::msg::Odometry>("/ekf_shadow/in/rf2o", pub_qos);
    }

    fei::Sinks sinks;
    sinks.odom = [this](fei::Out k, const fei::OdomOut & o) {publish_odom(k, o);};
    sinks.imu = [this](const fei::ImuOut & o) {publish_imu(o);};
    sinks.log = [this](fei::Level l, const std::string & t) {
        if (l == fei::Level::Info) {
          RCLCPP_INFO(get_logger(), "%s", t.c_str());
        } else if (l == fei::Level::Warn) {
          RCLCPP_WARN(get_logger(), "%s", t.c_str());
        } else {
          RCLCPP_ERROR(get_logger(), "%s", t.c_str());
        }
      };
    sinks.calibrated = [this](const fei::Calib & c) {
        calib_source_ = "fresh";
        write_calib(c);
      };
    t_start_ns_ = now().nanoseconds();
    core_ = std::make_unique<fei::InputsCore>(gain_, no_rf2o_, stamp == "arrival", sinks, t_start_ns_);
    try_reuse_calib();

    const auto sensor_qos = rclcpp::SensorDataQoS();                         // py qos_profile_sensor_data
    sub_core_ = create_subscription<vesc_msgs::msg::VescStateStamped>("/sensors/core", sensor_qos,
        [this](vesc_msgs::msg::VescStateStamped::ConstSharedPtr m) {
          guard("on_core", [&] {
            n_in_core_++;
            core_->on_core(to_stamp(m->header.stamp), m->state.speed);
          });
        });
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>("/imu/data_raw", sensor_qos,
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
          guard("on_imu", [&] {
            n_in_imu_++;
            const auto & g = m->angular_velocity;
            const auto & a = m->linear_acceleration;
            core_->on_imu(to_stamp(m->header.stamp), {{g.x, g.y, g.z}}, {{a.x, a.y, a.z}});
          });
        });
    sub_status_ = create_subscription<std_msgs::msg::String>("/t1b_stop_converter/status", 10,
        [this](std_msgs::msg::String::ConstSharedPtr m) {
          guard("on_status", [&] {
            n_in_status_++;
            core_->on_status(m->data, now().nanoseconds());
          });
        });
    if (!no_rf2o_) {
      sub_rf2o_ = create_subscription<nav_msgs::msg::Odometry>("/odom_rf2o", sensor_qos,
          [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
            guard("on_rf2o", [&] {
              n_in_rf2o_++;
              const rclcpp::Time t = now();
              core_->on_rf2o(to_stamp(m->header.stamp), m->twist.twist.linear.x, m->twist.twist.angular.z,
                t.nanoseconds(), to_stamp(builtin_interfaces::msg::Time(t)));
            });
          });
    }
    timer_status_ = create_wall_timer(5s, [this] {guard("check_status", [&] {core_->check_status(now().nanoseconds());});});
    if (!no_rf2o_) {
      timer_rf2o_check_ = create_wall_timer(100ms,
          [this] {guard("check_rf2o", [&] {core_->check_rf2o(now().nanoseconds());});});
      timer_rf2o_report_ = create_wall_timer(10s,
          [this] {guard("report_rf2o", [&] {core_->report_rf2o(now().nanoseconds());});});
    }
    timer_health_ = create_wall_timer(10s, [this] {guard("health", [&] {health();});});
    if (stamp == "arrival") {
      RCLCPP_WARN(get_logger(), "rf2o_stamp ARRIVAL (13 Dec opt-in): /ekf_shadow/in/rf2o stamped on arrival, not with "
        "the RF2O scan stamp");
    }
    RCLCPP_WARN(get_logger(), "SHADOW ONLY: publishes /ekf_shadow/in/* only. gain %.0f. Keep the car still: IMU still "
      "calibration %.0f s.", gain_, fei::CALIB_SECONDS);
    RCLCPP_INFO(get_logger(), "C++ ekf_inputs_node (14 Dec): launch_id '%s', rf2o_stamp %s, no_rf2o %s, calibration "
      "%s", launch_id_.c_str(), stamp.c_str(), no_rf2o_ ? "true" : "false", calib_source_.c_str());
    return 0;
  }

private:
  static fei::Stamp to_stamp(const builtin_interfaces::msg::Time & t)
  {
    fei::Stamp s;
    s.sec = t.sec;
    s.nanosec = t.nanosec;
    return s;
  }

  static builtin_interfaces::msg::Time to_msg(const fei::Stamp & s)
  {
    builtin_interfaces::msg::Time t;
    t.sec = s.sec;
    t.nanosec = s.nanosec;
    return t;
  }

  template<typename F>
  void guard(const char * where, F && f)
  {
    try {
      f();
    } catch (const std::exception & e) {
      error(where, e.what());
    } catch (...) {
      error(where, "unknown exception");
    }
  }

  void error(const char * where, const char * what)
  {
    errors_++;
    // A2: at most one line per second, with the count; never exit
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "ERROR in %s: %s (errors so far %lu; still running)",
      where, what, static_cast<unsigned long>(errors_.load()));
  }

  void publish_odom(fei::Out k, const fei::OdomOut & o)
  {
    guard("publish", [&] {
      nav_msgs::msg::Odometry m;
      m.header.stamp = to_msg(o.stamp);
      m.header.frame_id = "odom";
      m.child_frame_id = "base_link";
      m.twist.twist.linear.x = o.vx;
      m.twist.twist.angular.z = o.wz;
      for (size_t i = 0; i < 36; ++i) {
        m.pose.covariance[i] = o.pose_cov[i];
        m.twist.covariance[i] = o.twist_cov[i];
      }
      switch (k) {
        case fei::Out::Vesc: pub_vesc_->publish(m); n_out_vesc_++; break;
        case fei::Out::VescDw: pub_vesc_dw_->publish(m); n_out_vesc_dw_++; break;
        case fei::Out::Rf2o: if (pub_rf2o_) {pub_rf2o_->publish(m); n_out_rf2o_++;} break;
        default: break;
      }
    });
  }

  void publish_imu(const fei::ImuOut & o)
  {
    guard("publish", [&] {
      sensor_msgs::msg::Imu m;
      m.header.stamp = to_msg(o.stamp);
      m.header.frame_id = "base_link";
      m.angular_velocity.z = o.wz;
      m.linear_acceleration.x = o.ax;
      for (size_t i = 0; i < 9; ++i) {
        m.orientation_covariance[i] = o.orientation_cov[i];
        m.angular_velocity_covariance[i] = o.angular_velocity_cov[i];
        m.linear_acceleration_covariance[i] = o.linear_acceleration_cov[i];
      }
      pub_imu_->publish(m);
      n_out_imu_++;
    });
  }

  void write_calib(const fei::Calib & c)
  {
    guard("write_calib", [&] {
      const double unix_time = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
      const std::string tmp = calib_file_ + ".tmp";
      {
        std::ofstream f(tmp, std::ios::trunc);
        f << fei::calib_to_json(c, launch_id_, unix_time);
        if (!f) {throw std::runtime_error("cannot write " + tmp);}
      }
      if (std::rename(tmp.c_str(), calib_file_.c_str()) != 0) {
        throw std::runtime_error("cannot rename " + tmp + " -> " + calib_file_);
      }
      RCLCPP_INFO(get_logger(), "calibration written to %s (launch_id '%s')", calib_file_.c_str(), launch_id_.c_str());
    });
  }

  void try_reuse_calib()
  {
    if (launch_id_.empty()) {
      RCLCPP_INFO(get_logger(), "launch_id empty: fresh still calibration (no reuse)");
      return;
    }
    std::ifstream f(calib_file_);
    if (!f) {
      RCLCPP_INFO(get_logger(), "no %s: fresh still calibration", calib_file_.c_str());
      return;
    }
    std::stringstream ss;
    ss << f.rdbuf();
    fei::Calib c;
    std::string id;
    double t = 0.0;
    if (!fei::calib_from_json(ss.str(), c, id, t)) {
      RCLCPP_WARN(get_logger(), "%s unreadable: fresh still calibration", calib_file_.c_str());
      return;
    }
    if (id != launch_id_) {
      RCLCPP_INFO(get_logger(), "%s is from launch_id '%s', not '%s' (a new launch): fresh still calibration",
        calib_file_.c_str(), id.c_str(), launch_id_.c_str());
      return;
    }
    core_->set_calib(c);
    calib_source_ = "reused";
    const double age = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count() - t;
    RCLCPP_WARN(get_logger(), "CALIBRATION REUSED (respawn): launch_id '%s', written %.1f s ago: gz bias %.5f rad/s, "
      "tilt %.1f deg, |g| %.3f; publishing at once", id.c_str(), age, c.bias_gz, c.tilt_deg, c.g_norm);
  }

  void health()
  {
    const double now_s = now().nanoseconds() * 1e-9;
    const double span = last_health_s_ > 0 ? now_s - last_health_s_ : 10.0;
    auto hz = [span](std::atomic<uint64_t> & n) {
        const double r = span > 0 ? static_cast<double>(n.exchange(0)) / span : 0.0;
        return r;
      };
    const double ic = hz(n_in_core_), ii = hz(n_in_imu_), ir = hz(n_in_rf2o_), is = hz(n_in_status_);
    const double ov = hz(n_out_vesc_), od = hz(n_out_vesc_dw_), oi = hz(n_out_imu_), orf = hz(n_out_rf2o_);
    last_health_s_ = now_s;
    RCLCPP_INFO(get_logger(), "health (%.1f s): in core %.1f imu %.1f rf2o %.1f status %.1f Hz | out vesc %.1f vesc_dw "
      "%.1f imu %.1f rf2o %.1f Hz | errors %lu | calibration %s", span, ic, ii, ir, is, ov, od, oi, orf,
      static_cast<unsigned long>(errors_.load()),
      core_->calibrated() ? calib_source_.c_str() : "pending (still calibration)");
  }

  double gain_ = 0.0;
  bool no_rf2o_ = false;
  std::string launch_id_, calib_file_;
  std::string calib_source_ = "pending";
  int64_t t_start_ns_ = 0;
  std::unique_ptr<fei::InputsCore> core_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_vesc_, pub_vesc_dw_, pub_rf2o_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Subscription<vesc_msgs::msg::VescStateStamped>::SharedPtr sub_core_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_status_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_rf2o_;
  rclcpp::TimerBase::SharedPtr timer_status_, timer_rf2o_check_, timer_rf2o_report_, timer_health_;
  std::atomic<uint64_t> errors_{0};
  std::atomic<uint64_t> n_in_core_{0}, n_in_imu_{0}, n_in_rf2o_{0}, n_in_status_{0};
  std::atomic<uint64_t> n_out_vesc_{0}, n_out_vesc_dw_{0}, n_out_imu_{0}, n_out_rf2o_{0};
  double last_health_s_ = 0.0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    auto node = std::make_shared<EkfInputsNode>();
    rc = node->setup();
    if (rc == 0) {
      rclcpp::spin(node);
    }
  } catch (const std::exception & e) {
    std::fprintf(stderr, "ekf_inputs_node: fatal: %s\n", e.what());
    rc = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return rc;
}
