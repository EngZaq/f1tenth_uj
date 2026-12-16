// pure_pursuit_node.cpp (17 Dec, item P): node pure_pursuit_driver, C++ port of pure_pursuit_driver.py main_node().
// Same node name, parameters (names, defaults, ranges), topics, QoS, pose logic (TF map -> base_link if fresh, else
// the AMCL pose composed with TF odom -> base_link), status JSON keys and log lines; the tracker is pp_core (proven
// equal to the Python Tracker). /exploration/drive only, never /drive or /commands/*. The mux stays in charge.
// P3: /pure_pursuit/plan (nav_msgs/Path, frame base_link, stamped with the pose time): the path from the closest
// point forward 3.0 m every 0.05 m, published every tick that has a pose (the mux's guard_path_source plan).
// Extra parameter (not in the Python node): vehicle_params_yaml (default: <workspace>/config/real_car/
// vehicle_params.yaml, found from the package prefix) for vehicle.wheelbase_m, as params.py reads it.
#include <ament_index_cpp/get_package_prefix.hpp>
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/buffer_interface.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>

#include "f1tenth_pure_pursuit_cpp/pp_core.hpp"

namespace {

double mono_s() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double yaw_of(const geometry_msgs::msg::Quaternion &q) {
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

double stamp_s(const builtin_interfaces::msg::Time &st) { return st.sec + 1e-9 * st.nanosec; }

// JSON number like Python's json.dumps (float repr; NaN / Infinity as Python writes them)
std::string jnum(double v) {
  if (std::isnan(v)) {
    return "NaN";
  }
  if (std::isinf(v)) {
    return v > 0 ? "Infinity" : "-Infinity";
  }
  return pp::py_repr(v);
}
std::string jround(double v, int nd) {   // round(v, nd)
  const double f = std::pow(10.0, nd);
  return jnum(std::round(v * f) / f);
}
std::string jstr(const std::string &s) {
  std::string o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') {
      o += '\\';
    }
    o += c;
  }
  return o + "\"";
}
std::string jbool(bool b) { return b ? "true" : "false"; }

// top-level "mode" of the mux status JSON -> (valid json object?, mode or empty = None)
bool top_level_mode(const std::string &s, std::string &mode, bool &has_mode) {
  has_mode = false;
  size_t i = s.find_first_not_of(" \t\r\n");
  const size_t e = s.find_last_not_of(" \t\r\n");
  if (i == std::string::npos || s[i] != '{' || s[e] != '}') {
    return false;
  }
  int depth = 0;
  for (; i <= e; ++i) {
    const char c = s[i];
    if (c == '"') {
      size_t j = i + 1;
      std::string tok;
      while (j <= e && s[j] != '"') {
        if (s[j] == '\\' && j + 1 <= e) {
          tok += s[j + 1];
          j += 2;
          continue;
        }
        tok += s[j++];
      }
      if (j > e) {
        return false;
      }
      if (depth == 1 && tok == "mode") {
        size_t k = s.find_first_not_of(" \t\r\n", j + 1);
        if (k != std::string::npos && s[k] == ':') {
          k = s.find_first_not_of(" \t\r\n", k + 1);
          if (k != std::string::npos && s[k] == '"') {
            const size_t q = s.find('"', k + 1);
            if (q != std::string::npos) {
              mode = s.substr(k + 1, q - k - 1);
              has_mode = true;
            }
          }
        }
      }
      i = j;
    } else if (c == '{' || c == '[') {
      ++depth;
    } else if (c == '}' || c == ']') {
      --depth;
    }
  }
  return depth == 0;
}

// vehicle_params.yaml -> vehicle.wheelbase_m (the section "vehicle:" at column 0, the key indented under it)
bool read_wheelbase(const std::string &fn, double &wb) {
  std::ifstream f(fn);
  if (!f) {
    return false;
  }
  std::string line;
  bool in_vehicle = false;
  while (std::getline(f, line)) {
    const size_t h = line.find('#');
    if (h != std::string::npos) {
      line = line.substr(0, h);
    }
    if (line.find_first_not_of(" \t\r") == std::string::npos) {
      continue;
    }
    if (line[0] != ' ' && line[0] != '\t') {
      in_vehicle = line.rfind("vehicle:", 0) == 0;
      continue;
    }
    if (!in_vehicle) {
      continue;
    }
    const size_t a = line.find_first_not_of(" \t");
    if (line.compare(a, 12, "wheelbase_m:") == 0) {
      wb = std::stod(line.substr(a + 12));
      return true;
    }
  }
  return false;
}

}  // namespace

class PurePursuit : public rclcpp::Node {
public:
  PurePursuit() : rclcpp::Node("pure_pursuit_driver") {
    pp::Params d;   // the Python DEFAULTS
    rcl_interfaces::msg::ParameterDescriptor dyn;
    dyn.dynamic_typing = true;
    auto dbl = [&](const char *k, double def) {
      declare_parameter(k, def, dyn);
      const rclcpp::Parameter v = get_parameter(k);
      if (v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        return (double)v.as_int();
      }
      return v.as_double();
    };
    auto str = [&](const char *k, const std::string &def) { return declare_parameter<std::string>(k, def); };
    auto bol = [&](const char *k, bool def) { return declare_parameter<bool>(k, def); };
    pp::Params p;
    p.path_csv = str("path_csv", d.path_csv);
    p.map_frame = str("map_frame", d.map_frame);
    p.odom_frame = str("odom_frame", d.odom_frame);
    p.base_frame = str("base_frame", d.base_frame);
    p.amcl_pose_topic = str("amcl_pose_topic", d.amcl_pose_topic);
    p.speed_topic = str("speed_topic", d.speed_topic);
    p.speed_mps = dbl("speed_mps", d.speed_mps);
    p.accel_mps2 = dbl("accel_mps2", d.accel_mps2);
    p.speed_profile = bol("speed_profile", d.speed_profile);
    p.v_max_mps = dbl("v_max_mps", d.v_max_mps);
    p.a_lat_mps2 = dbl("a_lat_mps2", d.a_lat_mps2);
    p.a_accel_mps2 = dbl("a_accel_mps2", d.a_accel_mps2);
    p.a_brake_mps2 = dbl("a_brake_mps2", d.a_brake_mps2);
    p.max_steer_left_rad = dbl("max_steer_left_rad", d.max_steer_left_rad);
    p.max_steer_right_rad = dbl("max_steer_right_rad", d.max_steer_right_rad);
    p.lookahead_base_m = dbl("lookahead_base_m", d.lookahead_base_m);
    p.lookahead_gain_s = dbl("lookahead_gain_s", d.lookahead_gain_s);
    p.lookahead_min_m = dbl("lookahead_min_m", d.lookahead_min_m);
    p.lookahead_max_m = dbl("lookahead_max_m", d.lookahead_max_m);
    p.max_pose_age_s = dbl("max_pose_age_s", d.max_pose_age_s);
    p.max_xte_m = dbl("max_xte_m", d.max_xte_m);
    p.max_heading_err_deg = dbl("max_heading_err_deg", d.max_heading_err_deg);
    p.max_xy_std_m = dbl("max_xy_std_m", d.max_xy_std_m);
    p.max_yaw_std_deg = dbl("max_yaw_std_deg", d.max_yaw_std_deg);
    p.max_amcl_age_s = dbl("max_amcl_age_s", d.max_amcl_age_s);
    p.publish_hz = dbl("publish_hz", d.publish_hz);
    p.status_ttl_s = dbl("status_ttl_s", d.status_ttl_s);
    p.speed_ttl_s = dbl("speed_ttl_s", d.speed_ttl_s);
    p.amcl_age_from_motion_start = bol("amcl_age_from_motion_start", d.amcl_age_from_motion_start);
    p.steer_delay_s = dbl("steer_delay_s", d.steer_delay_s);
    p.lookahead_curv_k = dbl("lookahead_curv_k", d.lookahead_curv_k);
    p.lookahead_min_from_xte = bol("lookahead_min_from_xte", d.lookahead_min_from_xte);
    std::string vyaml = str("vehicle_params_yaml", "");
    if (p.path_csv.empty()) {
      throw std::runtime_error("pure_pursuit_driver: -p path_csv:=<race_path.py CSV> is required");
    }
    if (vyaml.empty()) {
      const std::filesystem::path pre(ament_index_cpp::get_package_prefix("f1tenth_pure_pursuit_cpp"));
      for (const auto &cand : {pre.parent_path().parent_path(), pre.parent_path()}) {
        const auto f = cand / "config" / "real_car" / "vehicle_params.yaml";
        if (std::filesystem::exists(f)) {
          vyaml = f.string();
          break;
        }
      }
    }
    double wb = 0.0;
    if (vyaml.empty() || !read_wheelbase(vyaml, wb)) {
      throw std::runtime_error("pure_pursuit_driver: vehicle.wheelbase_m not found (vehicle_params_yaml '" + vyaml +
                               "')");
    }
    tr_ = std::make_unique<pp::Tracker>(pp::load_path(p.path_csv), p, wb);
    const pp::Params &q = tr_->p;
    tfb_ = std::make_shared<tf2_ros::Buffer>(get_clock(), tf2::durationFromSec(10.0));
    tfl_ = std::make_shared<tf2_ros::TransformListener>(*tfb_);
    pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/exploration/drive", 10);
    st_pub_ = create_publisher<std_msgs::msg::String>("/pure_pursuit/status", 10);
    la_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("/pure_pursuit/lookahead", 10);
    xte_pub_ = create_publisher<std_msgs::msg::Float32>("/pure_pursuit/xte", 10);
    ld_pub_ = create_publisher<std_msgs::msg::Float32>("/pure_pursuit/lookahead_m", 10);
    vt_pub_ = create_publisher<std_msgs::msg::Float32>("/pure_pursuit/target_speed", 10);
    plan_pub_ = create_publisher<nav_msgs::msg::Path>("/pure_pursuit/plan", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/pure_pursuit/path", rclcpp::QoS(1).transient_local());
    // 10 Dec: TRANSIENT_LOCAL + reliable, depth 1 = what amcl offers on its pose topic
    amcl_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        q.amcl_pose_topic, rclcpp::QoS(1).transient_local().reliable(),
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) {
          amcl_pending_ = m;
          apply_amcl();
        });
    speed_sub_ = create_subscription<nav_msgs::msg::Odometry>(q.speed_topic, 20, [this](nav_msgs::msg::Odometry::SharedPtr m) {
      v_ = m->twist.twist.linear.x;
      v_at_ = mono_s();
    });
    status_sub_ = create_subscription<std_msgs::msg::String>("/control/status", 10, [this](std_msgs::msg::String::SharedPtr m) {
      std::string mode;
      bool has;
      if (!top_level_mode(m->data, mode, has)) {
        return;
      }
      mux_mode_ = has ? std::optional<std::string>(mode) : std::nullopt;
      mux_at_ = mono_s();
    });
    timer_ = rclcpp::create_timer(this, get_clock(), std::chrono::duration<double>(1.0 / q.publish_hz),
                                  [this]() { tick(); });
    nav_msgs::msg::Path pm;
    pm.header.frame_id = q.map_frame;
    const pp::Path &P = tr_->path;
    for (int i = 0; i < P.n; i++) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = q.map_frame;
      ps.pose.position.x = P.x[i];
      ps.pose.position.y = P.y[i];
      ps.pose.orientation.z = std::sin(P.yaw[i] / 2);
      ps.pose.orientation.w = std::cos(P.yaw[i] / 2);
      pm.poses.push_back(ps);
    }
    path_pub_->publish(pm);
    char prof[256];
    if (q.speed_profile) {
      std::snprintf(prof, sizeof prof, "profile ON: v_max %.2f, a_lat %.2f, accel %.2f, brake %.2f m/s^2 (lap %.1f s)",
                    q.v_max_mps, q.a_lat_mps2, q.a_accel_mps2, q.a_brake_mps2, tr_->profile_info.lap_time_s);
    } else {
      std::snprintf(prof, sizeof prof, "constant %.2f m/s", q.speed_mps);
    }
    char b[1600];
    std::snprintf(b, sizeof b,
                  "pure_pursuit_driver (C++) -> /exploration/drive at %.0f Hz, path %s (%d points, %.2f m), %s, "
                  "AUTO_ACTIVE only; steering left %.3f / right %.3f rad; Ld clamp(%.2f + %.2f v, %.2f, %.2f); stops "
                  "publishing on pose > %.2f s, XTE > %.2f m, heading > %.0f deg, AMCL std > %.2f m / %.0f deg. Pose: "
                  "TF %s -> %s if present, else %s composed with TF %s -> %s. Plan: /pure_pursuit/plan (base_link, "
                  "%.1f m every %.2f m). Wheelbase %.3f m (%s). Not a safety system: the mux gates, the PS4 hold and "
                  "the physical cutoff stay in charge.",
                  q.publish_hz, q.path_csv.c_str(), P.n, P.length, prof, q.max_steer_left_rad, q.max_steer_right_rad,
                  q.lookahead_base_m, q.lookahead_gain_s, q.lookahead_min_m, q.lookahead_max_m, q.max_pose_age_s,
                  q.max_xte_m, q.max_heading_err_deg, q.max_xy_std_m, q.max_yaw_std_deg, q.map_frame.c_str(),
                  q.base_frame.c_str(), q.amcl_pose_topic.c_str(), q.odom_frame.c_str(), q.base_frame.c_str(),
                  pp::PLAN_LENGTH_M, pp::PLAN_SPACING_M, wb, vyaml.c_str());
    RCLCPP_WARN(get_logger(), "%s", b);
  }

private:
  // use the newest AMCL pose; without the odometry TF yet keep it and retry next tick
  void apply_amcl() {
    if (!amcl_pending_) {
      return;
    }
    const pp::Params &q = tr_->p;
    const auto &msg = *amcl_pending_;
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tfb_->lookupTransform(q.odom_frame, q.base_frame, tf2_ros::fromMsg(msg.header.stamp));
    } catch (const tf2::TransformException &) {
      try {
        tf = tfb_->lookupTransform(q.odom_frame, q.base_frame, tf2::TimePointZero);
      } catch (const tf2::TransformException &) {
        return;
      }
    }
    const auto &qp = msg.pose.pose;
    const pp::Pose o{tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation)};
    C_ = pp::correction({qp.position.x, qp.position.y, yaw_of(qp.orientation)}, o);
    amcl_stamp_ = stamp_s(msg.header.stamp);
    const auto &c = msg.pose.covariance;
    std_xy_ = std::sqrt(std::max({c[0], c[7], 0.0}));
    std_yaw_ = std::sqrt(std::max(c[35], 0.0)) * (180.0 / M_PI);
    amcl_pending_.reset();
  }

  struct PoseOut {
    std::optional<pp::Pose> pose;
    std::optional<double> age;
    std::string src;
    std::optional<double> amcl_age;
    builtin_interfaces::msg::Time stamp;
  };

  PoseOut pose(double now_s) {
    const pp::Params &q = tr_->p;
    PoseOut r;
    try {
      const auto tf = tfb_->lookupTransform(q.map_frame, q.base_frame, tf2::TimePointZero);
      const double age = now_s - stamp_s(tf.header.stamp);
      if (age <= q.max_pose_age_s) {
        r.pose = pp::Pose{tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation)};
        r.age = age;
        r.src = "tf";
        r.stamp = tf.header.stamp;
        return r;
      }
    } catch (const tf2::TransformException &) {
    }
    r.src = "none";
    if (!C_) {
      return r;
    }
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tfb_->lookupTransform(q.odom_frame, q.base_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return r;
    }
    const pp::Pose o{tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation)};
    r.pose = pp::compose(*C_, o);
    r.age = now_s - stamp_s(tf.header.stamp);
    r.src = "amcl+odom";
    r.amcl_age = now_s - *amcl_stamp_;
    r.stamp = tf.header.stamp;
    return r;
  }

  void tick() {
    const pp::Params &q = tr_->p;
    apply_amcl();
    const double mono = mono_s();
    const double now_s = get_clock()->now().nanoseconds() * 1e-9;
    const std::string mux_mode = mux_mode_ ? *mux_mode_ : std::string();
    const bool fresh = mux_at_ && mono - *mux_at_ < q.status_ttl_s;
    const double v = (v_at_ && mono - *v_at_ < q.speed_ttl_s) ? v_ : 0.0;
    PoseOut po = pose(now_s);
    std::optional<double> std_xy, std_yaw;
    if (po.src == "amcl+odom") {
      std_xy = std_xy_;
      std_yaw = std_yaw_;
    }
    const pp::StepResult r = tr_->step(po.pose, v, mono, po.age, std_xy, std_yaw, po.amcl_age,
                                       mux_mode_ ? *mux_mode_ : std::string("\x01none"), fresh);
    for (const std::string &line : tr_->log_events(r.reason, mono)) {
      RCLCPP_WARN(get_logger(), "%s", line.c_str());
    }
    if (po.src != source_) {
      RCLCPP_WARN(get_logger(), "pose source: %s", po.src.c_str());
      source_ = po.src;
    }
    if (r.publish) {
      ackermann_msgs::msg::AckermannDriveStamped out;
      out.header.stamp = get_clock()->now();
      out.header.frame_id = "base_link";
      out.drive.speed = (float)r.speed;
      out.drive.steering_angle = (float)r.steer;
      pub_->publish(out);
    }
    if (r.has_target) {
      geometry_msgs::msg::PointStamped pt;
      pt.header.stamp = get_clock()->now();
      pt.header.frame_id = q.map_frame;
      pt.point.x = r.tx;
      pt.point.y = r.ty;
      la_pub_->publish(pt);
      std_msgs::msg::Float32 f;
      f.data = (float)r.xte;
      xte_pub_->publish(f);
      f.data = (float)r.Ld;
      ld_pub_->publish(f);
      f.data = (float)r.v_target;
      vt_pub_->publish(f);
      // P3: the plan from the closest point (measured pose), base_link at the pose time
      std::vector<double> px, py;
      pp::plan_points(tr_->path, r.idx, *po.pose, px, py);
      nav_msgs::msg::Path pl;
      pl.header.stamp = po.stamp;
      pl.header.frame_id = q.base_frame;
      pl.poses.resize(px.size());
      for (size_t i = 0; i < px.size(); i++) {
        pl.poses[i].header = pl.header;
        pl.poses[i].pose.position.x = px[i];
        pl.poses[i].pose.position.y = py[i];
        pl.poses[i].pose.orientation.w = 1.0;
      }
      plan_pub_->publish(pl);
    }
    // status: the Python keys (floats rounded to 4 digits), then source / ages / mux / supervisor fields
    std::ostringstream s;
    s << "{\"publish\": " << jbool(r.publish) << ", \"reason\": " << (r.reason.empty() ? "null" : jstr(r.reason))
      << ", \"speed\": " << jround(r.speed, 4) << ", \"steer\": " << jround(r.steer, 4);
    if (r.has_target) {
      s << ", \"xte\": " << jround(r.xte, 4) << ", \"heading_err\": " << jround(r.heading_err, 4)
        << ", \"Ld\": " << jround(r.Ld, 4) << ", \"Ld_base\": " << jround(r.Ld_base, 4)
        << ", \"kappa_ahead\": " << jround(r.kappa_ahead, 4) << ", \"v_target\": " << jround(r.v_target, 4)
        << ", \"idx\": " << r.idx << ", \"active\": " << jbool(r.active)
        << ", \"amcl_age_eff\": " << (r.amcl_age_eff ? jround(*r.amcl_age_eff, 4) : "null") << ", \"projected\": ";
      if (r.projected) {
        s << "[" << jnum(r.projected->x) << ", " << jnum(r.projected->y) << ", " << jnum(r.projected->th) << "]";
      } else {
        s << "null";
      }
    }
    s << ", \"source\": " << jstr(po.src) << ", \"pose_age_s\": " << (po.age ? jround(*po.age, 3) : "null")
      << ", \"amcl_age_s\": " << (po.amcl_age ? jround(*po.amcl_age, 2) : "null")
      << ", \"amcl_age_from_motion_start\": " << jbool(q.amcl_age_from_motion_start)
      << ", \"mux_mode\": " << (mux_mode_ ? jstr(mux_mode) : "null") << ", \"mux_fresh\": " << jbool(fresh)
      << ", \"v_meas\": " << jround(v, 3) << ", \"std_xy\": " << (std_xy ? jnum(*std_xy) : "null")
      << ", \"std_yaw_deg\": " << (std_yaw ? jnum(*std_yaw) : "null") << ", \"mode\": \"pure_pursuit\""
      << ", \"speed_param\": " << jnum(q.speed_profile ? q.v_max_mps : q.speed_mps) << ", \"limits\": ["
      << jnum(q.max_steer_left_rad) << ", " << jnum(-q.max_steer_right_rad) << "], \"impl\": \"cpp\"}";
    std_msgs::msg::String sm;
    sm.data = s.str();
    st_pub_->publish(sm);
  }

  std::unique_ptr<pp::Tracker> tr_;
  std::shared_ptr<tf2_ros::Buffer> tfb_;
  std::shared_ptr<tf2_ros::TransformListener> tfl_;
  std::optional<pp::Pose> C_;
  std::optional<double> amcl_stamp_;
  double std_xy_ = 0.0, std_yaw_ = 0.0;
  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr amcl_pending_;
  double v_ = 0.0;
  std::optional<double> v_at_, mux_at_;
  std::optional<std::string> mux_mode_;
  std::string source_ = "\x01unset";
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr st_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr la_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr xte_pub_, ld_pub_, vt_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_, path_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr speed_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<PurePursuit>());
  } catch (const std::exception &e) {
    std::fprintf(stderr, "pure_pursuit_driver: %s\n", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
