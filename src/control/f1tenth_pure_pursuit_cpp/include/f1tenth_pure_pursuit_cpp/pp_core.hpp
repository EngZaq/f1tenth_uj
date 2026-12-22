// pp_core.hpp (17 Dec, item P): line-by-line C++ port of the pure (ROS-free) part of
// tools/real_car_tests/pure_pursuit_driver.py: validate, wrap, project_pose, load_path / make_path, speed_profile,
// compose / inverse / correction, Tracker (motion_age, nearest, target, kappa_ahead, checks, step) and the P3 plan
// (plan_points: the path from the closest point forward 3.0 m every 0.05 m in base_link). Same operations in the
// same order as the Python / numpy code (numpy's pairwise sum and np.interp formula included; built with
// -ffp-contract=off), so the commands match to the last bits; proven by test/pp_core_check + pp_cpp_compare.py.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace pp {

constexpr double SPEED_CEILING = 3.0;    // = mux MAX_SPEED_CEILING (17 Dec 3.0; 13 Dec 2.0)
constexpr double STEER_CEILING = 0.40;   // = mux MAX_STEER_CEILING
constexpr double MOVING_MPS = 0.1;
constexpr double STAND_RESET_S = 0.5;
constexpr double PLAN_LENGTH_M = 3.0;    // P3
constexpr double PLAN_SPACING_M = 0.05;
extern const char *const STOPS[6];

struct Params {
  std::string path_csv, map_frame = "amcl_map", odom_frame = "odom", base_frame = "base_link",
                        amcl_pose_topic = "/amcl_shadow/pose", speed_topic = "/odom_vesc_observe";
  double speed_mps = 0.3, accel_mps2 = 0.5;
  bool speed_profile = false;
  double v_max_mps = 1.0, a_lat_mps2 = 1.5, a_accel_mps2 = 0.5, a_brake_mps2 = 1.0;
  double max_steer_left_rad = 0.349, max_steer_right_rad = 0.315;
  double lookahead_base_m = 0.3, lookahead_gain_s = 0.5, lookahead_min_m = 0.6, lookahead_max_m = 1.6;
  double max_pose_age_s = 0.2, max_xte_m = 0.4, max_heading_err_deg = 35.0, max_xy_std_m = 0.20,
         max_yaw_std_deg = 10.0;
  double max_amcl_age_s = 1.0, publish_hz = 20.0, status_ttl_s = 0.5, speed_ttl_s = 0.3;
  bool amcl_age_from_motion_start = true;
  double steer_delay_s = 0.0, lookahead_curv_k = 0.0;
  bool lookahead_min_from_xte = false;
};

// "" when valid, else the Python ValueError text (the parameter named)
std::string validate(const Params &p);
// set one parameter from text (pp_core_check params file); false = unknown key or bad value
bool set_param(Params &p, const std::string &key, const std::string &value);

struct Pose {
  double x, y, th;
};

double wrap(double a);
std::string py_repr(double v);   // Python repr(float) (validate texts, status JSON numbers)
Pose project_pose(const Pose &pose, double v, double steer, double tau, double wheelbase);
Pose compose(const Pose &a, const Pose &b);
Pose inverse(const Pose &a);
Pose correction(const Pose &amcl_pose, const Pose &odom_at_amcl);
double pairwise_sum(const double *a, long n);   // numpy's pairwise summation (np.sum / np.mean)
double np_interp(double x, const std::vector<double> &xp, const std::vector<double> &fp);

struct Path {
  std::vector<double> x, y, yaw, s, kappa, seg;
  double length = 0.0;
  bool closed = true;
  int n = 0;
};
Path make_path(const std::vector<double> &x, const std::vector<double> &y, const std::vector<double> &yaw,
               const std::vector<double> &kappa, bool closed = true);
Path load_path(const std::string &fn);   // throws std::runtime_error

struct ProfileInfo {
  double lap_time_s = 0.0, v_min = 0.0, v_max = 0.0;
};
std::vector<double> speed_profile(const Path &path, double v_max, double a_lat, double a_accel, double a_brake,
                                  ProfileInfo *info = nullptr);

// P3: path points from index k forward `length` m of arc every `spacing` m, in the base_link frame of pose
void plan_points(const Path &path, int k, const Pose &pose, std::vector<double> &px, std::vector<double> &py,
                 double length = PLAN_LENGTH_M, double spacing = PLAN_SPACING_M);

struct StepResult {
  bool publish = false;
  std::string reason;      // "" = None
  double speed = 0.0, steer = 0.0;
  bool has_target = false; // false: NO_POSE early return (only publish / reason / speed / steer)
  double xte = 0.0, heading_err = 0.0, Ld = 0.0, Ld_base = 0.0, kappa_ahead = 0.0, tx = 0.0, ty = 0.0,
         v_target = 0.0;
  int idx = 0;
  bool active = false;
  std::optional<double> amcl_age_eff;
  std::optional<Pose> projected;
};

class Tracker {
public:
  Tracker(const Path &path, const Params &params, double wheelbase);   // throws std::invalid_argument
  std::optional<double> motion_age(double v, double now);
  int nearest(double x, double y);
  void target(int k, double Ld, double &tx, double &ty) const;
  double kappa_ahead(int k, double dist) const;
  std::string checks(std::optional<double> pose_age, double xte, double herr, std::optional<double> std_xy,
                     std::optional<double> std_yaw_deg, std::optional<double> amcl_age, double v) const;
  StepResult step(const std::optional<Pose> &pose, std::optional<double> v_meas, double now,
                  std::optional<double> pose_age = 0.0, std::optional<double> std_xy = std::nullopt,
                  std::optional<double> std_yaw_deg = std::nullopt, std::optional<double> amcl_age = std::nullopt,
                  const std::string &mux_mode = "AUTO_ACTIVE", bool mux_fresh = true);
  // log each stop reason once when it starts ("STOP PUBLISHING: r") and once when it clears ("cleared: r")
  std::vector<std::string> log_events(const std::string &reason, double now);

  Params p;
  Path path;
  double L;
  std::optional<int> idx;
  std::optional<double> active_since;
  std::vector<double> profile;
  bool has_profile = false;
  ProfileInfo profile_info;
  std::map<std::string, double> events;
  std::optional<double> moving_since, stand_since;
  double last_steer = 0.0;
};

}  // namespace pp
