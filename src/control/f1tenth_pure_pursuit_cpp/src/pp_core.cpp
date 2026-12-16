// pp_core.cpp (17 Dec, item P): port of pure_pursuit_driver.py (pure part). Every function names its Python original;
// the arithmetic is written in the Python evaluation order (left to right, no fused multiply-add).
#include "f1tenth_pure_pursuit_cpp/pp_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace pp {

const char *const STOPS[6] = {"NO_POSE", "POSE_STALE", "XTE_TOO_LARGE", "HEADING_ERROR_TOO_LARGE",
                              "AMCL_COVARIANCE_TOO_LARGE", "AMCL_STALE"};

// Python repr(float): shortest round-trip digits, fixed notation for decimal exponents -4 .. 15, else 1e-05 style
std::string py_repr(double v) {
  if (std::isnan(v)) {
    return "nan";
  }
  if (std::isinf(v)) {
    return v > 0 ? "inf" : "-inf";
  }
  if (v == 0.0) {
    return std::signbit(v) ? "-0.0" : "0.0";
  }
  char b[64];
  int prec = 1;
  for (; prec <= 17; ++prec) {
    std::snprintf(b, sizeof b, "%.*e", prec - 1, v);
    if (std::strtod(b, nullptr) == v) {
      break;
    }
  }
  const int e10 = std::atoi(std::strchr(b, 'e') + 1);
  if (-4 <= e10 && e10 < 16) {
    std::snprintf(b, sizeof b, "%.*f", std::max(prec - 1 - e10, 1), v);
    std::string s(b);
    while (s.size() > 2 && s.back() == '0' && s[s.size() - 2] != '.') {
      s.pop_back();
    }
    return s;
  }
  std::string m(b, std::strchr(b, 'e'));   // mantissa digits
  if (m.find('.') != std::string::npos) {
    while (m.back() == '0') {
      m.pop_back();
    }
    if (m.back() == '.') {
      m.pop_back();
    }
  }
  char eb[16];
  std::snprintf(eb, sizeof eb, "e%c%02d", e10 < 0 ? '-' : '+', std::abs(e10));
  return m + eb;
}

namespace {
std::string fmt_g(double v) {   // Python %g
  char b[64];
  std::snprintf(b, sizeof b, "%g", v);
  return b;
}
std::string fmt_r(double v) { return py_repr(v); }
}  // namespace

// validate()
std::string validate(const Params &p) {
  struct R {
    const char *k;
    double v, lo, hi;
  };
  const R rows[] = {{"speed_mps", p.speed_mps, 0.0, SPEED_CEILING},
                    {"accel_mps2", p.accel_mps2, 0.05, 3.0},
                    {"v_max_mps", p.v_max_mps, 0.0, SPEED_CEILING},
                    {"a_lat_mps2", p.a_lat_mps2, 0.1, 10.0},
                    {"a_accel_mps2", p.a_accel_mps2, 0.05, 5.0},
                    {"a_brake_mps2", p.a_brake_mps2, 0.05, 5.0},
                    {"max_steer_left_rad", p.max_steer_left_rad, 0.0, STEER_CEILING},
                    {"max_steer_right_rad", p.max_steer_right_rad, 0.0, STEER_CEILING},
                    {"lookahead_base_m", p.lookahead_base_m, 0.0, 3.0},
                    {"lookahead_gain_s", p.lookahead_gain_s, 0.0, 3.0},
                    {"lookahead_min_m", p.lookahead_min_m, 0.1, 3.0},
                    {"lookahead_max_m", p.lookahead_max_m, 0.1, 5.0},
                    {"max_pose_age_s", p.max_pose_age_s, 0.01, 1.0},
                    {"max_xte_m", p.max_xte_m, 0.05, 2.0},
                    {"max_heading_err_deg", p.max_heading_err_deg, 5.0, 90.0},
                    {"max_xy_std_m", p.max_xy_std_m, 0.01, 2.0},
                    {"max_yaw_std_deg", p.max_yaw_std_deg, 0.5, 90.0},
                    {"max_amcl_age_s", p.max_amcl_age_s, 0.1, 10.0},
                    {"publish_hz", p.publish_hz, 10.0, 50.0},
                    {"status_ttl_s", p.status_ttl_s, 0.05, 5.0},
                    {"speed_ttl_s", p.speed_ttl_s, 0.05, 5.0}};
  for (const R &r : rows) {
    const bool zero_ok = r.v == 0.0 && (std::string(r.k) == "lookahead_base_m" || std::string(r.k) == "lookahead_gain_s");
    if (!(std::isfinite(r.v) && ((r.lo < r.v && r.v <= r.hi) || zero_ok))) {
      return std::string(r.k) + " " + fmt_r(r.v) + " outside (" + fmt_g(r.lo) + ", " + fmt_g(r.hi) + "]";
    }
  }
  if (!(std::isfinite(p.lookahead_curv_k) && 0.0 <= p.lookahead_curv_k && p.lookahead_curv_k <= 10.0)) {
    return "lookahead_curv_k " + fmt_r(p.lookahead_curv_k) + " outside [0, 10]";
  }
  if (!(std::isfinite(p.steer_delay_s) && 0.0 <= p.steer_delay_s && p.steer_delay_s <= 0.6)) {
    return "steer_delay_s " + fmt_r(p.steer_delay_s) + " outside [0, 0.6]";
  }
  if (p.lookahead_min_m > p.lookahead_max_m) {
    char b[128];
    std::snprintf(b, sizeof b, "lookahead_min_m %.2f > lookahead_max_m %.2f", p.lookahead_min_m, p.lookahead_max_m);
    return b;
  }
  return "";
}

bool set_param(Params &p, const std::string &k, const std::string &v) {
  auto num = [&](double &dst) {
    char *end = nullptr;
    const double d = std::strtod(v.c_str(), &end);
    if (end == v.c_str() || *end != '\0') {
      return false;
    }
    dst = d;
    return true;
  };
  auto flag = [&](bool &dst) {
    if (v == "true" || v == "True" || v == "1") {
      dst = true;
    } else if (v == "false" || v == "False" || v == "0") {
      dst = false;
    } else {
      return false;
    }
    return true;
  };
  std::map<std::string, double *> d = {
      {"speed_mps", &p.speed_mps}, {"accel_mps2", &p.accel_mps2}, {"v_max_mps", &p.v_max_mps},
      {"a_lat_mps2", &p.a_lat_mps2}, {"a_accel_mps2", &p.a_accel_mps2}, {"a_brake_mps2", &p.a_brake_mps2},
      {"max_steer_left_rad", &p.max_steer_left_rad}, {"max_steer_right_rad", &p.max_steer_right_rad},
      {"lookahead_base_m", &p.lookahead_base_m}, {"lookahead_gain_s", &p.lookahead_gain_s},
      {"lookahead_min_m", &p.lookahead_min_m}, {"lookahead_max_m", &p.lookahead_max_m},
      {"max_pose_age_s", &p.max_pose_age_s}, {"max_xte_m", &p.max_xte_m},
      {"max_heading_err_deg", &p.max_heading_err_deg}, {"max_xy_std_m", &p.max_xy_std_m},
      {"max_yaw_std_deg", &p.max_yaw_std_deg}, {"max_amcl_age_s", &p.max_amcl_age_s},
      {"publish_hz", &p.publish_hz}, {"status_ttl_s", &p.status_ttl_s}, {"speed_ttl_s", &p.speed_ttl_s},
      {"steer_delay_s", &p.steer_delay_s}, {"lookahead_curv_k", &p.lookahead_curv_k}};
  std::map<std::string, bool *> b = {{"speed_profile", &p.speed_profile},
                                     {"amcl_age_from_motion_start", &p.amcl_age_from_motion_start},
                                     {"lookahead_min_from_xte", &p.lookahead_min_from_xte}};
  std::map<std::string, std::string *> s = {{"path_csv", &p.path_csv}, {"map_frame", &p.map_frame},
                                            {"odom_frame", &p.odom_frame}, {"base_frame", &p.base_frame},
                                            {"amcl_pose_topic", &p.amcl_pose_topic},
                                            {"speed_topic", &p.speed_topic}};
  if (d.count(k)) {
    return num(*d[k]);
  }
  if (b.count(k)) {
    return flag(*b[k]);
  }
  if (s.count(k)) {
    *s[k] = v;
    return true;
  }
  return false;
}

// wrap(): (a + pi) % (2 pi) - pi with Python's float modulo (result has the divisor's sign)
double wrap(double a) {
  const double w = 2 * M_PI;
  double m = std::fmod(a + M_PI, w);
  if (m != 0.0) {
    if ((w < 0) != (m < 0)) {
      m += w;
    }
  } else {
    m = std::copysign(0.0, w);
  }
  return m - M_PI;
}

// project_pose()
Pose project_pose(const Pose &pose, double v, double steer, double tau, double wheelbase) {
  const double ds = v * tau;
  const double k = std::tan(steer) / wheelbase;
  const double dth = k * ds;
  double dx, dy;
  if (std::fabs(k) < 1e-6) {
    dx = ds;
    dy = 0.0;
  } else {
    dx = std::sin(dth) / k;
    dy = (1.0 - std::cos(dth)) / k;
  }
  const double c = std::cos(pose.th), s = std::sin(pose.th);
  return {pose.x + c * dx - s * dy, pose.y + s * dx + c * dy, wrap(pose.th + dth)};
}

// compose(): a * b
Pose compose(const Pose &a, const Pose &b) {
  const double c = std::cos(a.th), s = std::sin(a.th);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.th + b.th)};
}

// inverse()
Pose inverse(const Pose &a) {
  const double c = std::cos(a.th), s = std::sin(a.th);
  return {-c * a.x - s * a.y, s * a.x - c * a.y, wrap(-a.th)};
}

// correction()
Pose correction(const Pose &amcl_pose, const Pose &odom_at_amcl) { return compose(amcl_pose, inverse(odom_at_amcl)); }

// numpy pairwise_sum_DOUBLE (PW_BLOCKSIZE 128); np.sum(a) = 0 + pairwise_sum(a)
double pairwise_sum(const double *a, long n) {
  if (n < 8) {
    double res = 0.;
    for (long i = 0; i < n; i++) {
      res += a[i];
    }
    return res;
  }
  if (n <= 128) {
    double r[8];
    for (int j = 0; j < 8; j++) {
      r[j] = a[j];
    }
    long i;
    for (i = 8; i < n - (n % 8); i += 8) {
      for (int j = 0; j < 8; j++) {
        r[j] += a[i + j];
      }
    }
    double res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
    for (; i < n; i++) {
      res += a[i];
    }
    return res;
  }
  long n2 = n / 2;
  n2 -= n2 % 8;
  return pairwise_sum(a, n2) + pairwise_sum(a + n2, n - n2);
}

static double np_sum(const std::vector<double> &a) { return 0.0 + pairwise_sum(a.data(), (long)a.size()); }

// np.interp for one x (xp increasing): left / right = fp[0] / fp[-1]; slope * (x - xp[j]) + fp[j]
double np_interp(double x, const std::vector<double> &xp, const std::vector<double> &fp) {
  const size_t n = xp.size();
  if (x > xp[n - 1]) {
    return fp[n - 1];
  }
  if (x < xp[0]) {
    return fp[0];
  }
  if (x == xp[n - 1]) {
    return fp[n - 1];
  }
  size_t j = std::upper_bound(xp.begin(), xp.end(), x) - xp.begin() - 1;   // xp[j] <= x < xp[j + 1]
  const double slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
  double r = slope * (x - xp[j]) + fp[j];
  if (std::isnan(r)) {   // numpy: inf slopes -> the other formulation
    r = slope * (x - xp[j + 1]) + fp[j + 1];
    if (std::isnan(r) && fp[j] == fp[j + 1]) {
      r = fp[j];
    }
  }
  return r;
}

// make_path()
Path make_path(const std::vector<double> &x, const std::vector<double> &y, const std::vector<double> &yaw,
               const std::vector<double> &kappa, bool closed) {
  Path P;
  P.n = (int)x.size();
  P.x = x;
  P.y = y;
  P.closed = closed;
  P.seg.resize(P.n);
  for (int i = 0; i < P.n; i++) {
    const int j = (i + 1) % P.n;   // np.diff(np.append(x, x[0]))
    P.seg[i] = std::hypot(x[j] - x[i], y[j] - y[i]);
  }
  if (!closed) {
    P.seg[P.n - 1] = 0.0;
  }
  P.s.assign(P.n, 0.0);
  double acc = 0.0;
  for (int i = 0; i + 1 < P.n; i++) {   // np.cumsum (sequential), shifted by one
    acc += P.seg[i];
    P.s[i + 1] = acc;
  }
  if (yaw.empty()) {
    P.yaw.resize(P.n);
    for (int i = 0; i < P.n; i++) {
      const int a = (i + 1) % P.n, b = (i - 1 + P.n) % P.n;
      P.yaw[i] = std::atan2(y[a] - y[b], x[a] - x[b]);
    }
    if (!closed) {
      P.yaw[0] = std::atan2(y[1] - y[0], x[1] - x[0]);
      P.yaw[P.n - 1] = std::atan2(y[P.n - 1] - y[P.n - 2], x[P.n - 1] - x[P.n - 2]);
    }
  } else {
    P.yaw = yaw;
  }
  P.kappa = kappa.empty() ? std::vector<double>(P.n, 0.0) : kappa;
  P.length = np_sum(P.seg);
  return P;
}

// load_path(): race_path.py CSV, columns by name (x, y, yaw, s, curvature)
Path load_path(const std::string &fn) {
  std::ifstream f(fn);
  if (!f) {
    throw std::runtime_error(fn + ": cannot open");
  }
  std::string line;
  std::getline(f, line);
  if (!line.empty() && line.back() == '\r') {
    line.pop_back();
  }
  std::vector<std::string> head;
  {
    std::stringstream ss(line);
    std::string c;
    while (std::getline(ss, c, ',')) {
      head.push_back(c);
    }
  }
  auto col = [&](const char *name) {
    for (size_t i = 0; i < head.size(); i++) {
      if (head[i] == name) {
        return (int)i;
      }
    }
    throw std::runtime_error(fn + ": no column " + name);
  };
  const int cx = col("x"), cy = col("y"), cyaw = col("yaw"), cs = col("s"), ck = col("curvature");
  (void)cs;
  std::vector<double> x, y, yaw, k;
  while (std::getline(f, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line.empty()) {
      continue;
    }
    std::vector<std::string> v;
    std::stringstream ss(line);
    std::string c;
    while (std::getline(ss, c, ',')) {
      v.push_back(c);
    }
    const int need = std::max({cx, cy, cyaw, ck});
    if ((int)v.size() <= need) {
      throw std::runtime_error(fn + ": short row");
    }
    x.push_back(std::stod(v[cx]));
    y.push_back(std::stod(v[cy]));
    yaw.push_back(std::stod(v[cyaw]));
    k.push_back(std::stod(v[ck]));
  }
  if (x.size() < 10) {
    throw std::runtime_error(fn + ": " + std::to_string(x.size()) + " points (need >= 10)");
  }
  return make_path(x, y, yaw, k, true);
}

// speed_profile()
std::vector<double> speed_profile(const Path &path, double v_max, double a_lat, double a_accel, double a_brake,
                                  ProfileInfo *info) {
  const int n = path.n;
  const std::vector<double> &seg = path.seg;
  std::vector<double> v(n);
  for (int i = 0; i < n; i++) {
    v[i] = std::min(v_max, std::sqrt(a_lat / std::max(std::fabs(path.kappa[i]), 1e-4)));
  }
  const int m = path.closed ? n : n - 1;
  for (int it = 0; it < 200; it++) {
    const std::vector<double> old = v;
    for (int i = 0; i < m; i++) {
      const int j = (i + 1) % n;
      const double c = std::sqrt(v[i] * v[i] + 2 * a_accel * seg[i]);
      if (c < v[j]) {
        v[j] = c;
      }
    }
    for (int i = m - 1; i >= 0; i--) {
      const int j = (i + 1) % n;
      const double c = std::sqrt(v[j] * v[j] + 2 * a_brake * seg[i]);
      if (c < v[i]) {
        v[i] = c;
      }
    }
    double dmax = 0.0;
    for (int i = 0; i < n; i++) {
      dmax = std::max(dmax, std::fabs(v[i] - old[i]));
    }
    if (dmax < 1e-9) {
      break;
    }
  }
  if (info) {
    std::vector<double> t(n);
    for (int i = 0; i < n; i++) {
      const double vv = 0.5 * (v[i] + v[(i + 1) % n]);
      t[i] = seg[i] / std::max(vv, 1e-3);
    }
    info->lap_time_s = std::round(np_sum(t) * 100.0) / 100.0;
    info->v_min = *std::min_element(v.begin(), v.end());
    info->v_max = *std::max_element(v.begin(), v.end());
  }
  return v;
}

// P3 plan_points() (pure_pursuit_driver.py)
void plan_points(const Path &P, int k, const Pose &pose, std::vector<double> &px, std::vector<double> &py,
                 double length, double spacing) {
  const double L = P.length;
  std::vector<double> ss(P.s), xx(P.x), yy(P.y);
  ss.push_back(L);
  xx.push_back(P.x[0]);
  yy.push_back(P.y[0]);
  const long cnt = (long)std::ceil((length + 1e-9 - 0.0) / spacing);   // np.arange(0, length + 1e-9, spacing)
  const double c = std::cos(pose.th), sn = std::sin(pose.th);
  px.resize(cnt);
  py.resize(cnt);
  for (long i = 0; i < cnt; i++) {
    double su = P.s[k] + (double)i * spacing;
    double m = std::fmod(su, L);   // np.mod (Python sign rule; L > 0)
    if (m != 0.0 && m < 0) {
      m += L;
    }
    const double gx = np_interp(m, ss, xx), gy = np_interp(m, ss, yy);
    const double dx = gx - pose.x, dy = gy - pose.y;
    px[i] = c * dx + sn * dy;
    py[i] = -sn * dx + c * dy;
  }
}

// ------------------------------------------------------------------------------------------------ Tracker
Tracker::Tracker(const Path &path_, const Params &params, double wheelbase) : p(params), path(path_), L(wheelbase) {
  const std::string bad = validate(p);
  if (!bad.empty()) {
    throw std::invalid_argument(bad);
  }
  if (p.speed_profile) {
    profile = speed_profile(path, p.v_max_mps, p.a_lat_mps2, p.a_accel_mps2, p.a_brake_mps2, &profile_info);
    has_profile = true;
  }
}

std::optional<double> Tracker::motion_age(double v, double now) {
  if (std::fabs(v) > MOVING_MPS) {
    stand_since.reset();
    if (!moving_since) {
      moving_since = now;
    }
  } else {
    if (!stand_since) {
      stand_since = now;
    }
    if (now - *stand_since >= STAND_RESET_S) {
      moving_since.reset();
    }
  }
  if (!moving_since) {
    return std::nullopt;
  }
  return now - *moving_since;
}

int Tracker::nearest(double x, double y) {
  const Path &P = path;
  const int n = P.n;
  std::vector<long> j;
  if (!idx) {
    for (int i = 0; i < n; i++) {
      j.push_back(i);
    }
  } else {
    const double mean = np_sum(P.seg) / (double)n;
    const long back = (long)(1.0 / std::max(mean, 1e-3)), fwd = (long)(3.0 / std::max(mean, 1e-3));
    for (long i = *idx - back; i <= *idx + fwd; i++) {
      long q = i;
      if (P.closed) {
        q = ((i % n) + n) % n;
      } else {
        q = std::min<long>(std::max<long>(i, 0), n - 1);
      }
      j.push_back(q);
    }
  }
  double best = 0.0;
  long kb = 0;
  for (size_t t = 0; t < j.size(); t++) {
    const double dx = P.x[j[t]] - x, dy = P.y[j[t]] - y;
    const double d2 = dx * dx + dy * dy;
    if (t == 0 || d2 < best) {
      best = d2;
      kb = j[t];
    }
  }
  int k = (int)kb;
  if (idx && best > 1.0) {   // lost the window (relocalised): global search
    double b2 = 0.0;
    for (int i = 0; i < n; i++) {
      const double dx = P.x[i] - x, dy = P.y[i] - y;
      const double d2 = dx * dx + dy * dy;
      if (i == 0 || d2 < b2) {
        b2 = d2;
        k = i;
      }
    }
  }
  idx = k;
  return k;
}

void Tracker::target(int k, double Ld, double &tx, double &ty) const {
  const Path &P = path;
  const int n = P.n;
  double acc = 0.0;
  int i = k;
  for (int it = 0; it < n; it++) {
    const int j = P.closed ? (i + 1) % n : std::min(i + 1, n - 1);
    if (j == i) {
      tx = P.x[i];
      ty = P.y[i];
      return;
    }
    const double seg = P.seg[i];
    if (acc + seg >= Ld) {
      const double f = (Ld - acc) / std::max(seg, 1e-9);
      tx = P.x[i] + f * (P.x[j] - P.x[i]);
      ty = P.y[i] + f * (P.y[j] - P.y[i]);
      return;
    }
    acc += seg;
    i = j;
  }
  tx = P.x[k];
  ty = P.y[k];
}

double Tracker::kappa_ahead(int k, double dist) const {
  const Path &P = path;
  const int n = P.n;
  double best = std::fabs(P.kappa[k]), acc = 0.0;
  int i = k;
  for (int it = 0; it < n; it++) {
    const int j = P.closed ? (i + 1) % n : std::min(i + 1, n - 1);
    if (j == i) {
      break;
    }
    acc += P.seg[i];
    best = std::max(best, std::fabs(P.kappa[j]));
    if (acc >= dist) {
      break;
    }
    i = j;
  }
  return best;
}

std::string Tracker::checks(std::optional<double> pose_age, double xte, double herr, std::optional<double> std_xy,
                            std::optional<double> std_yaw_deg, std::optional<double> amcl_age, double v) const {
  if (!pose_age) {
    return "NO_POSE";
  }
  if (*pose_age > p.max_pose_age_s) {
    return "POSE_STALE";
  }
  if (std_xy && (*std_xy > p.max_xy_std_m || *std_yaw_deg > p.max_yaw_std_deg)) {
    return "AMCL_COVARIANCE_TOO_LARGE";
  }
  if (amcl_age && *amcl_age > p.max_amcl_age_s && std::fabs(v) > MOVING_MPS) {
    return "AMCL_STALE";
  }
  if (std::fabs(xte) > p.max_xte_m) {
    return "XTE_TOO_LARGE";
  }
  if (std::fabs(herr * (180.0 / M_PI)) > p.max_heading_err_deg) {   // math.degrees
    return "HEADING_ERROR_TOO_LARGE";
  }
  return "";
}

StepResult Tracker::step(const std::optional<Pose> &pose, std::optional<double> v_meas, double now,
                         std::optional<double> pose_age, std::optional<double> std_xy,
                         std::optional<double> std_yaw_deg, std::optional<double> amcl_age,
                         const std::string &mux_mode, bool mux_fresh) {
  StepResult r;
  const Path &P = path;
  const std::optional<double> m_age = motion_age(v_meas ? std::fabs(*v_meas) : 0.0, now);
  if (!pose) {
    r.publish = false;
    r.reason = "NO_POSE";
    return r;
  }
  double x = pose->x, y = pose->y, th = pose->th;
  int k = nearest(x, y);
  const double nx = -std::sin(P.yaw[k]), ny = std::cos(P.yaw[k]);
  const double xte = (x - P.x[k]) * nx + (y - P.y[k]) * ny;
  const double herr = wrap(th - P.yaw[k]);
  const double v = v_meas ? std::fabs(*v_meas) : 0.0;
  double Ld = std::min(p.lookahead_max_m, std::max(p.lookahead_min_m, p.lookahead_base_m + p.lookahead_gain_s * v));
  const double Ld_base = Ld, kap = kappa_ahead(k, Ld);
  if (p.lookahead_curv_k > 0) {
    Ld = std::max(p.lookahead_min_m, Ld_base / (1.0 + p.lookahead_curv_k * kap));
  }
  if (p.lookahead_min_from_xte) {
    Ld = std::max(Ld, std::sqrt(2.0) * std::fabs(xte));
  }
  std::optional<Pose> proj;
  int k_meas = k;
  if (p.steer_delay_s > 0 && v > 0) {
    proj = project_pose({x, y, th}, v, last_steer, p.steer_delay_s, L);
    x = proj->x;
    y = proj->y;
    th = proj->th;
    k_meas = k;
    k = nearest(x, y);
    idx = k_meas;
  }
  double tx, ty;
  target(k, Ld, tx, ty);
  const double dx = tx - x, dy = ty - y;
  const double c = std::cos(th), s = std::sin(th);
  const double lx = c * dx + s * dy, ly = -s * dx + c * dy;
  const double d = std::max(std::hypot(lx, ly), 1e-6);
  const double alpha = std::atan2(ly, lx);
  double steer = std::atan2(2.0 * L * std::sin(alpha), d);
  steer = std::max(-p.max_steer_right_rad, std::min(p.max_steer_left_rad, steer));
  last_steer = steer;
  if (proj) {
    k = k_meas;
  }
  const double v_target = has_profile ? profile[k] : p.speed_mps;
  if (amcl_age && p.amcl_age_from_motion_start && m_age) {
    amcl_age = std::min(*amcl_age, *m_age);
  }
  const std::string reason = checks(pose_age, xte, herr, std_xy, std_yaw_deg, amcl_age, v);
  const bool active = mux_fresh && mux_mode == "AUTO_ACTIVE";
  if (!active) {
    active_since.reset();
  } else if (!active_since) {
    active_since = now;
  }
  const double speed = active ? std::min(v_target, p.accel_mps2 * (now - *active_since)) : 0.0;
  r.publish = reason.empty();
  r.reason = reason;
  r.speed = reason.empty() ? speed : 0.0;
  r.steer = steer;
  r.has_target = true;
  r.xte = xte;
  r.heading_err = herr;
  r.Ld = Ld;
  r.Ld_base = Ld_base;
  r.kappa_ahead = kap;
  r.tx = tx;
  r.ty = ty;
  r.v_target = v_target;
  r.idx = k;
  r.active = active;
  r.amcl_age_eff = amcl_age;
  if (proj) {
    r.projected = Pose{std::round(proj->x * 1e4) / 1e4, std::round(proj->y * 1e4) / 1e4,
                       std::round(proj->th * 1e4) / 1e4};
  }
  return r;
}

std::vector<std::string> Tracker::log_events(const std::string &reason, double now) {
  std::vector<std::string> out;
  for (const char *r : STOPS) {
    const bool on = reason == r;
    if (on && !events.count(r)) {
      events[r] = now;
      out.push_back(std::string("STOP PUBLISHING: ") + r);
    } else if (!on && events.count(r)) {
      events.erase(r);
      out.push_back(std::string("cleared: ") + r);
    }
  }
  return out;
}

}  // namespace pp
