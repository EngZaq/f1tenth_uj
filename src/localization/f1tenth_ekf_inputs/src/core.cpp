// Port of tools/real_car_tests/ekf_shadow_inputs.py (git ce495e7). Function names = the Python names; evaluation
// order of every sum / product kept (compiled with -ffp-contract=off) so the outputs match the Python ones.
#include "f1tenth_ekf_inputs/core.hpp"

#include <algorithm>
#include <cstdio>

#include "f1tenth_ekf_inputs/mini_json.hpp"

namespace f1tenth_ekf_inputs
{

double vesc_vx(double erpm, double gain)
{
  return erpm / gain;      // ERPM > 0 = forward on this car (T4 bags)
}

bool brake_active(const std::string & status_text)
{
  // py: json.loads(status_text).get('phase') in BRAKE_PHASES; ValueError / AttributeError -> False
  mini_json::Value v;
  if (!mini_json::parse(status_text, v) || v.type != mini_json::Value::Object) {
    return false;
  }
  const mini_json::Value * ph = v.get("phase");
  return ph != nullptr && ph->type == mini_json::Value::String && ph->str == BRAKE_PHASE;
}

bool vesc_deweighted(double erpm, bool braking)
{
  return braking || (0.0 < std::fabs(erpm) && std::fabs(erpm) < SENSORLESS_ERPM);
}

double vesc_vx_variance(double erpm, bool braking, bool deweight)
{
  return R_VESC_VX * ((deweight && vesc_deweighted(erpm, braking)) ? DEWEIGHT : 1.0);
}

double yaw_rate(double gz, double bias)
{
  return -(gz - bias);     // IMU z points down (YAW_MODE 'gz')
}

double yaw_rate_vec(const std::array<double, 3> & gyro, const Calib & cal, bool mode_gz)
{
  if (mode_gz || !cal.has_up) {
    return yaw_rate(gyro[2], cal.bias_gz);
  }
  // py: sum(u * (g - b) for u, g, b in zip(cal['up'], gyro, cal['bias'])) (left to right, starting at 0)
  double s = 0.0;
  for (int i = 0; i < 3; ++i) {
    s = s + cal.up[i] * (gyro[i] - cal.bias[i]);
  }
  return s;
}

double forward_accel(const std::array<double, 3> & accel, const Calib & cal)
{
  // py: sum(a * f for a, f in zip(accel, cal['forward'])) * G0 / cal['g_norm']
  double s = 0.0;
  for (int i = 0; i < 3; ++i) {
    s = s + accel[i] * cal.forward[i];
  }
  return s * G0 / cal.g_norm;
}

// ---------------------------------------------------------------- statistics (Python sums exactly)
double mean_col(const std::vector<std::array<double, 3>> & v, int col)
{
  long double sum = 0.0L;     // wider than double (py statistics.mean sums exactly)
  for (const auto & r : v) {
    sum += r[col];
  }
  return static_cast<double>(sum / static_cast<long double>(v.size()));
}

double pstdev_col(const std::vector<std::array<double, 3>> & v, int col)
{
  long double sum = 0.0L;
  for (const auto & r : v) {
    sum += r[col];
  }
  const long double m = sum / static_cast<long double>(v.size());
  long double ss = 0.0L, comp = 0.0L;
  for (const auto & r : v) {
    const long double d = static_cast<long double>(r[col]) - m;
    const long double y = d * d - comp;
    const long double t = ss + y;
    comp = (t - ss) - y;
    ss = t;
  }
  const double var = static_cast<double>(ss / static_cast<long double>(v.size()));
  return std::sqrt(var);
}

void StillCalib::add(const std::array<double, 3> & gyro, const std::array<double, 3> & accel)
{
  g_.push_back(gyro);
  a_.push_back(accel);
}

bool StillCalib::result(Calib & out) const
{
  if (g_.size() < CALIB_MIN) {
    return false;
  }
  double gstd = pstdev_col(g_, 0);
  gstd = std::max(gstd, pstdev_col(g_, 1));
  gstd = std::max(gstd, pstdev_col(g_, 2));
  out = Calib();
  out.gyro_std = gstd;
  if (gstd > GYRO_STILL_STD) {
    out.moving = true;
    return true;
  }
  std::array<double, 3> grav{{mean_col(a_, 0), mean_col(a_, 1), mean_col(a_, 2)}};
  const double n = std::sqrt(0.0 + grav[0] * grav[0] + grav[1] * grav[1] + grav[2] * grav[2]);
  std::array<double, 3> gh{{grav[0] / n, grav[1] / n, grav[2] / n}};
  double dot = 0.0;
  for (int i = 0; i < 3; ++i) {
    dot = dot + IMU_FORWARD[i] * gh[i];
  }
  std::array<double, 3> fwd{};
  for (int i = 0; i < 3; ++i) {
    fwd[i] = IMU_FORWARD[i] - dot * gh[i];
  }
  const double fn = std::sqrt(0.0 + fwd[0] * fwd[0] + fwd[1] * fwd[1] + fwd[2] * fwd[2]);
  out.moving = false;
  out.bias = {{mean_col(g_, 0), mean_col(g_, 1), mean_col(g_, 2)}};
  out.bias_gz = out.bias[2];
  out.up = gh;
  out.gravity = grav;
  out.g_norm = n;
  out.forward = {{fwd[0] / fn, fwd[1] / fn, fwd[2] / fn}};
  // py: math.degrees(math.asin(min(1.0, abs(dot)))); math.degrees(x) = x * (180 / pi)
  out.tilt_deg = std::asin(std::min(1.0, std::fabs(dot))) * (180.0 / M_PI);
  out.has_up = true;
  return true;
}

// ---------------------------------------------------------------- RF2O freshness
void Rf2oFreshness::add(double t_recv, double t_stamp)
{
  if (has_last_) {
    max_gap_ = std::max(max_gap_, t_recv - last_);
  }
  if (!has_t0_) {
    t0_ = t_recv;
    has_t0_ = true;
  }
  last_ = t_recv;
  has_last_ = true;
  stale_ = false;
  n_ += 1;
  lat_.push_back(t_recv - t_stamp);
}

bool Rf2oFreshness::check(double now, double & age)
{
  if (!has_last_) {
    return false;
  }
  age = now - last_;
  if (age > RF2O_STALE_S && !stale_) {
    stale_ = true;
    stale_events_ += 1;
  }
  return true;
}

Rf2oReport Rf2oFreshness::report(double now)
{
  Rf2oReport r;
  const double span = has_t0_ ? (now - t0_) : 0.0;
  std::vector<double> lat = lat_;
  std::sort(lat.begin(), lat.end());
  r.hz = span > 0 ? static_cast<double>(n_) / span : 0.0;
  r.n = n_;
  r.max_gap_s = max_gap_;
  r.has_lat = !lat.empty();
  if (r.has_lat) {
    r.lat_med_ms = 1e3 * lat[lat.size() / 2];
    r.lat_max_ms = 1e3 * lat.back();
  }
  r.stale_events = stale_events_;
  n_ = 0;
  lat_.clear();
  max_gap_ = 0.0;
  t0_ = now;
  has_t0_ = true;
  return r;
}

std::string rf2o_report_line(const Rf2oReport & r, bool & ok)
{
  char lat[64];
  if (r.has_lat) {
    std::snprintf(lat, sizeof(lat), "%.0f / %.0f ms", r.lat_med_ms, r.lat_max_ms);
  } else {
    std::snprintf(lat, sizeof(lat), "-");
  }
  char buf[256];
  std::snprintf(buf, sizeof(buf),
    "RF2O freshness (10 s): %.1f Hz, max gap %.2f s, latency median / max %s, stale events total %ld",
    r.hz, r.max_gap_s, lat, r.stale_events);
  ok = r.hz >= RF2O_REPORT_MIN_HZ && r.max_gap_s <= RF2O_STALE_S;
  return buf;
}

// ---------------------------------------------------------------- messages
namespace
{
template<size_t N>
void diag(std::array<double, N> & cov, int n, double big = BIG)   // py _diag
{
  for (int i = 0; i < n; ++i) {
    cov[(n + 1) * i] = big;
  }
}
}  // namespace

OdomOut vesc_msg(Stamp stamp, double erpm, bool braking, double gain, bool deweight)
{
  OdomOut o;
  o.stamp = stamp;
  o.vx = vesc_vx(erpm, gain);
  diag(o.pose_cov, 6);
  diag(o.twist_cov, 6);
  o.twist_cov[0] = vesc_vx_variance(erpm, braking, deweight);
  o.twist_cov[7] = R_VY;
  return o;
}

ImuOut imu_msg(Stamp stamp, const std::array<double, 3> & gyro, const std::array<double, 3> & accel,
  const Calib & cal)
{
  ImuOut o;
  o.stamp = stamp;
  o.wz = yaw_rate_vec(gyro, cal);
  o.angular_velocity_cov = {{BIG, 0.0, 0.0, 0.0, BIG, 0.0, 0.0, 0.0, R_IMU_WZ}};
  o.ax = forward_accel(accel, cal);
  o.linear_acceleration_cov = {{R_AX, 0.0, 0.0, 0.0, BIG, 0.0, 0.0, 0.0, BIG}};
  o.orientation_cov[0] = -1.0;
  return o;
}

OdomOut rf2o_msg(Stamp src_stamp, double vx, double wz, const Stamp * arrival)
{
  OdomOut o;
  o.stamp = arrival ? *arrival : src_stamp;
  o.vx = vx;
  o.wz = wz;
  diag(o.pose_cov, 6);
  diag(o.twist_cov, 6);
  o.twist_cov[0] = R_RF_VX;      // py rf2o_vx_variance(False): degeneracy_mode is not ported
  o.twist_cov[35] = R_RF_WZ;
  return o;
}

// ---------------------------------------------------------------- callbacks
InputsCore::InputsCore(double gain, bool no_rf2o, bool rf2o_arrival, Sinks sinks, int64_t t_start_ns)
: gain_(gain), no_rf2o_(no_rf2o), rf2o_arrival_(rf2o_arrival), sinks_(std::move(sinks)), t_start_ns_(t_start_ns)
{
}

void InputsCore::on_status(const std::string & text, int64_t now_ns)
{
  braking_ = brake_active(text);
  status_at_ns_ = now_ns;
  has_status_ = true;
}

void InputsCore::check_status(int64_t now_ns)
{
  if (!has_status_ || (now_ns - status_at_ns_) > STATUS_MAX_AGE_NS) {
    char buf[160];
    std::snprintf(buf, sizeof(buf), "No /t1b_stop_converter/status: brake de-weighting OFF (|ERPM| < %.0f rule only).",
      SENSORLESS_ERPM);
    if (sinks_.log) {sinks_.log(Level::Warn, buf);}
    braking_ = false;
  }
}

void InputsCore::on_core(Stamp stamp, double erpm)
{
  sinks_.odom(Out::Vesc, vesc_msg(stamp, erpm, braking_, gain_, false));
  sinks_.odom(Out::VescDw, vesc_msg(stamp, erpm, braking_, gain_, true));
}

void InputsCore::on_imu(Stamp stamp, const std::array<double, 3> & gyro, const std::array<double, 3> & accel)
{
  if (!has_cal_) {
    calib_.add(gyro, accel);
    if (calib_.size() >= CALIB_SAMPLES) {
      Calib r;
      const bool have = calib_.result(r);
      char buf[200];
      if (have && !r.moving) {
        cal_ = r;
        has_cal_ = true;
        std::snprintf(buf, sizeof(buf), "IMU still calibration OK: gz bias %.5f rad/s, tilt %.1f deg, |g| %.3f",
          r.bias_gz, r.tilt_deg, r.g_norm);
        if (sinks_.log) {sinks_.log(Level::Info, buf);}
        if (sinks_.calibrated) {sinks_.calibrated(cal_);}
      } else {
        std::snprintf(buf, sizeof(buf), "IMU still calibration: MOTION (gyro std %.2f deg/s). Keep the car still; "
          "retrying.", (have ? r.gyro_std : 0.0) * (180.0 / M_PI));
        if (sinks_.log) {sinks_.log(Level::Warn, buf);}
        calib_ = StillCalib();
      }
    }
    return;
  }
  sinks_.imu(imu_msg(stamp, gyro, accel, cal_));
}

void InputsCore::on_rf2o(Stamp src_stamp, double vx, double wz, int64_t now_ns, Stamp arrival)
{
  if (no_rf2o_) {
    return;
  }
  fresh_.add(static_cast<double>(now_ns) * 1e-9, src_stamp.sec + src_stamp.nanosec * 1e-9);
  sinks_.odom(Out::Rf2o, rf2o_msg(src_stamp, vx, wz, rf2o_arrival_ ? &arrival : nullptr));
}

void InputsCore::check_rf2o(int64_t now_ns)
{
  const long n0 = fresh_.stale_events();
  double age = 0.0;
  const double now_s = static_cast<double>(now_ns) * 1e-9;
  char buf[200];
  if (!fresh_.check(now_s, age)) {
    if ((now_ns - t_start_ns_) > RF2O_MISSING_AFTER_NS && now_s - missing_logged_at_ >= RF2O_MISSING_THROTTLE_S) {
      missing_logged_at_ = now_s;
      if (sinks_.log) {sinks_.log(Level::Warn, "RF2O MISSING: no /odom_rf2o yet: C1 has no fallback speed.");}
    }
  } else if (fresh_.stale_events() > n0) {
    std::snprintf(buf, sizeof(buf), "RF2O STALE: no /odom_rf2o for %.2f s (> %.1f s = EKF sensor_timeout): C1 has no "
      "fallback while the VESC is de-weighted.", age, RF2O_STALE_S);
    if (sinks_.log) {sinks_.log(Level::Warn, buf);}
  }
}

void InputsCore::report_rf2o(int64_t now_ns)
{
  const Rf2oReport r = fresh_.report(static_cast<double>(now_ns) * 1e-9);
  bool ok = false;
  const std::string line = rf2o_report_line(r, ok);
  if (sinks_.log) {sinks_.log(ok ? Level::Info : Level::Warn, (ok ? "OK   " : "FAIL ") + line);}
}

// ---------------------------------------------------------------- calibration file
namespace
{
std::string arr3(const std::array<double, 3> & a)
{
  return "[" + mini_json::number(a[0]) + ", " + mini_json::number(a[1]) + ", " + mini_json::number(a[2]) + "]";
}

bool num(const mini_json::Value & o, const char * k, double & out)
{
  const mini_json::Value * v = o.get(k);
  if (!v || v->type != mini_json::Value::Number || !std::isfinite(v->num)) {return false;}
  out = v->num;
  return true;
}

bool vec3(const mini_json::Value & o, const char * k, std::array<double, 3> & out)
{
  const mini_json::Value * v = o.get(k);
  if (!v || v->type != mini_json::Value::Array || v->arr.size() != 3) {return false;}
  for (int i = 0; i < 3; ++i) {
    if (v->arr[i].type != mini_json::Value::Number || !std::isfinite(v->arr[i].num)) {return false;}
    out[i] = v->arr[i].num;
  }
  return true;
}
}  // namespace

std::string calib_to_json(const Calib & c, const std::string & launch_id, double unix_time)
{
  std::string s = "{";
  s += "\"launch_id\": " + mini_json::quote(launch_id);
  s += ", \"unix_time\": " + mini_json::number(unix_time);
  s += ", \"bias\": " + arr3(c.bias);
  s += ", \"up\": " + arr3(c.up);
  s += ", \"forward\": " + arr3(c.forward);
  s += ", \"gravity\": " + arr3(c.gravity);
  s += ", \"g_norm\": " + mini_json::number(c.g_norm);
  s += ", \"gyro_std\": " + mini_json::number(c.gyro_std);
  s += ", \"tilt_deg\": " + mini_json::number(c.tilt_deg);
  s += "}\n";
  return s;
}

bool calib_from_json(const std::string & text, Calib & c, std::string & launch_id, double & unix_time)
{
  mini_json::Value v;
  if (!mini_json::parse(text, v) || v.type != mini_json::Value::Object) {
    return false;
  }
  Calib r;
  if (!vec3(v, "bias", r.bias) || !vec3(v, "up", r.up) || !vec3(v, "forward", r.forward) ||
    !num(v, "g_norm", r.g_norm) || !num(v, "gyro_std", r.gyro_std) || !num(v, "tilt_deg", r.tilt_deg) ||
    !(r.g_norm > 0.0))
  {
    return false;
  }
  if (!vec3(v, "gravity", r.gravity)) {
    r.gravity = {{r.up[0] * r.g_norm, r.up[1] * r.g_norm, r.up[2] * r.g_norm}};
  }
  r.bias_gz = r.bias[2];
  r.moving = false;
  r.has_up = true;
  const mini_json::Value * id = v.get("launch_id");
  launch_id = (id && id->type == mini_json::Value::String) ? id->str : std::string();
  unix_time = 0.0;
  num(v, "unix_time", unix_time);
  c = r;
  return true;
}

}  // namespace f1tenth_ekf_inputs
