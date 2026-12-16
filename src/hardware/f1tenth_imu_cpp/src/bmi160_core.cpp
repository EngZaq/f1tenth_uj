// f1tenth_imu_cpp: core of bmi160_node.py (see bmi160_core.hpp)
#include "f1tenth_imu_cpp/bmi160_core.hpp"

#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace f1tenth_imu_cpp
{
int signed16(uint8_t lsb, uint8_t msb)
{
  int value = (static_cast<int>(msb) << 8) | static_cast<int>(lsb);
  if (value & 0x8000) {
    value -= 65536;
  }
  return value;
}

std::array<double, 6> convert(const uint8_t * d)
{
  // data[0..5] gyro x y z, data[6..11] accel x y z (lsb, msb)
  const double gx = signed16(d[0], d[1]) / GYR_SCALE;
  const double gy = signed16(d[2], d[3]) / GYR_SCALE;
  const double gz = signed16(d[4], d[5]) / GYR_SCALE;
  const double ax = signed16(d[6], d[7]) / ACC_SCALE;
  const double ay = signed16(d[8], d[9]) / ACC_SCALE;
  const double az = signed16(d[10], d[11]) / ACC_SCALE;
  return {ax, ay, az, gx, gy, gz};
}

std::array<double, 6> apply(const std::array<double, 6> & raw, const AccelCalib & c,
  const std::array<double, 3> & gb)
{
  std::array<double, 6> out{};
  for (int i = 0; i < 3; ++i) {
    const double a_g = (raw[i] - c.bias[i]) / c.scale[i];      // ax_g = (raw_ax - bias) / scale
    out[i] = a_g * GRAVITY;                                    // ax = ax_g * GRAVITY
    const double g_dps = raw[3 + i] - gb[i];                   // gx_dps = raw_gx - gyro_bias
    out[3 + i] = g_dps * DEG_TO_RAD;                           // math.radians(gx_dps)
  }
  return out;
}

std::array<double, 3> gyro_variance()
{
  std::array<double, 3> v{};
  for (int i = 0; i < 3; ++i) {
    const double r = GYRO_STD_DPS[i] * DEG_TO_RAD;             // math.radians(value) ** 2
    v[i] = r * r;
  }
  return v;
}

std::array<double, 3> accel_variance()
{
  std::array<double, 3> v{};
  for (int i = 0; i < 3; ++i) {
    const double r = ACCEL_STD_G[i] * GRAVITY;                 // (value * GRAVITY) ** 2
    v[i] = r * r;
  }
  return v;
}

namespace
{
// statistics.mean / stdev compute with exact fractions and round once; long double sums of <= a few thousand
// doubles of similar size give the same double after rounding in practice (gtest checks against Python).
double mean(const std::vector<double> & x)
{
  long double s = 0.0L;
  for (double v : x) {s += v;}
  return static_cast<double>(s / static_cast<long double>(x.size()));
}
double stdev(const std::vector<double> & x)
{
  if (x.size() < 2) {return 0.0;}
  long double s = 0.0L;
  for (double v : x) {s += v;}
  const long double m = s / static_cast<long double>(x.size());
  long double ss = 0.0L;
  for (double v : x) {
    const long double d = static_cast<long double>(v) - m;
    ss += d * d;
  }
  return static_cast<double>(std::sqrt(ss / static_cast<long double>(x.size() - 1)));
}

// minimal parser for {"bias_g": {"x": n, ...}, "scale": {...}}: finds "key" then the object's x / y / z numbers
double number_after(const std::string & t, size_t from, size_t to, const char * axis)
{
  const std::string k = std::string("\"") + axis + "\"";
  const size_t p = t.find(k, from);
  if (p == std::string::npos || p > to) {
    throw std::runtime_error(std::string("calibration: missing axis ") + axis);
  }
  size_t c = t.find(':', p + k.size());
  if (c == std::string::npos || c > to) {throw std::runtime_error("calibration: bad JSON");}
  const char * start = t.c_str() + c + 1;
  char * end = nullptr;
  const double v = std::strtod(start, &end);
  if (end == start) {throw std::runtime_error(std::string("calibration: axis ") + axis + " is not a number");}
  return v;
}
std::array<double, 3> object_xyz(const std::string & t, const char * key)
{
  const std::string k = std::string("\"") + key + "\"";
  const size_t p = t.find(k);
  if (p == std::string::npos) {throw std::runtime_error(std::string("calibration: missing ") + key);}
  const size_t open = t.find('{', p);
  const size_t close = t.find('}', open);
  if (open == std::string::npos || close == std::string::npos) {
    throw std::runtime_error(std::string("calibration: ") + key + " is not an object");
  }
  return {number_after(t, open, close, "x"), number_after(t, open, close, "y"), number_after(t, open, close, "z")};
}
}  // namespace

GyroCalib gyro_calibration(const std::vector<std::array<double, 3>> & samples, double limit)
{
  GyroCalib g;
  for (int a = 0; a < 3; ++a) {
    std::vector<double> x;
    x.reserve(samples.size());
    for (const auto & s : samples) {x.push_back(s[a]);}
    g.bias[a] = mean(x);
    g.stdev[a] = stdev(x);
  }
  g.still = std::max(g.stdev[0], std::max(g.stdev[1], g.stdev[2])) <= limit;   // Python: raise if max(std) > limit
  return g;
}

AccelCalib parse_accel_calibration(const std::string & text)
{
  AccelCalib c;
  c.bias = object_xyz(text, "bias_g");
  c.scale = object_xyz(text, "scale");
  for (double s : c.scale) {
    if (!(0.8 < s && s < 1.2)) {
      throw std::runtime_error("Accelerometer calibration contains invalid scale values.");
    }
  }
  return c;
}
}  // namespace f1tenth_imu_cpp
