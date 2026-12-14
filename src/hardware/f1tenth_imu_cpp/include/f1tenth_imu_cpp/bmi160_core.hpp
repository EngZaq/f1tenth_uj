// f1tenth_imu_cpp (14 Dec, item B): ROS-free core of f1tenth_imu/bmi160_node.py (same registers, scales,
// calibration and covariances). Every formula follows the Python line it names; double arithmetic, no FMA
// (-ffp-contract=off), so the published numbers are bit-identical (test/vectors.txt from gen_vectors.py).
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace f1tenth_imu_cpp
{
// registers / values (bmi160_node.py class constants and configure_sensor)
constexpr uint8_t REG_CHIP_ID = 0x00;
constexpr uint8_t REG_PMU_STATUS = 0x03;
constexpr uint8_t REG_GYR_DATA = 0x0C;
constexpr uint8_t REG_ACC_CONF = 0x40;
constexpr uint8_t REG_ACC_RANGE = 0x41;
constexpr uint8_t REG_GYR_CONF = 0x42;
constexpr uint8_t REG_GYR_RANGE = 0x43;
constexpr uint8_t REG_CMD = 0x7E;
constexpr uint8_t EXPECTED_CHIP_ID = 0xD1;
constexpr double ACC_SCALE = 8192.0;     // +-4 g
constexpr double GYR_SCALE = 32.8;       // +-1000 deg/s
constexpr double GRAVITY = 9.80665;
// CPython math.radians: x * (Py_MATH_PI / 180.0)
constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;
// bench noise (bmi160_node.py gyro_std_dps / accel_std_g)
constexpr std::array<double, 3> GYRO_STD_DPS = {0.050392, 0.043957, 0.042130};
constexpr std::array<double, 3> ACCEL_STD_G = {0.001040, 0.001108, 0.001323};

struct AccelCalib
{
  std::array<double, 3> bias{}, scale{};
};

// signed16(lsb, msb)
int signed16(uint8_t lsb, uint8_t msb);
// read_sensor(): 12 bytes from REG_GYR_DATA -> (ax, ay, az [g], gx, gy, gz [deg/s]) raw scaled
std::array<double, 6> convert(const uint8_t * data12);
// timer_callback(): -> (ax, ay, az [m/s^2], gx, gy, gz [rad/s])
std::array<double, 6> apply(const std::array<double, 6> & raw, const AccelCalib & c,
  const std::array<double, 3> & gyro_bias);
// gyro_variance / accel_variance (diagonals)
std::array<double, 3> gyro_variance();
std::array<double, 3> accel_variance();

// calibrate_gyro(): statistics.mean / statistics.stdev of each axis (exact sums, one rounding like Python)
struct GyroCalib
{
  std::array<double, 3> bias{}, stdev{};
  bool still = false;       // max(std) <= limit (Python raises RuntimeError otherwise; C++ retries)
};
GyroCalib gyro_calibration(const std::vector<std::array<double, 3>> & samples, double motion_limit_dps);

// load_accel_calibration(): {"bias_g": {x, y, z}, "scale": {x, y, z}}; throws std::runtime_error like Python
// (missing key, scale outside (0.8, 1.2))
AccelCalib parse_accel_calibration(const std::string & json_text);
}  // namespace f1tenth_imu_cpp
