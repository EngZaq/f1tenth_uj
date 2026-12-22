// test_bmi160_core (14 Dec, item B5): the C++ core vs the real bmi160_node.py (vectors.txt from gen_vectors.py,
// exact hex floats): accel calibration file, covariances, configure writes, still / moving gyro calibration and
// 303 published samples, all bit-identical.
#include <gtest/gtest.h>

#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "f1tenth_imu_cpp/bmi160_core.hpp"

using namespace f1tenth_imu_cpp;

namespace
{
std::vector<std::pair<std::string, std::vector<std::string>>> lines()
{
  const char * p = std::getenv("IMU_VECTORS");
  std::ifstream in(p ? p : "vectors.txt");
  std::vector<std::pair<std::string, std::vector<std::string>>> out;
  std::string l;
  while (std::getline(in, l)) {
    std::istringstream ls(l);
    std::string k, t;
    ls >> k;
    std::vector<std::string> toks;
    while (ls >> t) {toks.push_back(t);}
    out.emplace_back(k, toks);
  }
  return out;
}
std::map<std::string, std::vector<std::string>> keyed()
{
  std::map<std::string, std::vector<std::string>> m;
  for (auto & kv : lines()) {if (kv.first != "sample") {m[kv.first] = kv.second;}}
  return m;
}
std::vector<double> nums(const std::vector<std::string> & t, size_t from = 0)
{
  std::vector<double> v;
  for (size_t i = from; i < t.size(); ++i) {v.push_back(std::strtod(t[i].c_str(), nullptr));}
  return v;
}
std::vector<uint8_t> bytes(const std::string & hex)
{
  std::vector<uint8_t> b;
  for (size_t i = 0; i + 1 < hex.size(); i += 2) {b.push_back(static_cast<uint8_t>(std::stoi(hex.substr(i, 2), nullptr, 16)));}
  return b;
}
std::vector<std::array<double, 3>> gyro_samples(const std::vector<std::string> & blocks)
{
  std::vector<std::array<double, 3>> s;
  for (auto & h : blocks) {
    auto b = bytes(h);
    auto r = convert(b.data());
    s.push_back({r[3], r[4], r[5]});
  }
  return s;
}
}  // namespace

TEST(Bmi160Core, CalibrationFileAndCovariances)
{
  auto k = keyed();
  ASSERT_FALSE(k.empty()) << "vectors.txt missing (IMU_VECTORS)";
  const char * p = std::getenv("IMU_VECTORS");
  std::string dir = p ? std::string(p) : std::string("vectors.txt");
  dir = dir.substr(0, dir.rfind('/'));
  std::ifstream in(dir + "/../../imu_driver/config/bmi160_accel_calibration.json");
  ASSERT_TRUE(in.good());
  std::stringstream ss;
  ss << in.rdbuf();
  const AccelCalib c = parse_accel_calibration(ss.str());
  const auto b = nums(k["accel_bias"]), s = nums(k["accel_scale"]);
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(c.bias[i], b[i]);
    EXPECT_EQ(c.scale[i], s[i]);
  }
  const auto gv = nums(k["gyro_var"]), av = nums(k["accel_var"]);
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(gyro_variance()[i], gv[i]);
    EXPECT_EQ(accel_variance()[i], av[i]);
  }
  // configure_sensor writes in order: CMD soft reset / acc normal / gyr normal, ACC_CONF, ACC_RANGE, GYR_CONF, GYR_RANGE
  EXPECT_EQ(k["writes"], (std::vector<std::string>{"7e:b6", "7e:11", "7e:15", "40:28", "41:05", "42:28", "43:01"}));
}

TEST(Bmi160Core, BadCalibrationRefused)
{
  EXPECT_THROW(parse_accel_calibration("{\"bias_g\": {\"x\": 0, \"y\": 0, \"z\": 0}, \"scale\": {\"x\": 1.3, "
    "\"y\": 1, \"z\": 1}}"), std::runtime_error);
  EXPECT_THROW(parse_accel_calibration("{\"scale\": {\"x\": 1, \"y\": 1, \"z\": 1}}"), std::runtime_error);
  EXPECT_THROW(parse_accel_calibration("{\"bias_g\": {\"x\": 0, \"y\": 0}, \"scale\": {\"x\": 1, \"y\": 1, "
    "\"z\": 1}}"), std::runtime_error);
}

TEST(Bmi160Core, GyroCalibrationStillAndMoving)
{
  auto k = keyed();
  const GyroCalib st = gyro_calibration(gyro_samples(k["cal_still"]), 0.5);
  const auto sb = nums(k["cal_still_bias"]), ss = nums(k["cal_still_std"]);
  EXPECT_TRUE(st.still);
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(st.bias[i], sb[i]) << "axis " << i;
    EXPECT_EQ(st.stdev[i], ss[i]) << "axis " << i;
  }
  const GyroCalib mv = gyro_calibration(gyro_samples(k["cal_moving"]), 0.5);
  const auto mb = nums(k["cal_moving_bias"]), ms = nums(k["cal_moving_std"]);
  EXPECT_FALSE(mv.still);       // Python: RuntimeError; C++ node: retry
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(mv.bias[i], mb[i]) << "axis " << i;
    EXPECT_EQ(mv.stdev[i], ms[i]) << "axis " << i;
  }
}

TEST(Bmi160Core, PublishedSamplesBitIdentical)
{
  auto k = keyed();
  AccelCalib c;
  const auto b = nums(k["accel_bias"]), s = nums(k["accel_scale"]), gb = nums(k["cal_still_bias"]);
  for (int i = 0; i < 3; ++i) {
    c.bias[i] = b[i];
    c.scale[i] = s[i];
  }
  const std::array<double, 3> bias = {gb[0], gb[1], gb[2]};
  int n = 0, bad = 0;
  for (auto & kv : lines()) {
    if (kv.first != "sample") {continue;}
    auto raw = bytes(kv.second[0]);
    const auto want = nums(kv.second, 1);
    const auto got = apply(convert(raw.data()), c, bias);
    for (int i = 0; i < 6; ++i) {
      if (got[i] != want[i]) {
        ++bad;
        ADD_FAILURE() << "sample " << n << " field " << i << ": " << got[i] << " vs " << want[i];
      }
    }
    ++n;
  }
  EXPECT_EQ(n, 303);
  EXPECT_EQ(bad, 0);
  EXPECT_EQ(signed16(0x00, 0x80), -32768);
  EXPECT_EQ(signed16(0xFF, 0x7F), 32767);
  EXPECT_EQ(signed16(0xFF, 0xFF), -1);
}
