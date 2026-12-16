// A5: the cases and numbers of ekf_shadow_inputs.py self_test(), on the C++ core.
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "f1tenth_ekf_inputs/core.hpp"
#include "f1tenth_ekf_inputs/mini_json.hpp"

using namespace f1tenth_ekf_inputs;
using V3 = std::array<double, 3>;

TEST(EkfInputs, VescAndBrake)
{
  EXPECT_LT(std::fabs(vesc_vx(4207.0, 8414.0) - 0.5), 1e-12);
  EXPECT_TRUE(brake_active("{\"phase\":\"STOP_BRAKE\",\"out\":\"brake\"}"));
  EXPECT_FALSE(brake_active("{\"phase\":\"DRIVE\"}"));
  EXPECT_FALSE(brake_active("garbage"));
  EXPECT_FALSE(brake_active("{\"phase\":\"RELEASED\"}"));
  // extra Python json.loads semantics: non-object -> False, trailing data -> False, last duplicate key wins
  EXPECT_FALSE(brake_active("[\"STOP_BRAKE\"]"));
  EXPECT_FALSE(brake_active("{\"phase\":\"STOP_BRAKE\"} x"));
  EXPECT_TRUE(brake_active("{\"phase\":\"DRIVE\",\"phase\":\"STOP_BRAKE\"}"));
  EXPECT_FALSE(brake_active("{\"phase\":1}"));
  EXPECT_TRUE(brake_active(" {\"a\": [1, 2.5e3, null, true, NaN], \"phase\": \"STOP_\\u0042RAKE\"}\n"));
  EXPECT_FALSE(brake_active(""));
  EXPECT_TRUE(vesc_deweighted(1500.0, false));
  EXPECT_TRUE(vesc_deweighted(-1999.0, false));
  EXPECT_TRUE(vesc_deweighted(4200.0, true));
  EXPECT_FALSE(vesc_deweighted(0.0, false));
  EXPECT_FALSE(vesc_deweighted(2000.0, false));
  EXPECT_FALSE(vesc_deweighted(4200.0, false));
  EXPECT_EQ(vesc_vx_variance(1000.0, false, true), R_VESC_VX * DEWEIGHT);
  EXPECT_EQ(vesc_vx_variance(1000.0, false, false), R_VESC_VX);
  EXPECT_EQ(yaw_rate(-0.1 + 0.003, 0.003), 0.1);
}

TEST(EkfInputs, StillCalibTiltedImu)
{
  // Tilted, upside-down IMU with x backward: still specific force (1.8, -0.55, -10.02) (T4 tile bag).
  StillCalib c;
  for (int i = 0; i < 200; ++i) {
    c.add({{1e-4 * (i % 3), 0.0, 0.003 + 1e-4 * (i % 2)}}, {{1.8, -0.55, -10.02}});
  }
  Calib cal;
  ASSERT_TRUE(c.result(cal));
  EXPECT_FALSE(cal.moving);
  EXPECT_LT(std::fabs(cal.bias_gz - 0.00305), 1e-6);
  const V3 g{{1.8, -0.55, -10.02}};
  EXPECT_LT(std::fabs(forward_accel(g, cal)), 1e-9);                                 // gravity removed
  V3 a;
  for (int i = 0; i < 3; ++i) {a[i] = g[i] + 0.5 * cal.g_norm / G0 * cal.forward[i];}
  EXPECT_LT(std::fabs(forward_accel(a, cal) - 0.5), 1e-9);                           // 0.5 m/s^2 forward
  for (int i = 0; i < 3; ++i) {a[i] = g[i] + 0.3 * g[i] / cal.g_norm;}
  EXPECT_LT(std::fabs(forward_accel(a, cal)), 1e-9);                                 // vertical bump: no leak
  EXPECT_GT(cal.tilt_deg, 9.0);
  EXPECT_LT(cal.tilt_deg, 11.0);
}

TEST(EkfInputs, YawOnTiltedMount)
{
  StillCalib c2;
  for (int i = 0; i < 200; ++i) {
    c2.add({{0.001, -0.002, 0.003 + 1e-4 * (i % 2)}}, {{1.54, -0.50, -10.05}});
  }
  Calib cal2;
  ASSERT_TRUE(c2.result(cal2));
  const double w = 0.5;
  V3 gyro;
  for (int i = 0; i < 3; ++i) {gyro[i] = w * cal2.up[i] + cal2.bias[i];}
  EXPECT_LT(std::fabs(yaw_rate_vec(gyro, cal2) - w), 1e-9);
  EXPECT_LT(std::fabs(yaw_rate_vec(gyro, cal2, true) / w - 0.9871), 2e-3);
  EXPECT_LT(std::fabs(yaw_rate_vec(cal2.bias, cal2)), 1e-12);                       // still: zero
  V3 gy = cal2.bias;
  gy[1] += 0.3;                                                                       // pure pitch-axis rate
  EXPECT_LT(std::fabs(yaw_rate_vec(gy, cal2)), 0.3 * 0.05);
  StillCalib m;
  for (int i = 0; i < 200; ++i) {
    m.add({{0.0, 0.0, 0.05 * ((i % 2) ? -1.0 : 1.0)}}, {{1.8, -0.55, -10.02}});      // 2.9 deg/s: moving
  }
  Calib mc;
  ASSERT_TRUE(m.result(mc));
  EXPECT_TRUE(mc.moving);
  StillCalib few;
  for (int i = 0; i < 19; ++i) {few.add({{0, 0, 0}}, {{0, 0, -9.8}});}
  EXPECT_FALSE(few.result(mc));                                                       // < 20 samples: None
}

TEST(EkfInputs, Rf2oFreshness)
{
  Rf2oFreshness fr;
  double age = 0;
  EXPECT_FALSE(fr.check(0.0, age));
  for (int i = 0; i < 20; ++i) {                                                      // 20 Hz, 50 ms latency
    fr.add(1.0 + 0.05 * i, 1.0 + 0.05 * i - 0.05);
  }
  ASSERT_TRUE(fr.check(1.0 + 0.05 * 19 + 0.1, age));
  EXPECT_LT(age, RF2O_STALE_S);
  EXPECT_EQ(fr.stale_events(), 0);
  ASSERT_TRUE(fr.check(1.0 + 0.05 * 19 + 0.5, age));
  EXPECT_GT(age, RF2O_STALE_S);
  EXPECT_EQ(fr.stale_events(), 1);
  fr.check(1.0 + 0.05 * 19 + 0.9, age);                                               // same gap: counted once
  fr.add(2.5, 2.45);
  const Rf2oReport r = fr.report(2.5);
  EXPECT_EQ(fr.stale_events(), 1);
  EXPECT_LT(std::fabs(r.max_gap_s - 0.55), 1e-9);
  EXPECT_LT(std::fabs(r.lat_med_ms - 50), 1e-6);
  EXPECT_GT(r.hz, 13.0);
  EXPECT_LT(r.hz, 15.0);
  bool ok = true;
  const std::string line = rf2o_report_line(r, ok);
  EXPECT_FALSE(ok);                                                                   // 14 Hz, gap 0.55 s: FAIL
  EXPECT_NE(line.find("RF2O freshness (10 s): 14.0 Hz, max gap 0.55 s, latency median / max 50 / 50 ms"),
    std::string::npos) << line;
}

TEST(EkfInputs, Messages)
{
  Stamp s;
  s.sec = 12;
  s.nanosec = 345;
  const OdomOut src = rf2o_msg(s, 0.7, 0.1);
  EXPECT_EQ(src.twist_cov[0], R_RF_VX);
  EXPECT_EQ(src.twist_cov[35], R_RF_WZ);
  EXPECT_EQ(src.pose_cov[0], BIG);
  EXPECT_EQ(src.pose_cov[35], BIG);
  EXPECT_EQ(src.twist_cov[7], BIG);
  EXPECT_EQ(src.twist_cov[1], 0.0);
  EXPECT_TRUE(src.stamp == s);                                                        // default: source stamp
  Stamp arr;
  arr.sec = 13;
  arr.nanosec = 70000000;
  const OdomOut a = rf2o_msg(s, 0.7, 0.1, &arr);
  EXPECT_TRUE(a.stamp == arr);
  EXPECT_EQ(a.vx, src.vx);
  EXPECT_EQ(a.twist_cov, src.twist_cov);
  const OdomOut v = vesc_msg(s, 1000.0, false, 8414.0, true);
  EXPECT_EQ(v.vx, 1000.0 / 8414.0);
  EXPECT_EQ(v.twist_cov[0], R_VESC_VX * DEWEIGHT);
  EXPECT_EQ(v.twist_cov[7], R_VY);
  EXPECT_EQ(v.twist_cov[14], BIG);
  EXPECT_EQ(vesc_msg(s, 1000.0, false, 8414.0, false).twist_cov[0], R_VESC_VX);
}

TEST(EkfInputs, CoreCallbacksAndCalibFile)
{
  std::vector<std::string> logs;
  std::vector<std::pair<Out, OdomOut>> odo;
  std::vector<ImuOut> imu;
  int calibrated = 0;
  Sinks k;
  k.odom = [&](Out o, const OdomOut & m) {odo.emplace_back(o, m);};
  k.imu = [&](const ImuOut & m) {imu.push_back(m);};
  k.log = [&](Level, const std::string & t) {logs.push_back(t);};
  k.calibrated = [&](const Calib &) {calibrated++;};
  InputsCore core(8414.0, false, false, k, 0);
  Stamp s;
  // motion during the first 200 samples -> retry with the Python log line, nothing published
  for (int i = 0; i < 200; ++i) {
    core.on_imu(s, {{0.0, 0.0, 0.05 * ((i % 2) ? -1.0 : 1.0)}}, {{1.8, -0.55, -10.02}});
  }
  EXPECT_FALSE(core.calibrated());
  ASSERT_FALSE(logs.empty());
  EXPECT_NE(logs.back().find("IMU still calibration: MOTION (gyro std 2.86 deg/s). Keep the car still; retrying."),
    std::string::npos) << logs.back();
  for (int i = 0; i < 200; ++i) {
    core.on_imu(s, {{0.0, 0.0, 0.003}}, {{1.8, -0.55, -10.02}});
  }
  EXPECT_TRUE(core.calibrated());
  EXPECT_EQ(calibrated, 1);
  EXPECT_TRUE(imu.empty());                                                           // the 200th is not published
  core.on_imu(s, {{0.0, 0.0, 0.003}}, {{1.8, -0.55, -10.02}});
  ASSERT_EQ(imu.size(), 1u);
  EXPECT_LT(std::fabs(imu[0].wz), 1e-12);
  // brake phase from the status JSON; 5 s timer: status older than 1 s -> braking off
  core.on_status("{\"phase\":\"STOP_BRAKE\"}", 1000000000);
  core.on_core(s, 4200.0);
  ASSERT_EQ(odo.size(), 2u);
  EXPECT_EQ(odo[0].first, Out::Vesc);
  EXPECT_EQ(odo[0].second.twist_cov[0], R_VESC_VX);
  EXPECT_EQ(odo[1].first, Out::VescDw);
  EXPECT_EQ(odo[1].second.twist_cov[0], R_VESC_VX * DEWEIGHT);
  core.check_status(2000000000);                                                      // age exactly 1 s: kept
  EXPECT_TRUE(core.braking());
  core.check_status(2000000001);
  EXPECT_FALSE(core.braking());
  // calibration file round trip (exact numbers)
  const std::string js = calib_to_json(core.calib(), "L1", 1797163306.25);
  Calib back;
  std::string id;
  double t = 0;
  ASSERT_TRUE(calib_from_json(js, back, id, t));
  EXPECT_EQ(id, "L1");
  EXPECT_EQ(t, 1797163306.25);
  EXPECT_EQ(back.bias, core.calib().bias);
  EXPECT_EQ(back.up, core.calib().up);
  EXPECT_EQ(back.forward, core.calib().forward);
  EXPECT_EQ(back.g_norm, core.calib().g_norm);
  EXPECT_FALSE(calib_from_json("{\"bias\": [1, 2]}", back, id, t));
  // a reused calibration publishes at once
  std::vector<ImuOut> imu2;
  Sinks k2 = k;
  k2.imu = [&](const ImuOut & m) {imu2.push_back(m);};
  InputsCore core2(8414.0, false, false, k2, 0);
  core2.set_calib(back);
  core2.on_imu(s, {{0.0, 0.0, 0.003}}, {{1.8, -0.55, -10.02}});
  ASSERT_EQ(imu2.size(), 1u);
  EXPECT_EQ(imu2[0].wz, imu[0].wz);
  EXPECT_EQ(imu2[0].ax, imu[0].ax);
}

TEST(EkfInputs, Rf2oCallbacks)
{
  std::vector<std::string> logs;
  std::vector<std::pair<Out, OdomOut>> odo;
  Sinks k;
  k.odom = [&](Out o, const OdomOut & m) {odo.emplace_back(o, m);};
  k.imu = [&](const ImuOut &) {};
  k.log = [&](Level, const std::string & t) {logs.push_back(t);};
  InputsCore core(8414.0, false, false, k, 0);
  core.check_rf2o(4900000000);
  EXPECT_TRUE(logs.empty());
  core.check_rf2o(5100000000);
  ASSERT_EQ(logs.size(), 1u);
  EXPECT_EQ(logs[0], "RF2O MISSING: no /odom_rf2o yet: C1 has no fallback speed.");
  core.check_rf2o(5200000000);                                                        // throttled 5 s
  EXPECT_EQ(logs.size(), 1u);
  Stamp s;
  s.sec = 6;
  core.on_rf2o(s, 0.5, 0.2, 6050000000, Stamp());
  ASSERT_EQ(odo.size(), 1u);
  EXPECT_EQ(odo[0].first, Out::Rf2o);
  EXPECT_EQ(odo[0].second.vx, 0.5);
  EXPECT_EQ(odo[0].second.wz, 0.2);
  core.check_rf2o(6300000000);
  ASSERT_EQ(logs.size(), 2u);
  EXPECT_NE(logs[1].find("RF2O STALE: no /odom_rf2o for 0.25 s (> 0.2 s = EKF sensor_timeout)"), std::string::npos);
}

TEST(MiniJson, PythonAcceptance)
{
  mini_json::Value v;
  EXPECT_TRUE(mini_json::parse(" {\"a\": -0.5e-3} ", v));
  EXPECT_EQ(v.get("a")->num, -0.5e-3);
  EXPECT_FALSE(mini_json::parse("{\"a\": 01}", v));
  EXPECT_FALSE(mini_json::parse("{\"a\": \"x\ty\"}", v));                            // raw control char
  EXPECT_FALSE(mini_json::parse("{'a': 1}", v));
  EXPECT_FALSE(mini_json::parse("{\"a\": 1,}", v));
  EXPECT_TRUE(mini_json::parse("{\"a\": \"\\u00e9\\ud83d\\ude00\"}", v));
  EXPECT_EQ(v.get("a")->str, "\xc3\xa9\xf0\x9f\x98\x80");
}
