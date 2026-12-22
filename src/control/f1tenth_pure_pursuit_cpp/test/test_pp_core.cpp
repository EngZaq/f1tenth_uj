// test_pp_core (17 Dec, P): pp_core against the Python Tracker of pure_pursuit_driver.py on the vectors written by
// tools/real_car_tests/pp_cpp_compare.py --write-vectors test/vectors (synthetic oval, 600 ticks with pose dropouts,
// mode changes, stale AMCL, a relocalisation jump; 4 parameter sets incl. the speed profile, steer_delay_s,
// lookahead_curv_k, lookahead_min_from_xte). publish / reason / idx / active / the P3 plan: identical; the numbers
// within 1e-12 (Python's math.hypot is CPython's own correctly rounded algorithm, C++ uses libm hypot: the
// steering's target distance can differ by 1 ulp; everything else is bit-identical, counted below).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "f1tenth_pure_pursuit_cpp/pp_core.hpp"

namespace {
std::string dir() {
  const char *d = std::getenv("PP_VECTORS");
  return d ? d : "test/vectors";
}
std::vector<std::string> split(const std::string &l, char sep = ',') {
  std::vector<std::string> v;
  std::string c;
  std::stringstream ss(l);
  while (std::getline(ss, c, sep)) {
    v.push_back(c);
  }
  if (!l.empty() && l.back() == sep) {
    v.push_back("");
  }
  return v;
}
std::optional<double> opt(const std::string &s) {
  if (s.empty()) {
    return std::nullopt;
  }
  return std::stod(s);
}
}  // namespace

TEST(PpCore, VectorsBitIdentical) {
  std::ifstream wf(dir() + "/wheelbase.txt");
  ASSERT_TRUE(wf.good()) << "no vectors in " << dir();
  double wb;
  wf >> wb;
  const pp::Path path = pp::load_path(dir() + "/path.csv");
  long ticks = 0, plan_pts = 0, not_bitwise = 0;
  for (int n = 0; n < 4; n++) {
    pp::Params p;
    std::ifstream pf(dir() + "/params_" + std::to_string(n) + ".txt");
    std::string line;
    while (std::getline(pf, line)) {
      const size_t e = line.find('=');
      ASSERT_TRUE(pp::set_param(p, line.substr(0, e), line.substr(e + 1))) << line;
    }
    pp::Tracker tr(path, p, wb);
    std::ifstream in(dir() + "/inputs.csv"), ex(dir() + "/expected_" + std::to_string(n) + ".csv");
    std::string li, le;
    std::getline(in, li);
    std::getline(ex, le);
    while (std::getline(in, li)) {
      ASSERT_TRUE((bool)std::getline(ex, le));
      const auto c = split(li), e = split(le);
      std::optional<pp::Pose> pose;
      if (!c[1].empty()) {
        pose = pp::compose(pp::correction({std::stod(c[1]), std::stod(c[2]), std::stod(c[3])},
                                          {std::stod(c[4]), std::stod(c[5]), std::stod(c[6])}),
                           {std::stod(c[7]), std::stod(c[8]), std::stod(c[9])});
      }
      const auto r = tr.step(pose, opt(c[10]), std::stod(c[0]), opt(c[11]), opt(c[12]), opt(c[13]), opt(c[14]), c[15],
                             c[16] == "1");
      const std::string at = "set " + std::to_string(n) + " t " + c[0];
      ASSERT_EQ(r.publish ? 1 : 0, std::stoi(e[1])) << at;
      ASSERT_EQ(r.reason, e[2]) << at;
      EXPECT_NEAR(r.speed, std::stod(e[3]), 1e-12) << at;
      EXPECT_NEAR(r.steer, std::stod(e[4]), 1e-12) << at;
      not_bitwise += (r.speed != std::stod(e[3])) + (r.steer != std::stod(e[4]));
      ASSERT_EQ(r.has_target, !e[5].empty()) << at;
      if (r.has_target) {
        const double got[] = {r.xte, r.heading_err, r.Ld, r.Ld_base, r.kappa_ahead, r.tx, r.ty, r.v_target};
        for (int k = 0; k < 8; k++) {
          EXPECT_NEAR(got[k], std::stod(e[5 + k]), 1e-12) << at << " column " << 5 + k;
          not_bitwise += got[k] != std::stod(e[5 + k]);
        }
        ASSERT_EQ(r.idx, std::stoi(e[13])) << at;
        EXPECT_EQ(r.active ? 1 : 0, std::stoi(e[14])) << at;
        EXPECT_EQ((bool)r.amcl_age_eff, !e[15].empty()) << at;
        if (r.amcl_age_eff) {
          EXPECT_NEAR(*r.amcl_age_eff, std::stod(e[15]), 1e-12) << at;
        }
        if (e.size() < 18 || e[16].empty()) {   // the plan is stored on every 20th tick
          ++ticks;
          continue;
        }
        std::vector<double> px, py;
        pp::plan_points(tr.path, r.idx, *pose, px, py);
        const auto ex_px = split(e[16], ';'), ex_py = split(e[17], ';');
        ASSERT_EQ(px.size(), ex_px.size()) << at;
        for (size_t i = 0; i < px.size(); i++) {
          EXPECT_EQ(px[i], std::stod(ex_px[i])) << at << " plan " << i;
          EXPECT_EQ(py[i], std::stod(ex_py[i])) << at << " plan " << i;
        }
        plan_pts += px.size();
      }
      ++ticks;
    }
  }
  EXPECT_EQ(ticks, 2400);
  EXPECT_GT(plan_pts, 6000);
  std::printf("pp_core vs Python: %ld ticks, %ld plan points identical, %ld of %ld numbers not bit-identical (<= 1e-12)\n",
              ticks, plan_pts, not_bitwise, ticks * 10);
  EXPECT_LT(not_bitwise, 50);
}

TEST(PpCore, ValidateTextsAsPython) {
  pp::Params p;
  EXPECT_EQ(pp::validate(p), "");
  p.speed_mps = 3.1;
  EXPECT_EQ(pp::validate(p), "speed_mps 3.1 outside (0, 3]");
  p.speed_mps = 3.0;
  EXPECT_EQ(pp::validate(p), "");
  p.speed_mps = 2.1;
  EXPECT_EQ(pp::validate(p), "");
  p = pp::Params();
  p.publish_hz = 60.0;
  EXPECT_EQ(pp::validate(p), "publish_hz 60.0 outside (10, 50]");
  p = pp::Params();
  p.lookahead_gain_s = 0.0;   // 0 allowed for base / gain
  EXPECT_EQ(pp::validate(p), "");
  p.lookahead_min_m = 2.0;
  EXPECT_EQ(pp::validate(p), "lookahead_min_m 2.00 > lookahead_max_m 1.60");
  p = pp::Params();
  p.steer_delay_s = 0.7;
  EXPECT_EQ(pp::validate(p), "steer_delay_s 0.7 outside [0, 0.6]");
  EXPECT_THROW(pp::Tracker(pp::load_path(dir() + "/path.csv"), p, 0.26), std::invalid_argument);
}

TEST(PpCore, WrapComposeLogEvents) {
  EXPECT_DOUBLE_EQ(pp::wrap(M_PI + 0.1), -M_PI + 0.1);
  EXPECT_DOUBLE_EQ(pp::wrap(-M_PI - 0.1), M_PI - 0.1);
  const pp::Pose a{1.0, 2.0, 0.3}, b{-0.5, 0.25, -1.0};
  const pp::Pose c = pp::compose(pp::compose(a, b), pp::inverse(b));
  EXPECT_NEAR(c.x, a.x, 1e-12);
  EXPECT_NEAR(c.y, a.y, 1e-12);
  EXPECT_NEAR(c.th, a.th, 1e-12);
  pp::Tracker tr(pp::load_path(dir() + "/path.csv"), pp::Params(), 0.26);
  auto l1 = tr.log_events("POSE_STALE", 1.0);
  ASSERT_EQ(l1.size(), 1u);
  EXPECT_EQ(l1[0], "STOP PUBLISHING: POSE_STALE");
  EXPECT_TRUE(tr.log_events("POSE_STALE", 1.1).empty());
  auto l2 = tr.log_events("", 1.2);
  ASSERT_EQ(l2.size(), 1u);
  EXPECT_EQ(l2[0], "cleared: POSE_STALE");
}
