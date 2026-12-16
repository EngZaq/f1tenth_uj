// test_guard_core (14 Dec, item D): f1tenth_guard_sweep vs the numpy lines of swept_path_guard (vectors.txt from
// gen_vectors.py, exact hex floats: bit-identical required), plus the parallel-ray rule and argument checks.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "f1tenth_guard_cpp/guard_core.h"

namespace
{
struct Case
{
  std::string name;
  int n_traj = 0, n_rays = 0;
  std::map<std::string, std::vector<double>> v;
  std::vector<int> hit;
};

std::vector<Case> load()
{
  const char * p = std::getenv("GUARD_VECTORS");
  std::ifstream in(p ? p : "vectors.txt");
  std::vector<Case> cases;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream ls(line);
    std::string key;
    ls >> key;
    if (key == "case") {
      cases.emplace_back();
      ls >> cases.back().name;
    } else if (key == "n") {
      ls >> cases.back().n_traj >> cases.back().n_rays;
    } else if (key == "hit") {
      int h;
      while (ls >> h) {cases.back().hit.push_back(h);}
    } else if (!key.empty()) {
      std::string tok;
      auto & vec = cases.back().v[key];
      while (ls >> tok) {vec.push_back(std::strtod(tok.c_str(), nullptr));}
    }
  }
  return cases;
}

bool same(double a, double b)
{
  if (std::isnan(a) || std::isnan(b)) {return std::isnan(a) && std::isnan(b);}
  return a == b;   // exact (+0 == -0: the sign of a zero farthest never reaches the report)
}
}  // namespace

TEST(GuardCore, AbiVersion) {EXPECT_EQ(f1tenth_guard_abi_version(), 1);}

TEST(GuardCore, VectorsBitIdentical)
{
  auto cases = load();
  ASSERT_EQ(cases.size(), 8u) << "vectors.txt missing or incomplete (GUARD_VECTORS)";   // 17 Dec: + 3 polyline plans
  for (const auto & c : cases) {
    const auto & b = c.v.at("box");
    std::vector<double> far(c.n_rays, -1.0);
    std::vector<unsigned char> hit(c.n_rays, 7);
    ASSERT_EQ(f1tenth_guard_sweep(c.v.at("ox").data(), c.v.at("oy").data(), c.v.at("co").data(),
      c.v.at("si").data(), c.n_traj, c.v.at("ca").data(), c.v.at("sa").data(), c.v.at("ranges").data(),
      c.n_rays, b[0], b[1], b[2], b[3], b[4], b[5], far.data(), hit.data()), 0);
    int mism = 0, hits = 0, relevant = 0;
    for (int j = 0; j < c.n_rays; ++j) {
      if (!same(far[j], c.v.at("farthest")[j]) || hit[j] != c.hit[j]) {
        ++mism;
        ADD_FAILURE() << c.name << " ray " << j << ": farthest " << far[j] << " vs " << c.v.at("farthest")[j] <<
          ", hit " << int(hit[j]) << " vs " << c.hit[j];
      }
      hits += hit[j];
      relevant += far[j] > 0;
    }
    EXPECT_EQ(mism, 0) << c.name;
    EXPECT_GT(relevant, 10) << c.name;   // the vectors exercise the path
    EXPECT_GT(hits, 0) << c.name;
  }
}

TEST(GuardCore, ParallelRayRule)
{
  // one pose at the origin heading +x; ray straight up (dx = 0 exactly): parallel in x
  const double inf = std::numeric_limits<double>::infinity();
  double ox_in[1] = {0.1}, ox_out[1] = {0.5}, oy[1] = {0.0}, co[1] = {1.0}, si[1] = {0.0};
  double ca[1] = {0.0}, sa[1] = {1.0}, r[1] = {0.05};
  double far = -1;
  unsigned char hit = 9;
  // inside the x slab [0, 0.3]: y slab [-0.2, 0.2] -> entry 0, exit 0.2; possible needs exit >= 0.18
  ASSERT_EQ(f1tenth_guard_sweep(ox_in, oy, co, si, 1, ca, sa, r, 1, 0.0, 0.3, -0.2, 0.2, 0.18, 1.2, &far, &hit), 0);
  EXPECT_DOUBLE_EQ(far, 0.2);
  EXPECT_EQ(hit, 1);
  // outside the x slab: never intersects
  ASSERT_EQ(f1tenth_guard_sweep(ox_out, oy, co, si, 1, ca, sa, r, 1, 0.0, 0.3, -0.2, 0.2, 0.18, 1.2, &far, &hit), 0);
  EXPECT_EQ(far, 0.0);
  EXPECT_EQ(hit, 0);
  // no echo (+inf) and NaN never hit
  double rinf[1] = {inf}, rnan[1] = {std::nan("")};
  f1tenth_guard_sweep(ox_in, oy, co, si, 1, ca, sa, rinf, 1, 0.0, 0.3, -0.2, 0.2, 0.18, 1.2, &far, &hit);
  EXPECT_EQ(hit, 0);
  f1tenth_guard_sweep(ox_in, oy, co, si, 1, ca, sa, rnan, 1, 0.0, 0.3, -0.2, 0.2, 0.18, 1.2, &far, &hit);
  EXPECT_EQ(hit, 0);
}

TEST(GuardCore, BadArguments)
{
  double a[1] = {0}, far = 5;
  unsigned char hit = 5;
  EXPECT_EQ(f1tenth_guard_sweep(nullptr, a, a, a, 1, a, a, a, 1, 0, 1, 0, 1, 0, 1, &far, &hit), -1);
  EXPECT_EQ(f1tenth_guard_sweep(a, a, a, a, 0, a, a, a, 1, 0, 1, 0, 1, 0, 1, &far, &hit), -1);
  EXPECT_EQ(f1tenth_guard_sweep(a, a, a, a, 1, a, a, a, 0, 0, 1, 0, 1, 0, 1, &far, &hit), -1);
  EXPECT_EQ(far, 5);
  EXPECT_EQ(hit, 5);
}
