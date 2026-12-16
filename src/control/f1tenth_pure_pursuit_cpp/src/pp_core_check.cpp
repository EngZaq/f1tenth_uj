// pp_core_check (17 Dec, P2): runs pp_core's Tracker over a tick table written by tools/real_car_tests/
// pp_cpp_compare.py (same inputs the Python Tracker gets) and writes every output, the P3 plan included, with 17
// significant digits. No ROS.
//   pp_core_check <path.csv> <params.txt (key=value lines)> <wheelbase> <inputs.csv> <out.csv>
// inputs columns: t,am_x,am_y,am_yaw,oa_x,oa_y,oa_yaw,o_x,o_y,o_yaw,v,pose_age,std_xy,std_yaw,amcl_age,mode,fresh
// (empty am_x = no pose; empty v / pose_age / std_xy / amcl_age = None). The pose = correction(am, oa) * o.
#include <cstdio>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "f1tenth_pure_pursuit_cpp/pp_core.hpp"

static std::vector<std::string> split(const std::string &l) {
  std::vector<std::string> v;
  std::string c;
  std::stringstream ss(l);
  while (std::getline(ss, c, ',')) {
    v.push_back(c);
  }
  if (!l.empty() && l.back() == ',') {
    v.push_back("");
  }
  return v;
}
static std::optional<double> opt(const std::string &s) {
  if (s.empty()) {
    return std::nullopt;
  }
  return std::stod(s);
}

int main(int argc, char **argv) {
  if (argc != 6) {
    std::fprintf(stderr, "usage: pp_core_check <path.csv> <params.txt> <wheelbase> <inputs.csv> <out.csv>\n");
    return 2;
  }
  pp::Params p;
  std::ifstream pf(argv[2]);
  std::string line;
  while (std::getline(pf, line)) {
    if (line.empty()) {
      continue;
    }
    const size_t e = line.find('=');
    if (e == std::string::npos || !pp::set_param(p, line.substr(0, e), line.substr(e + 1))) {
      std::fprintf(stderr, "bad parameter line: %s\n", line.c_str());
      return 2;
    }
  }
  pp::Tracker tr(pp::load_path(argv[1]), p, std::stod(argv[3]));
  std::ifstream in(argv[4]);
  std::ofstream out(argv[5]);
  std::getline(in, line);   // header
  out << "t,publish,reason,speed,steer,xte,heading_err,Ld,Ld_base,kappa_ahead,tx,ty,v_target,idx,active,amcl_age_eff,"
         "px,py\n";
  char b[64];
  auto g = [&](double v) {
    std::snprintf(b, sizeof b, "%.17g", v);
    return std::string(b);
  };
  while (std::getline(in, line)) {
    const auto c = split(line);
    if (c.size() < 17) {
      std::fprintf(stderr, "short row: %s\n", line.c_str());
      return 2;
    }
    const double t = std::stod(c[0]);
    std::optional<pp::Pose> pose;
    if (!c[1].empty()) {
      const pp::Pose am{std::stod(c[1]), std::stod(c[2]), std::stod(c[3])};
      const pp::Pose oa{std::stod(c[4]), std::stod(c[5]), std::stod(c[6])};
      const pp::Pose o{std::stod(c[7]), std::stod(c[8]), std::stod(c[9])};
      pose = pp::compose(pp::correction(am, oa), o);
    }
    const auto r = tr.step(pose, opt(c[10]), t, opt(c[11]), opt(c[12]), opt(c[13]), opt(c[14]), c[15], c[16] == "1");
    out << c[0] << "," << (r.publish ? 1 : 0) << "," << r.reason << "," << g(r.speed) << "," << g(r.steer);
    if (r.has_target) {
      out << "," << g(r.xte) << "," << g(r.heading_err) << "," << g(r.Ld) << "," << g(r.Ld_base) << ","
          << g(r.kappa_ahead) << "," << g(r.tx) << "," << g(r.ty) << "," << g(r.v_target) << "," << r.idx << ","
          << (r.active ? 1 : 0) << "," << (r.amcl_age_eff ? g(*r.amcl_age_eff) : "");
      std::vector<double> px, py;
      pp::plan_points(tr.path, r.idx, *pose, px, py);
      std::string sx, sy;
      for (size_t i = 0; i < px.size(); i++) {
        sx += (i ? ";" : "") + g(px[i]);
        sy += (i ? ";" : "") + g(py[i]);
      }
      out << "," << sx << "," << sy;
    } else {
      out << ",,,,,,,,,,,,,";
    }
    out << "\n";
  }
  return 0;
}
