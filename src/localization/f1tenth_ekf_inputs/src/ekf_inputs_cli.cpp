// ekf_inputs_cli: offline proof (A8) of the C++ core against ekf_shadow_inputs.py. No ROS.
//   ekf_inputs_cli --gain 8414.0 [--arrival] < events.csv > outputs.csv
// events (receive order, one per line):
//   core,<recv_ns>,<sec>,<nsec>,<erpm>
//   imu,<recv_ns>,<sec>,<nsec>,<gx>,<gy>,<gz>,<ax>,<ay>,<az>
//   rf2o,<recv_ns>,<sec>,<nsec>,<vx>,<wz>
//   status,<recv_ns>,<status text as hex bytes>
//   check_status,<recv_ns>          (the node's 5 s timer)
// outputs:
//   <topic>,<sec>,<nsec>,<vx>,<wz>,<36 pose cov>,<36 twist cov>                    (vesc, vesc_dw, rf2o)
//   imu,<sec>,<nsec>,<wz>,<ax>,<9 orientation cov>,<9 angular velocity cov>,<9 accel cov>
// every number %.17g (reads back exactly). Log lines go to stderr.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "f1tenth_ekf_inputs/core.hpp"

namespace fei = f1tenth_ekf_inputs;

static std::vector<std::string> split(const std::string & s)
{
  std::vector<std::string> out;
  std::string cur;
  std::stringstream ss(s);
  while (std::getline(ss, cur, ',')) {
    out.push_back(cur);
  }
  return out;
}

static std::string unhex(const std::string & h)
{
  std::string out;
  for (size_t i = 0; i + 1 < h.size(); i += 2) {
    out += static_cast<char>(std::strtol(h.substr(i, 2).c_str(), nullptr, 16));
  }
  return out;
}

static void num(double x)
{
  std::printf(",%.17g", x);
}

int main(int argc, char ** argv)
{
  double gain = 0.0;
  bool arrival = false;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--gain") && i + 1 < argc) {
      gain = std::atof(argv[++i]);
    } else if (!std::strcmp(argv[i], "--arrival")) {
      arrival = true;
    }
  }
  if (!(gain > 0.0)) {
    std::fprintf(stderr, "usage: ekf_inputs_cli --gain <speed_to_erpm_gain> [--arrival] < events.csv\n");
    return 2;
  }
  fei::Sinks sinks;
  sinks.odom = [](fei::Out k, const fei::OdomOut & o) {
      const char * t = k == fei::Out::Vesc ? "vesc" : k == fei::Out::VescDw ? "vesc_dw" : "rf2o";
      std::printf("%s,%d,%u", t, o.stamp.sec, o.stamp.nanosec);
      num(o.vx);
      num(o.wz);
      for (double c : o.pose_cov) {num(c);}
      for (double c : o.twist_cov) {num(c);}
      std::printf("\n");
    };
  sinks.imu = [](const fei::ImuOut & o) {
      std::printf("imu,%d,%u", o.stamp.sec, o.stamp.nanosec);
      num(o.wz);
      num(o.ax);
      for (double c : o.orientation_cov) {num(c);}
      for (double c : o.angular_velocity_cov) {num(c);}
      for (double c : o.linear_acceleration_cov) {num(c);}
      std::printf("\n");
    };
  sinks.log = [](fei::Level, const std::string & t) {std::fprintf(stderr, "%s\n", t.c_str());};
  sinks.calibrated = [](const fei::Calib & c) {
      std::fprintf(stderr, "calib %s", fei::calib_to_json(c, "cli", 0.0).c_str());
    };
  std::unique_ptr<fei::InputsCore> core;
  std::string line;
  long n = 0;
  while (std::getline(std::cin, line)) {
    if (line.empty() || line[0] == '#') {continue;}
    const auto f = split(line);
    const int64_t recv = std::strtoll(f.at(1).c_str(), nullptr, 10);
    if (!core) {
      core = std::make_unique<fei::InputsCore>(gain, false, arrival, sinks, recv);
    }
    const std::string & k = f[0];
    fei::Stamp st;
    if (k == "core" || k == "imu" || k == "rf2o") {
      st.sec = static_cast<int32_t>(std::strtol(f.at(2).c_str(), nullptr, 10));
      st.nanosec = static_cast<uint32_t>(std::strtoul(f.at(3).c_str(), nullptr, 10));
    }
    if (k == "core") {
      core->on_core(st, std::strtod(f.at(4).c_str(), nullptr));
    } else if (k == "imu") {
      core->on_imu(st, {{std::strtod(f.at(4).c_str(), nullptr), std::strtod(f.at(5).c_str(), nullptr),
          std::strtod(f.at(6).c_str(), nullptr)}},
        {{std::strtod(f.at(7).c_str(), nullptr), std::strtod(f.at(8).c_str(), nullptr),
          std::strtod(f.at(9).c_str(), nullptr)}});
    } else if (k == "rf2o") {
      fei::Stamp arr;
      arr.sec = static_cast<int32_t>(recv / 1000000000);
      arr.nanosec = static_cast<uint32_t>(recv % 1000000000);
      core->on_rf2o(st, std::strtod(f.at(4).c_str(), nullptr), std::strtod(f.at(5).c_str(), nullptr), recv, arr);
    } else if (k == "status") {
      core->on_status(f.size() > 2 ? unhex(f[2]) : std::string(), recv);
    } else if (k == "check_status") {
      core->check_status(recv);
    } else {
      std::fprintf(stderr, "unknown event '%s'\n", k.c_str());
      return 2;
    }
    ++n;
  }
  std::fprintf(stderr, "%ld events\n", n);
  return 0;
}
