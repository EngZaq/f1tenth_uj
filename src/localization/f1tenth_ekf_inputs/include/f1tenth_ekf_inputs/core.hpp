// ROS-free core of the EKF input node: a line-by-line port of tools/real_car_tests/ekf_shadow_inputs.py
// (git ce495e7). Every constant names the Python line it comes from. Used by ekf_inputs_node (ROS), ekf_inputs_cli
// (offline proof against the Python functions) and the gtest.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace f1tenth_ekf_inputs
{

// ---------------------------------------------------------------- constants (ekf_shadow_inputs.py)
constexpr double SENSORLESS_ERPM = 2000.0;   // py line 49: SENSORLESS_ERPM = 2000.0
constexpr double DEWEIGHT = 100.0;           // py line 50: DEWEIGHT = 100.0
constexpr const char * BRAKE_PHASE = "STOP_BRAKE";   // py line 51: BRAKE_PHASES = ('STOP_BRAKE',)
constexpr double G0 = 9.80665;               // py line 52: G0 = 9.80665
constexpr double IMU_FORWARD[3] = {-1.0, 0.0, 0.0};  // py line 53: IMU_FORWARD = (-1.0, 0.0, 0.0)
// py line 57: R_VESC_VX, R_VY, R_IMU_WZ, R_RF_VX, R_RF_WZ, R_AX = 5.0e-3, 4.0e-4, 1.2e-3, 1.0e-2, 1.2e-2, 0.32
constexpr double R_VESC_VX = 5.0e-3;
constexpr double R_VY = 4.0e-4;
constexpr double R_IMU_WZ = 1.2e-3;
constexpr double R_RF_VX = 1.0e-2;
constexpr double R_RF_WZ = 1.2e-2;
constexpr double R_AX = 0.32;
// py line 58: YAW_MODE = 'tilt' (the only mode ported; 'gz' is used only when a calibration has no 'up')
constexpr double BIG = 1.0e6;                // py line 59: BIG = 1.0e6
// py line 60: GYRO_STILL_STD = math.radians(0.5)
const double GYRO_STILL_STD = 0.5 * (M_PI / 180.0);   // math.radians: x * (pi / 180)
constexpr double RF2O_STALE_S = 0.2;         // py line 61: RF2O_STALE_S = 0.2
constexpr size_t CALIB_SAMPLES = 200;        // py StillCalib.SAMPLES = 200
constexpr double CALIB_SECONDS = 2.0;        // py StillCalib.SECONDS = 2.0
constexpr size_t CALIB_MIN = 20;             // py StillCalib.result: len(self.g) < 20 -> None
constexpr double STATUS_TIMER_S = 5.0;       // py Inputs: self.create_timer(5.0, self.check_status)
constexpr int64_t STATUS_MAX_AGE_NS = 1000000000;   // py check_status: (now - status_at).nanoseconds > 1e9
constexpr double RF2O_CHECK_S = 0.1;         // py Inputs: self.create_timer(0.1, self.check_rf2o)
constexpr double RF2O_REPORT_S = 10.0;       // py Inputs: self.create_timer(10.0, self.report_rf2o)
constexpr int64_t RF2O_MISSING_AFTER_NS = 5000000000;  // py check_rf2o: (now - t_start).nanoseconds > 5e9
constexpr double RF2O_MISSING_THROTTLE_S = 5.0;        // py check_rf2o: throttle_duration_sec=5.0
constexpr double RF2O_REPORT_MIN_HZ = 15.0;  // py report_rf2o: ok = r['hz'] >= 15.0 and max_gap <= RF2O_STALE_S

// ---------------------------------------------------------------- pure logic
double vesc_vx(double erpm, double gain);                       // py vesc_vx
bool brake_active(const std::string & status_text);             // py brake_active
bool vesc_deweighted(double erpm, bool braking);                // py vesc_deweighted
double vesc_vx_variance(double erpm, bool braking, bool deweight);   // py vesc_vx_variance
double yaw_rate(double gz, double bias);                        // py yaw_rate

struct Calib
{
  bool moving = false;
  double gyro_std = 0.0;
  double bias_gz = 0.0;
  std::array<double, 3> bias{{0.0, 0.0, 0.0}};
  std::array<double, 3> up{{0.0, 0.0, 0.0}};
  std::array<double, 3> gravity{{0.0, 0.0, 0.0}};
  double g_norm = 0.0;
  std::array<double, 3> forward{{0.0, 0.0, 0.0}};
  double tilt_deg = 0.0;
  bool has_up = true;     // a calibration without 'up' -> the 'gz' yaw (py yaw_rate_vec)
};

double yaw_rate_vec(const std::array<double, 3> & gyro, const Calib & cal, bool mode_gz = false);  // py yaw_rate_vec
double forward_accel(const std::array<double, 3> & accel, const Calib & cal);                      // py forward_accel

class StillCalib   // py StillCalib
{
public:
  void add(const std::array<double, 3> & gyro, const std::array<double, 3> & accel);
  size_t size() const {return g_.size();}
  // false = too few samples (py None); else true and out filled (out.moving may be true).
  bool result(Calib & out) const;

private:
  std::vector<std::array<double, 3>> g_, a_;
};

// py statistics.mean / statistics.pstdev on one column (compensated sums: Python sums exactly).
double mean_col(const std::vector<std::array<double, 3>> & v, int col);
double pstdev_col(const std::vector<std::array<double, 3>> & v, int col);

struct Rf2oReport
{
  double hz = 0.0;
  long n = 0;
  double max_gap_s = 0.0;
  bool has_lat = false;
  double lat_med_ms = 0.0;
  double lat_max_ms = 0.0;
  long stale_events = 0;
};

class Rf2oFreshness   // py Rf2oFreshness (times in seconds)
{
public:
  void add(double t_recv, double t_stamp);
  // false = before the first message (py None); else true and age set.
  bool check(double now, double & age);
  Rf2oReport report(double now);
  long stale_events() const {return stale_events_;}
  double max_gap() const {return max_gap_;}

private:
  bool has_last_ = false;
  double last_ = 0.0;
  long n_ = 0;
  std::vector<double> lat_;
  double max_gap_ = 0.0;
  long stale_events_ = 0;
  bool stale_ = false;
  bool has_t0_ = false;
  double t0_ = 0.0;
};

std::string rf2o_report_line(const Rf2oReport & r, bool & ok);   // py report_rf2o text (without 'OK   ' / 'FAIL ')

// ---------------------------------------------------------------- output messages (plain structs)
struct Stamp
{
  int32_t sec = 0;
  uint32_t nanosec = 0;
  bool operator==(const Stamp & o) const {return sec == o.sec && nanosec == o.nanosec;}
};

// nav_msgs/Odometry as the Python builds it: frame 'odom', child 'base_link'; only these fields are non-default.
struct OdomOut
{
  Stamp stamp;
  double vx = 0.0;
  double wz = 0.0;
  std::array<double, 36> pose_cov{};
  std::array<double, 36> twist_cov{};
};

// sensor_msgs/Imu as the Python builds it: frame 'base_link'.
struct ImuOut
{
  Stamp stamp;
  double wz = 0.0;
  double ax = 0.0;
  std::array<double, 9> orientation_cov{};
  std::array<double, 9> angular_velocity_cov{};
  std::array<double, 9> linear_acceleration_cov{};
};

OdomOut vesc_msg(Stamp stamp, double erpm, bool braking, double gain, bool deweight);   // py vesc_msg
ImuOut imu_msg(Stamp stamp, const std::array<double, 3> & gyro, const std::array<double, 3> & accel,
  const Calib & cal);                                                                    // py imu_msg
OdomOut rf2o_msg(Stamp src_stamp, double vx, double wz, const Stamp * arrival = nullptr);   // py rf2o_msg (deg. off)

// ---------------------------------------------------------------- the node's callbacks (py class Inputs)
enum class Level { Info, Warn, Error };
enum class Out { Vesc, VescDw, Imu, Rf2o };

struct Sinks
{
  std::function<void(Out, const OdomOut &)> odom;
  std::function<void(const ImuOut &)> imu;
  std::function<void(Level, const std::string &)> log;
  std::function<void(const Calib &)> calibrated;    // a fresh still calibration succeeded (node: write the file)
};

class InputsCore
{
public:
  InputsCore(double gain, bool no_rf2o, bool rf2o_arrival, Sinks sinks, int64_t t_start_ns);

  void on_status(const std::string & text, int64_t now_ns);   // py on_status
  void check_status(int64_t now_ns);                          // py check_status (5 s timer)
  void on_core(Stamp stamp, double erpm);                     // py on_core
  void on_imu(Stamp stamp, const std::array<double, 3> & gyro, const std::array<double, 3> & accel);  // py on_imu
  void on_rf2o(Stamp src_stamp, double vx, double wz, int64_t now_ns, Stamp arrival);           // py on_rf2o
  void check_rf2o(int64_t now_ns);                            // py check_rf2o (0.1 s timer)
  void report_rf2o(int64_t now_ns);                           // py report_rf2o (10 s timer)

  bool calibrated() const {return has_cal_;}
  const Calib & calib() const {return cal_;}
  void set_calib(const Calib & c) {cal_ = c; has_cal_ = true;}   // reuse after a respawn (A3)
  bool braking() const {return braking_;}

private:
  double gain_;
  bool no_rf2o_;
  bool rf2o_arrival_;
  Sinks sinks_;
  int64_t t_start_ns_;
  StillCalib calib_;
  Calib cal_;
  bool has_cal_ = false;
  bool braking_ = false;
  bool has_status_ = false;
  int64_t status_at_ns_ = 0;
  Rf2oFreshness fresh_;
  double missing_logged_at_ = -1e300;
};

// ---------------------------------------------------------------- calibration file (A3)
std::string calib_to_json(const Calib & c, const std::string & launch_id, double unix_time);
// false if the text is not a complete calibration; launch_id / unix_time filled when present.
bool calib_from_json(const std::string & text, Calib & c, std::string & launch_id, double & unix_time);

}  // namespace f1tenth_ekf_inputs
