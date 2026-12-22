// bmi160_node_cpp (14 Dec, item B): C++ port of f1tenth_imu/bmi160_node.py, node name bmi160 (set by the launch).
// Same parameters, registers, sleeps, calibration file, gyro bias calibration and covariances; /imu/data_raw
// sensor_msgs/Imu with SensorDataQoS, frame imu_link, stamped at publish (after the read) like Python.
// Differences (the item's requirements):
//   - I2C through i2c-dev ioctl(I2C_SMBUS): byte read / write and one I2C_SMBUS_I2C_BLOCK_DATA read of 12 bytes
//     from 0x0C (python smbus read_i2c_block_data does the same transfer);
//   - gyro calibration with motion (max std > gyro_motion_std_limit_dps) RETRIES after 1 s instead of exiting;
//   - sampling in a thread with clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME) every 1 / publish_rate_hz
//     (10 ms at 100 Hz): no executor jitter; a tick more than one period late re-anchors (no burst);
//   - a read error is logged (at most 1 / s) and that sample skipped, like Python; 10 s health line.
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "f1tenth_imu_cpp/bmi160_core.hpp"

using namespace f1tenth_imu_cpp;

namespace
{
void sleep_s(double s) {std::this_thread::sleep_for(std::chrono::duration<double>(s));}

int64_t mono_ns()
{
  timespec t{};
  clock_gettime(CLOCK_MONOTONIC, &t);
  return static_cast<int64_t>(t.tv_sec) * 1000000000LL + t.tv_nsec;
}

void sleep_until_ns(int64_t ns)
{
  timespec t{};
  t.tv_sec = ns / 1000000000LL;
  t.tv_nsec = ns % 1000000000LL;
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, nullptr) == EINTR) {}
}
}  // namespace

class Bmi160NodeCpp : public rclcpp::Node
{
public:
  Bmi160NodeCpp()
  : Node("bmi160_node")
  {
    std::string default_cal;
    try {
      default_cal = ament_index_cpp::get_package_share_directory("f1tenth_imu") +
        "/config/bmi160_accel_calibration.json";
    } catch (const std::exception &) {
      default_cal = "";
    }
    bus_ = declare_parameter<int>("i2c_bus", 7);
    address_ = declare_parameter<int>("i2c_address", 0x69);
    frame_id_ = declare_parameter<std::string>("frame_id", "imu_link");
    topic_ = declare_parameter<std::string>("topic_name", "/imu/data_raw");
    rate_ = declare_parameter<double>("publish_rate_hz", 100.0);
    warmup_ = declare_parameter<double>("warmup_seconds", 2.0);
    cal_samples_ = declare_parameter<int>("gyro_calibration_samples", 500);
    motion_limit_ = declare_parameter<double>("gyro_motion_std_limit_dps", 0.5);
    const std::string cal_file = declare_parameter<std::string>("calibration_file", default_cal);
    if (!(rate_ > 0.0) || cal_samples_ < 2) {
      throw std::runtime_error("publish_rate_hz must be > 0 and gyro_calibration_samples >= 2");
    }

    load_accel_calibration(cal_file);

    RCLCPP_INFO(get_logger(), "C++ bmi160_node_cpp (14 Dec). Opening I2C bus %d, address 0x%02X", bus_, address_);
    const std::string dev = "/dev/i2c-" + std::to_string(bus_);
    fd_ = ::open(dev.c_str(), O_RDWR | O_CLOEXEC);
    if (fd_ < 0) {throw std::runtime_error("cannot open " + dev + ": " + std::strerror(errno));}
    if (ioctl(fd_, I2C_SLAVE, address_) < 0) {
      throw std::runtime_error("I2C_SLAVE 0x" + hex(address_) + ": " + std::strerror(errno));
    }
    const int chip_id = read_byte(REG_CHIP_ID);
    RCLCPP_INFO(get_logger(), "CHIP_ID = 0x%02X", chip_id);
    if (chip_id != EXPECTED_CHIP_ID) {
      throw std::runtime_error("BMI160 not detected. Expected 0xD1, got 0x" + hex(chip_id));
    }
    configure_sensor();
    RCLCPP_INFO(get_logger(), "Warming IMU for %.1f seconds...", warmup_);
    sleep_s(warmup_);

    // gyro bias calibration; 14 Dec: motion -> retry (Python: RuntimeError, node dead)
    for (int attempt = 1; rclcpp::ok(); ++attempt) {
      RCLCPP_WARN(get_logger(), "KEEP THE SENSOR COMPLETELY STATIONARY.");
      RCLCPP_INFO(get_logger(), "Starting gyro bias calibration... (attempt %d)", attempt);
      GyroCalib g = calibrate_gyro();
      RCLCPP_INFO(get_logger(), "Gyro bias [deg/s]: X=%+.5f, Y=%+.5f, Z=%+.5f", g.bias[0], g.bias[1], g.bias[2]);
      RCLCPP_INFO(get_logger(), "Gyro std [deg/s]: X=%.5f, Y=%.5f, Z=%.5f", g.stdev[0], g.stdev[1], g.stdev[2]);
      if (g.still) {
        gyro_bias_ = g.bias;
        break;
      }
      RCLCPP_WARN(get_logger(), "Sensor moved during gyro calibration (max std > %.2f deg/s): RETRYING in 1 s "
        "(keep the car still; Python bmi160_node exits here)", motion_limit_);
      sleep_s(1.0);
    }
    if (!rclcpp::ok()) {throw std::runtime_error("shutdown during calibration");}

    gyro_var_ = gyro_variance();
    accel_var_ = accel_variance();
    pub_ = create_publisher<sensor_msgs::msg::Imu>(topic_, rclcpp::SensorDataQoS());
    RCLCPP_INFO(get_logger(), "BMI160 initialization complete.");
    RCLCPP_INFO(get_logger(), "Publishing: %s", topic_.c_str());
    RCLCPP_INFO(get_logger(), "Rate: %.1f Hz", rate_);
    RCLCPP_INFO(get_logger(), "Frame: %s", frame_id_.c_str());
    worker_ = std::thread([this] {loop();});
    health_ = create_wall_timer(std::chrono::seconds(10), [this] {health();});
  }

  ~Bmi160NodeCpp() override
  {
    stop_ = true;
    if (worker_.joinable()) {worker_.join();}
    if (fd_ >= 0) {::close(fd_);}
  }

private:
  static std::string hex(int v)
  {
    char b[8];
    std::snprintf(b, sizeof(b), "%02X", v & 0xFF);
    return b;
  }

  int smbus(char rw, uint8_t cmd, int size, i2c_smbus_data * data)
  {
    i2c_smbus_ioctl_data args{};
    args.read_write = rw;
    args.command = cmd;
    args.size = size;
    args.data = data;
    return ioctl(fd_, I2C_SMBUS, &args);
  }
  int read_byte(uint8_t reg)
  {
    i2c_smbus_data d{};
    if (smbus(I2C_SMBUS_READ, reg, I2C_SMBUS_BYTE_DATA, &d) < 0) {
      throw std::runtime_error("I2C read 0x" + hex(reg) + ": " + std::strerror(errno));
    }
    return d.byte;
  }
  void write_byte(uint8_t reg, uint8_t v)
  {
    i2c_smbus_data d{};
    d.byte = v;
    if (smbus(I2C_SMBUS_WRITE, reg, I2C_SMBUS_BYTE_DATA, &d) < 0) {
      throw std::runtime_error("I2C write 0x" + hex(reg) + ": " + std::strerror(errno));
    }
  }
  bool read_block12(uint8_t out[12])
  {
    i2c_smbus_data d{};
    d.block[0] = 12;
    if (smbus(I2C_SMBUS_READ, REG_GYR_DATA, I2C_SMBUS_I2C_BLOCK_DATA, &d) < 0) {
      last_errno_ = errno;
      return false;
    }
    std::memcpy(out, &d.block[1], 12);
    return true;
  }

  void load_accel_calibration(const std::string & file)
  {
    RCLCPP_INFO(get_logger(), "Loading calibration from: %s", file.c_str());
    std::ifstream in(file);
    if (!in) {throw std::runtime_error("cannot read calibration file " + file);}
    std::stringstream ss;
    ss << in.rdbuf();
    accel_ = parse_accel_calibration(ss.str());
    RCLCPP_INFO(get_logger(), "Accel bias [g]: X=%+.6f, Y=%+.6f, Z=%+.6f", accel_.bias[0], accel_.bias[1],
      accel_.bias[2]);
    RCLCPP_INFO(get_logger(), "Accel scale: X=%.6f, Y=%.6f, Z=%.6f", accel_.scale[0], accel_.scale[1],
      accel_.scale[2]);
  }

  void configure_sensor()
  {
    RCLCPP_INFO(get_logger(), "Resetting BMI160...");
    write_byte(REG_CMD, 0xB6);      // soft reset
    sleep_s(0.2);
    write_byte(REG_CMD, 0x11);      // accelerometer normal mode
    sleep_s(0.02);
    write_byte(REG_CMD, 0x15);      // gyroscope normal mode
    sleep_s(0.1);
    write_byte(REG_ACC_CONF, 0x28);   // 100 Hz
    write_byte(REG_ACC_RANGE, 0x05);  // +-4 g
    write_byte(REG_GYR_CONF, 0x28);   // 100 Hz
    write_byte(REG_GYR_RANGE, 0x01);  // +-1000 deg/s
    sleep_s(0.2);
    RCLCPP_INFO(get_logger(), "PMU_STATUS = 0x%02X", read_byte(REG_PMU_STATUS));
    RCLCPP_INFO(get_logger(), "BMI160 configured: Accel +-4g, Gyro +-1000 dps, 100 Hz");
  }

  GyroCalib calibrate_gyro()
  {
    std::vector<std::array<double, 3>> s;
    s.reserve(static_cast<size_t>(cal_samples_));
    const int64_t period = static_cast<int64_t>(1e9 / rate_);
    int64_t next = mono_ns();
    for (int i = 0; i < cal_samples_ && rclcpp::ok(); ++i) {
      next += period;
      uint8_t b[12];
      if (!read_block12(b)) {
        throw std::runtime_error(std::string("I2C read failed during calibration: ") + std::strerror(last_errno_));
      }
      const auto r = convert(b);
      s.push_back({r[3], r[4], r[5]});
      if (next > mono_ns()) {sleep_until_ns(next);}
    }
    return gyro_calibration(s, motion_limit_);
  }

  void loop()
  {
    const int64_t period = static_cast<int64_t>(1e9 / rate_);
    int64_t next = mono_ns() + period, last = 0;
    while (!stop_ && rclcpp::ok()) {
      sleep_until_ns(next);
      const int64_t now = mono_ns();
      if (now - next > period) {      // more than one period late: re-anchor, no burst
        late_.fetch_add(1);
        next = now;
      }
      next += period;
      if (last) {
        const int64_t gap = now - last;
        int64_t m = max_gap_ns_.load();
        while (gap > m && !max_gap_ns_.compare_exchange_weak(m, gap)) {}
      }
      last = now;
      try {
        tick();
      } catch (const std::exception & e) {
        errors_.fetch_add(1);
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "tick failed: %s", e.what());
      }
    }
  }

  void tick()
  {
    uint8_t b[12];
    if (!read_block12(b)) {
      errors_.fetch_add(1);
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "I2C read failed: %s", std::strerror(last_errno_));
      return;
    }
    const auto v = apply(convert(b), accel_, gyro_bias_);
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = now();
    msg.header.frame_id = frame_id_;
    msg.orientation_covariance[0] = -1.0;
    msg.angular_velocity.x = v[3];
    msg.angular_velocity.y = v[4];
    msg.angular_velocity.z = v[5];
    msg.angular_velocity_covariance = {gyro_var_[0], 0.0, 0.0, 0.0, gyro_var_[1], 0.0, 0.0, 0.0, gyro_var_[2]};
    msg.linear_acceleration.x = v[0];
    msg.linear_acceleration.y = v[1];
    msg.linear_acceleration.z = v[2];
    msg.linear_acceleration_covariance = {accel_var_[0], 0.0, 0.0, 0.0, accel_var_[1], 0.0, 0.0, 0.0,
      accel_var_[2]};
    pub_->publish(msg);
    published_.fetch_add(1);
  }

  void health()
  {
    const uint64_t p = published_.load();
    const double hz = (p - last_published_) / 10.0;
    last_published_ = p;
    RCLCPP_INFO(get_logger(), "health (10 s): %.1f Hz published, read errors %lu, late re-anchors %lu, max tick "
      "gap %.1f ms", hz, static_cast<unsigned long>(errors_.load()), static_cast<unsigned long>(late_.load()),
      max_gap_ns_.exchange(0) / 1e6);
  }

  int bus_, address_, cal_samples_;
  std::string frame_id_, topic_;
  double rate_, warmup_, motion_limit_;
  int fd_ = -1;
  int last_errno_ = 0;
  AccelCalib accel_;
  std::array<double, 3> gyro_bias_{}, gyro_var_{}, accel_var_{};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr health_;
  std::thread worker_;
  std::atomic<bool> stop_{false};
  std::atomic<uint64_t> published_{0}, errors_{0}, late_{0};
  std::atomic<int64_t> max_gap_ns_{0};
  uint64_t last_published_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    auto node = std::make_shared<Bmi160NodeCpp>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("bmi160"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
