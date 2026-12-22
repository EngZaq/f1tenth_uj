#!/usr/bin/env python3
"""gen_vectors.py (14 Dec, item B5): test vectors for test_bmi160_core from the REAL f1tenth_imu/bmi160_node.py:
BMI160Node.__init__ (calibration file, configure, gyro calibration, covariances) and timer_callback run against a
fake smbus (no hardware; time.sleep skipped), outputs in exact hex floats. Needs ROS sourced (rclpy, f1tenth_imu
installed); run in an isolated domain:  python3 gen_vectors.py > vectors.txt"""
import random
import statistics
import struct
import sys
import time
import types
from pathlib import Path

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[2] / 'imu_driver'))


class FakeBus:
    """read_byte_data(CHIP_ID) = 0xD1, PMU 0x14; read_i2c_block_data from a queue of 12-byte blocks"""
    def __init__(self, bus):
        self.blocks, self.writes = [], []

    def read_byte_data(self, addr, reg):
        return {0x00: 0xD1, 0x03: 0x14}.get(reg, 0)

    def write_byte_data(self, addr, reg, val):
        self.writes.append((reg, val))

    def read_i2c_block_data(self, addr, reg, n):
        assert reg == 0x0C and n == 12
        return list(self.blocks.pop(0))

    def close(self):
        pass


sys.modules['smbus'] = types.SimpleNamespace(SMBus=FakeBus)
import rclpy  # noqa: E402
from f1tenth_imu import bmi160_node as bn  # noqa: E402


def block(gx, gy, gz, ax, ay, az):
    return struct.pack('<6h', gx, gy, gz, ax, ay, az)


def hx(v):
    return ' '.join(float(x).hex() for x in v)


def main():
    rnd = random.Random(20261214)
    still = [block(*(rnd.randint(-3, 3) + o for o in (2, -22, -1)), 100, -300, 8000) for _ in range(500)]
    moving = [block(rnd.randint(-400, 400), 5, 5, 0, 0, 8192) for _ in range(500)]
    real_sleep = time.sleep
    bn.time.sleep = lambda s: None
    rclpy.init()
    orig_cfg = bn.BMI160Node.configure_sensor

    def cfg(self):
        orig_cfg(self)
        self.bus.blocks.extend(still)      # the calibration reads after configure
    bn.BMI160Node.configure_sensor = cfg
    node = bn.BMI160Node()
    out = ['accel_bias %s' % hx(node.accel_bias), 'accel_scale %s' % hx(node.accel_scale),
           'gyro_var %s' % hx(node.gyro_variance), 'accel_var %s' % hx(node.accel_variance)]
    writes = ' '.join('%02x:%02x' % w for w in node.bus.writes)
    out.append('writes %s' % writes)
    # still calibration: the node's own bias; std the node computed (statistics.stdev of the same samples)
    g = [[struct.unpack('<6h', b)[i] / node.GYR_SCALE for b in still] for i in range(3)]
    out.append('cal_still %s' % ' '.join(b.hex() for b in still))
    out.append('cal_still_bias %s' % hx(node.gyro_bias))
    out.append('cal_still_std %s' % hx([statistics.stdev(x) for x in g]))
    # moving: Python raises RuntimeError
    node.bus.blocks.extend(moving)
    try:
        node.calibrate_gyro()
        raise AssertionError('moving calibration accepted')
    except RuntimeError:
        pass
    gm = [[struct.unpack('<6h', b)[i] / node.GYR_SCALE for b in moving] for i in range(3)]
    out.append('cal_moving %s' % ' '.join(b.hex() for b in moving))
    out.append('cal_moving_bias %s' % hx([statistics.mean(x) for x in gm]))
    out.append('cal_moving_std %s' % hx([statistics.stdev(x) for x in gm]))
    # samples through timer_callback (the published message)
    pub = []
    node.publisher = types.SimpleNamespace(publish=pub.append)
    samples = [block(0, 0, 0, 0, 0, 0), block(-32768, 32767, -1, -32768, 32767, -1), block(1, -1, 2, 8192, -8192, 0)]
    samples += [bytes(rnd.randrange(256) for _ in range(12)) for _ in range(300)]
    for b in samples:
        node.bus.blocks.append(b)
        node.timer_callback()
        m = pub[-1]
        v = [m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z,
             m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]
        assert list(m.angular_velocity_covariance) == [node.gyro_variance[0], 0, 0, 0, node.gyro_variance[1], 0, 0,
                                                       0, node.gyro_variance[2]]
        assert m.orientation_covariance[0] == -1.0 and m.header.frame_id == 'imu_link'
        out.append('sample %s %s' % (b.hex(), hx(v)))
    node.destroy_node()
    rclpy.shutdown()
    bn.time.sleep = real_sleep
    print('\n'.join(out))


if __name__ == '__main__':
    main()
