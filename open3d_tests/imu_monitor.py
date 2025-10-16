#!/usr/bin/env python3
import csv
import math
import os
from collections import deque
from dataclasses import dataclass

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

# Optional plotting (you can run without matplotlib installed)
try:
    import matplotlib.pyplot as plt
    PLOTTING_AVAILABLE = True
except Exception:
    PLOTTING_AVAILABLE = False


@dataclass
class Limits:
    # Absolute magnitude limits (tuned for typical ground robots)
    accel_abs_max_mps2: float = 35.0    # ~3.6 g (incl. gravity component)
    gyro_abs_max_dps: float   = 500.0   # deg/s
    # Rate-of-change (jerk/gyro slew) limits (per second)
    jerk_max_mps3: float      = 300.0   # 300 m/s^3
    gyro_slew_max_dps2: float = 3_000.0 # 3000 deg/s^2


class ImuSpikeCleaner(Node):
    """
    Subscribe to /livox/imu and:
     - Detect "spikes" that exceed realistic robot IMU values.
     - Print to console and write to CSV.
     - (Optional) show a rolling plot for quick visual inspection.
    """

    def __init__(self):
        super().__init__('imu_spike_cleaner')

        # Parameters (can be overridden in a YAML/launch)
        self.declare_parameter('imu_topic', '/livox/imu')
        self.declare_parameter('buffer_seconds', 10.0)
        self.declare_parameter('limits.accel_abs_max_mps2', 35.0)
        self.declare_parameter('limits.gyro_abs_max_dps', 500.0)
        self.declare_parameter('limits.jerk_max_mps3', 300.0)
        self.declare_parameter('limits.gyro_slew_max_dps2', 3000.0)
        self.declare_parameter('plot.enable', False)
        self.declare_parameter('plot.window_seconds', 10.0)
        self.declare_parameter('report.csv_path', os.path.expanduser('~/imu_spike_reports.csv'))

        imu_topic = self.get_parameter('imu_topic').get_parameter_value().string_value
        self.csv_path = self.get_parameter('report.csv_path').get_parameter_value().string_value

        self.limits = Limits(
            accel_abs_max_mps2 = float(self.get_parameter('limits.accel_abs_max_mps2').value),
            gyro_abs_max_dps   = float(self.get_parameter('limits.gyro_abs_max_dps').value),
            jerk_max_mps3      = float(self.get_parameter('limits.jerk_max_mps3').value),
            gyro_slew_max_dps2 = float(self.get_parameter('limits.gyro_slew_max_dps2').value),
        )

        # Rolling buffers for plotting / context
        buf_secs = float(self.get_parameter('buffer_seconds').value)
        self.window_secs = float(self.get_parameter('plot.window_seconds').value)
        self.enable_plot = bool(self.get_parameter('plot.enable').value and PLOTTING_AVAILABLE)

        self.times = deque(maxlen=10_000)
        self.ax = deque(maxlen=10_000)
        self.ay = deque(maxlen=10_000)
        self.az = deque(maxlen=10_000)
        self.gx = deque(maxlen=10_000)
        self.gy = deque(maxlen=10_000)
        self.gz = deque(maxlen=10_000)

        self.prev_t = None
        self.prev_acc = None
        self.prev_gyro = None

        # Prepare CSV
        self._init_csv()

        # Subscriber
        qos = rclpy.qos.QoSProfile(depth=200)
        self.sub = self.create_subscription(Imu, imu_topic, self.imu_cb, qos)

        self.get_logger().info(
            f'Listening on {imu_topic}\n'
            f'Limits: accel|g <= {self.limits.accel_abs_max_mps2:.1f} m/s^2 | '
            f'gyro <= {self.limits.gyro_abs_max_dps:.0f} deg/s | '
            f'jerk <= {self.limits.jerk_max_mps3:.0f} m/s^3 | '
            f'gyro slew <= {self.limits.gyro_slew_max_dps2:.0f} deg/s^2\n'
            f'CSV: {self.csv_path}'
        )

        if self.enable_plot:
            self._init_plot()
            self.timer = self.create_timer(0.05, self._update_plot)  # 20 Hz

    # ---------------- CSV ----------------

    def _init_csv(self):
        header = ['stamp', 'type', 'axis', 'value', 'limit', 'units', 'note']
        write_header = not os.path.exists(self.csv_path) or os.path.getsize(self.csv_path) == 0
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        self.csv_file = open(self.csv_path, 'a', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        if write_header:
            self.csv_writer.writerow(header)

    def _log_spike(self, t, kind, axis, value, limit, units, note=''):
        self.csv_writer.writerow([f'{t:.6f}', kind, axis, f'{value:.3f}', f'{limit:.3f}', units, note])
        self.csv_file.flush()
        self.get_logger().warn(
            f"[{kind}] {axis}: {value:.3f} {units} > limit {limit:.3f} at t={t:.3f} ({note})"
        )

    # ---------------- Plot ----------------

    def _init_plot(self):
        self.fig, (self.ax1, self.ax2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        self.fig.canvas.manager.set_window_title('IMU Monitor (Accel/Gyro)')
        self.ax1.set_ylabel('acc (m/s²)')
        self.ax2.set_ylabel('gyro (deg/s)')
        self.ax2.set_xlabel('time (s)')

        # Lines
        self.l_ax, = self.ax1.plot([], [], label='ax')
        self.l_ay, = self.ax1.plot([], [], label='ay')
        self.l_az, = self.ax1.plot([], [], label='az')
        self.ax1.legend(loc='upper right')

        self.l_gx, = self.ax2.plot([], [], label='gx')
        self.l_gy, = self.ax2.plot([], [], label='gy')
        self.l_gz, = self.ax2.plot([], [], label='gz')
        self.ax2.legend(loc='upper right')

        # Limit lines
        for a in (self.ax1,):
            a.axhline(+self.limits.accel_abs_max_mps2, linestyle='--')
            a.axhline(-self.limits.accel_abs_max_mps2, linestyle='--')
        for a in (self.ax2,):
            a.axhline(+self.limits.gyro_abs_max_dps, linestyle='--')
            a.axhline(-self.limits.gyro_abs_max_dps, linestyle='--')

        plt.tight_layout()
        plt.ion()
        plt.show(block=False)

    def _update_plot(self):
        if not self.times:
            return
        t = np.array(self.times)
        t0 = max(t[-1] - self.window_secs, t[0])

        mask = t >= t0
        t = t[mask]
        ax = np.array(self.ax)[mask]
        ay = np.array(self.ay)[mask]
        az = np.array(self.az)[mask]
        gx = np.array(self.gx)[mask]
        gy = np.array(self.gy)[mask]
        gz = np.array(self.gz)[mask]

        self.l_ax.set_data(t, ax)
        self.l_ay.set_data(t, ay)
        self.l_az.set_data(t, az)
        self.ax1.relim(); self.ax1.autoscale_view()

        self.l_gx.set_data(t, gx)
        self.l_gy.set_data(t, gy)
        self.l_gz.set_data(t, gz)
        self.ax2.relim(); self.ax2.autoscale_view()

        self.ax2.set_xlim(t0, t[-1])
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()

    # ---------------- IMU processing ----------------

    @staticmethod
    def _sec_from_stamp(stamp) -> float:
        # builtin_interfaces/msg/Time
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def imu_cb(self, msg: Imu):
        t = self._sec_from_stamp(msg.header.stamp)

        ax, ay, az = msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z
        gx_r, gy_r, gz_r = msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z
        # Convert gyro to deg/s for human-friendly thresholds
        gx = math.degrees(gx_r); gy = math.degrees(gy_r); gz = math.degrees(gz_r)

        # Save buffers for plotting
        self.times.append(t); self.ax.append(ax); self.ay.append(ay); self.az.append(az)
        self.gx.append(gx);   self.gy.append(gy); self.gz.append(gz)

        # ----- Absolute magnitude checks -----
        a_mag = math.sqrt(ax*ax + ay*ay + az*az)
        g_mag = math.sqrt(gx*gx + gy*gy + gz*gz)

        if a_mag > self.limits.accel_abs_max_mps2:
            self._log_spike(t, 'ACCEL_ABS', '||a||', a_mag, self.limits.accel_abs_max_mps2, 'm/s^2',
                            'acc magnitude exceeds realistic limit (includes gravity)')
        if g_mag > self.limits.gyro_abs_max_dps:
            self._log_spike(t, 'GYRO_ABS', '||ω||', g_mag, self.limits.gyro_abs_max_dps, 'deg/s',
                            'gyro magnitude exceeds realistic limit')

        # ----- Derivative (jerk / slew) checks -----
        if self.prev_t is not None:
            dt = max(1e-6, t - self.prev_t)

            # linear accel jerk
            jx = (ax - self.prev_acc[0]) / dt
            jy = (ay - self.prev_acc[1]) / dt
            jz = (az - self.prev_acc[2]) / dt
            j_mag = math.sqrt(jx*jx + jy*jy + jz*jz)
            if j_mag > self.limits.jerk_max_mps3:
                self._log_spike(t, 'JERK', '||da/dt||', j_mag, self.limits.jerk_max_mps3, 'm/s^3',
                                f'dt={dt:.4f}s')

            # gyro slew (deg/s^2)
            sgx = (gx - self.prev_gyro[0]) / dt
            sgy = (gy - self.prev_gyro[1]) / dt
            sgz = (gz - self.prev_gyro[2]) / dt
            s_mag = math.sqrt(sgx*sgx + sgy*sgy + sgz*sgz)
            if s_mag > self.limits.gyro_slew_max_dps2:
                self._log_spike(t, 'GYRO_SLEW', '||dω/dt||', s_mag, self.limits.gyro_slew_max_dps2, 'deg/s^2',
                                f'dt={dt:.4f}s')

        self.prev_t = t
        self.prev_acc = (ax, ay, az)
        self.prev_gyro = (gx, gy, gz)


def main():
    rclpy.init()
    node = ImuSpikeCleaner()
    try:
        if node.enable_plot and PLOTTING_AVAILABLE:
            # Keep the ROS spinner alive while plot updates via timer
            rclpy.spin(node)
        else:
            rclpy.spin(node)
    finally:
        # Clean shutdown
        try:
            node.csv_file.close()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
