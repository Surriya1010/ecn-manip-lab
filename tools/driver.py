#!/usr/bin/env python3
"""Drive the real ecn_manip GUI through Exercises 1-6, log TF and take screenshots.

Usage: driver.py <robot> <outdir>
The simulation (robot_state_publisher, rviz2, arm_bridge) and the student
controller must already be running.
"""
import csv
import math
import os
import subprocess
import sys
import threading
import time
import rclpy.executors  # noqa: E402

PKG = '/home/oasis/Downloads/ecn_subj/MANIPU/manipu_labs/src/ecn_manip/src/python'
sys.path.insert(0, PKG)

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from python_qt_binding import QtWidgets, QtCore  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
import tf2_ros  # noqa: E402
import manip_control  # noqa: E402

ROBOT, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT, exist_ok=True)

# Per-robot settings: two joint configurations for Exercise 1, and the
# twists used in Exercise 2 (linear in m/s, angular in rad/s).
CFG = {
    'kr16': dict(q1=[0.5, -0.4, 0.3, 0.6, 0.8, -0.5],
                 q1b=[-0.6, 0.2, -0.5, -0.8, 1.0, 0.7],
                 lin=('vx', 0.06), lin2=('vz', 0.06), ang=('wz', 0.5)),
    'turret': dict(q1=[0.6, 0.5, 0.02], q1b=[-1.0, -0.7, 0.035],
                   lin=('vx', 0.02), lin2=('vy', 0.02), ang=('wx', 0.3)),
    'ur10': dict(q1=[0.4, -1.2, 1.3, -1.0, 1.2, 0.3],
                 q1b=[-0.5, -0.8, -1.4, 0.6, -1.0, -0.4],
                 lin=('vx', 0.06), lin2=('vz', 0.06), ang=('wz', 0.5)),
}[ROBOT]


def find_window(marker):
    out = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True,
                         text=True).stdout
    for line in out.splitlines():
        if marker in line and 'mutter' not in line:
            return line.split()[0]
    return None


def rviz_window():
    return find_window('RViz": ("rviz2"')


def grab_window(win, path):
    # x11grab returns the last fully painted frame; no mouse pointer.
    subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'x11grab',
                      '-draw_mouse', '0', '-window_id', win,
                      '-i', os.environ.get('DISPLAY', ':0'), '-frames:v', '1', path])


def quat_to_thetau(x, y, z, w):
    w = max(-1.0, min(1.0, w))
    angle = 2 * math.acos(w)
    s = math.sqrt(max(1e-16, 1 - w * w))
    if angle > math.pi:  # shortest representation
        angle -= 2 * math.pi
    return [angle * x / s, angle * y / s, angle * z / s] if s > 1e-8 else [0, 0, 0]


class Driver:
    def __init__(self, window, node):
        self.w = window
        self.ui = window.ui
        self.node = node
        self.t0 = time.monotonic()
        self.mode = 'manual'
        self.rviz = rviz_window()
        self.q = []
        # Separate node + executor so logging does not starve the GUI's
        # spin_once loop (which handles one callback per 100 ms).
        self.lnode = Node('report_logger')
        self.buf = tf2_ros.Buffer()
        self.tl = tf2_ros.TransformListener(self.buf, self.lnode, spin_thread=False)
        self.lnode.create_subscription(JointState, '/joint_states', self.js_cb, 10)
        self.exe = rclpy.executors.SingleThreadedExecutor()
        self.exe.add_node(self.lnode)
        threading.Thread(target=self.exe.spin, daemon=True).start()
        self.log = open(os.path.join(OUT, 'log.csv'), 'w', newline='')
        self.csv = csv.writer(self.log)
        self.csv.writerow(['t', 'mode', 'x', 'y', 'z', 'tux', 'tuy', 'tuz',
                           'qx', 'qy', 'qz', 'qw', 'tx', 'ty', 'tz',
                           'tqx', 'tqy', 'tqz', 'tqw', 'has_target'] +
                          [f'q{i+1}' for i in range(6)] + [f'dq{i+1}' for i in range(6)])
        self.events = open(os.path.join(OUT, 'events.csv'), 'w')
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.sample)
        self.timer.start(50)
        self.steps = list(self.scenario())
        QtCore.QTimer.singleShot(4000, self.next)

    # ---------- logging ----------
    def js_cb(self, msg):
        self.q = list(msg.position), list(msg.velocity)

    def now(self):
        return time.monotonic() - self.t0

    def sample(self):
        try:
            tr = self.buf.lookup_transform('base_link', 'tool0', rclpy.time.Time())
        except Exception:
            return
        a = tr.transform
        row = [f'{self.now():.3f}', self.mode, a.translation.x, a.translation.y,
               a.translation.z] + quat_to_thetau(a.rotation.x, a.rotation.y,
                                                 a.rotation.z, a.rotation.w) + \
              [a.rotation.x, a.rotation.y, a.rotation.z, a.rotation.w]
        try:
            tg = self.buf.lookup_transform('base_link', 'target', rclpy.time.Time())
            b = tg.transform
            age = (self.lnode.get_clock().now() -
                   rclpy.time.Time.from_msg(tg.header.stamp)).nanoseconds * 1e-9
            row += [b.translation.x, b.translation.y, b.translation.z,
                    b.rotation.x, b.rotation.y, b.rotation.z, b.rotation.w, int(age < 0.5)]
        except Exception:
            row += [''] * 7 + [0]
        q, dq = self.q if self.q else ([], [])
        row += (q + [''] * 6)[:6] + (dq + [''] * 6)[:6]
        self.csv.writerow(row)

    def event(self, text):
        self.events.write(f'{self.now():.3f},{text}\n')
        self.events.flush()
        print(f'[{self.now():7.2f}] {text}', flush=True)

    # ---------- actions ----------
    def set_mode(self, name):
        getattr(self.ui, 'rb_' + name).click()
        self.mode = name
        self.event('mode ' + name)

    def set_joints(self, values):
        gui = self.w.jsp.gui
        # Set each slider directly: every setValue re-reads all sliders.
        for (_, info), v in zip(gui.joint_map.items(), values):
            info['slider'].setValue(gui.valueToSlider(v, info['joint']))
        self.event('joints ' + ' '.join(f'{v:.3f}' for v in values))

    def set_twist(self, axis=None, value=0.0):
        self.ui.twistCenter.click()
        if axis:
            scale = 500 if axis[0] == 'v' else 100
            getattr(self.ui, axis + '_slider').setValue(int(round(50 + value * scale)))
        self.event(f'twist {axis} {value}')

    def set_ts(self, ts):
        self.ui.ts_slider.setValue(int(round((ts - 1) * 100)))
        self.event(f'switch_time {ts}')

    def set_gain(self, g):
        self.ui.gain_slider.setValue(int(round((g - 1) * 100)))
        self.event(f'lambda {g}')

    def shot(self, label):
        base = os.path.join(OUT, label)
        if self.rviz:
            grab_window(self.rviz, base + '_rviz.png')
        gui = find_window('"Manipulator Control": ("')
        if gui:
            grab_window(gui, base + '_gui.png')
        else:
            self.w.grab().save(base + '_gui.png')
        self.event('shot ' + label)

    # ---------- scenario ----------
    def scenario(self):
        c = CFG
        ui = self.ui
        yield lambda: ui.plotTabs.setCurrentIndex(0)
        # Exercise 1: manual joint control, DGM check
        yield lambda: self.set_mode('manual')
        yield lambda: ui.spaceTabs.setCurrentIndex(0)
        yield 1.0
        yield lambda: self.set_joints(c['q1'])
        yield 6.0
        yield lambda: self.shot('ex1_a')
        yield lambda: self.set_joints(c['q1b'])
        yield 6.0
        yield lambda: self.shot('ex1_b')
        yield lambda: self.set_joints(c['q1'])
        yield 6.0
        # Exercise 2: manual Cartesian control
        yield lambda: self.set_mode('twist')
        yield lambda: ui.spaceTabs.setCurrentIndex(1)
        for key in ('lin', 'lin2', 'ang'):
            axis, val = c[key]
            yield (lambda a=axis, v=val: self.set_twist(a, v))
            yield 2.5
            yield (lambda k=key: self.shot(f'ex2_{k}'))
            yield 1.5
            yield lambda: self.set_twist()
            yield 1.0
        # Exercises 3-6: point-to-point modes cycling between two targets
        yield lambda: self.set_ts(6.0)
        yield lambda: ui.spaceTabs.setCurrentIndex(0)
        for ex, mode in ((3, 'p2p_direct'), (4, 'p2p_interp'), (5, 'p2p_line'), (6, 'p2p_vel')):
            if ex == 6:
                yield lambda: self.set_gain(2.0)
            yield (lambda m=mode: self.set_mode(m))
            for k in range(16):
                yield 0.8
                yield (lambda e=ex, k=k: self.shot(f'ex{e}_{k:02d}'))
            if ex == 4:
                yield lambda: ui.plotTabs.setCurrentIndex(1)
                yield 0.5
                yield lambda: self.shot('ex4_joints')
                yield lambda: ui.plotTabs.setCurrentIndex(0)
        # Exercise 6 with a higher gain for comparison
        yield lambda: self.set_gain(5.0)
        for k in range(14):
            yield 0.8
            yield (lambda k=k: self.shot(f'ex6g5_{k:02d}'))
        yield lambda: self.set_mode('manual')
        yield 1.0
        yield self.finish

    def next(self):
        while self.steps:
            step = self.steps.pop(0)
            if isinstance(step, (int, float)):
                QtCore.QTimer.singleShot(int(step * 1000), self.next)
                return
            step()

    def finish(self):
        self.timer.stop()
        self.event('done')
        self.log.close()
        self.events.close()
        QtCore.QTimer.singleShot(1500, lambda: os._exit(0))


def main():
    rclpy.init()
    node = Node('manip_control_gui', namespace='gui')
    app = QtWidgets.QApplication(sys.argv)
    window = manip_control.manipControl(node)
    window.resize(1500, 860)
    window.show()
    Driver(window, node)
    app.exec()


if __name__ == '__main__':
    main()
