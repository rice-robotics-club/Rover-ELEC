#!/usr/bin/env python3
"""End-to-end smoke test for command_pc_gateway, rover_gateway, and manual_drive.

Runs without physical RFD900x radios by connecting the two gateways over a
Python stdlib pty pair (no socat required) on isolated ROS_DOMAIN_ID=99.
Does not run master_spi (requires /dev/spidev*).

How to run:
    cd 2026-2027/rover-integration/ros2_ws
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    python3 ../scripts/smoke_test_gateways.py
"""
import os
import pty
import select
import signal
import subprocess
import sys
import threading
import time
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray


class PtyBridge:
    """Bidirectional virtual serial pair using pty.openpty()."""

    def __init__(self):
        self.m1, self.s1 = pty.openpty()
        self.m2, self.s2 = pty.openpty()
        for fd in (self.m1, self.s1, self.m2, self.s2):
            tty.setraw(fd)
        self.port_a = os.ttyname(self.s1)
        self.port_b = os.ttyname(self.s2)
        self.forward = True
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            r, _, _ = select.select([self.m1, self.m2], [], [], 0.02)
            for fd in r:
                try:
                    data = os.read(fd, 1024)
                except OSError:
                    continue
                if not data or not self.forward:
                    continue
                dst = self.m2 if fd == self.m1 else self.m1
                try:
                    os.write(dst, data)
                except OSError:
                    pass

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        for fd in (self.m1, self.s1, self.m2, self.s2):
            try:
                os.close(fd)
            except OSError:
                pass


class ManagedProc:
    """Runs a ROS 2 node in its own process group and drains stdout on a daemon thread."""

    def __init__(self, name, cmd, env):
        self.name = name
        self.lines = []
        self.proc = subprocess.Popen(
            cmd,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        self._reader = threading.Thread(target=self._drain, daemon=True)
        self._reader.start()

    def _drain(self):
        try:
            for line in self.proc.stdout:
                self.lines.append(line.rstrip('\n'))
        except (OSError, ValueError):
            pass

    def stop(self):
        if self.proc.poll() is None:
            for sig, wait_s in ((signal.SIGINT, 3.0), (signal.SIGTERM, 1.5), (signal.SIGKILL, 1.0)):
                try:
                    os.killpg(self.proc.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    self.proc.wait(timeout=wait_s)
                    break
                except subprocess.TimeoutExpired:
                    continue
        if self.proc.stdout:
            try:
                self.proc.stdout.close()
            except OSError:
                pass
        self._reader.join(timeout=0.5)


class Observer(Node):
    def __init__(self):
        super().__init__('smoke_test_observer')
        self.drive_cmd_pub = self.create_publisher(Float32MultiArray, '/station/drive_cmd', 10)
        self.estop_pub = self.create_publisher(Bool, '/station/estop', 10)

        self.rover_drive_cmd = None
        self.rover_drive_out = None
        self.rover_link_ok = None
        self.rover_manual = None
        self.rover_estop_count = 0
        self.station_link_ok = None

        self.create_subscription(Float32MultiArray, '/rover/drive_cmd', self._on_cmd, 10)
        self.create_subscription(Float32MultiArray, '/rover/drive_out', self._on_out, 10)
        self.create_subscription(Bool, '/rover/link_ok', self._on_rlink, 10)
        self.create_subscription(Bool, '/rover/manual', self._on_manual, 10)
        self.create_subscription(Bool, '/rover/estop', self._on_estop, 10)
        self.create_subscription(Bool, '/station/link_ok', self._on_slink, 10)

    def _on_cmd(self, msg):
        self.rover_drive_cmd = (round(msg.data[0], 6), round(msg.data[1], 6))

    def _on_out(self, msg):
        self.rover_drive_out = (round(msg.data[0], 6), round(msg.data[1], 6))

    def _on_rlink(self, msg):
        self.rover_link_ok = msg.data

    def _on_manual(self, msg):
        self.rover_manual = msg.data

    def _on_estop(self, msg):
        if msg.data:
            self.rover_estop_count += 1

    def _on_slink(self, msg):
        self.station_link_ok = msg.data


def spin_for(node, seconds, pub_fn=None, pub_period=0.1):
    end = time.monotonic() + seconds
    next_pub = time.monotonic()
    max_abs = (0.0, 0.0)
    while time.monotonic() < end:
        now = time.monotonic()
        if pub_fn is not None and now >= next_pub:
            pub_fn()
            next_pub = now + pub_period
        rclpy.spin_once(node, timeout_sec=0.01)
        if node.rover_drive_out is not None:
            if abs(node.rover_drive_out[0]) > abs(max_abs[0]) or \
               abs(node.rover_drive_out[1]) > abs(max_abs[1]):
                max_abs = node.rover_drive_out
    return max_abs


def wait_until(node, pred, timeout, pub_fn=None, pub_period=0.1):
    start = time.monotonic()
    next_pub = start
    while time.monotonic() - start < timeout:
        now = time.monotonic()
        if pub_fn is not None and now >= next_pub:
            pub_fn()
            next_pub = now + pub_period
        rclpy.spin_once(node, timeout_sec=0.01)
        if pred():
            return time.monotonic() - start
    return None


def main():
    bridge = PtyBridge()
    bridge.start()
    print(f'PTY pair created: station={bridge.port_a}  rover={bridge.port_b}')

    procs = []
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '99'
    os.environ['ROS_DOMAIN_ID'] = '99'
    failures = []

    try:
        procs.append(ManagedProc(
            'command_pc_gateway',
            ['ros2', 'run', 'station_nodes', 'command_pc_gateway',
             '--ros-args', '-p', f'port:={bridge.port_a}'],
            env,
        ))
        procs.append(ManagedProc(
            'rover_gateway',
            ['ros2', 'run', 'rover_nodes', 'rover_gateway',
             '--ros-args', '-p', f'port:={bridge.port_b}'],
            env,
        ))
        procs.append(ManagedProc(
            'manual_drive',
            ['ros2', 'run', 'rover_nodes', 'manual_drive',
             '--ros-args', '-p', 'speed_scale:=0.5'],
            env,
        ))

        rclpy.init()
        node = Observer()

        def pub_drive(r, l):
            node.drive_cmd_pub.publish(Float32MultiArray(data=[r, l]))

        t_rlink = wait_until(node, lambda: node.rover_link_ok is True, 6.0)
        t_slink = wait_until(node, lambda: node.station_link_ok is True, 6.0)
        print(f'[LINK UP] rover_link_ok=True in {t_rlink:.3f}s, station_link_ok=True after +{t_slink:.3f}s')
        print(f'[LINK UP] rover_manual={node.rover_manual}')

        # Test 0: Baseline drive
        print('\n--- TEST 0: Baseline drive [0.5, 0.5] @ 10 Hz (speed_scale=0.5) ---')
        t_cmd_nz = wait_until(
            node, lambda: node.rover_drive_cmd is not None and node.rover_drive_cmd[0] > 0.1,
            3.0, pub_fn=lambda: pub_drive(0.5, 0.5),
        )
        t_out_nz = wait_until(
            node, lambda: node.rover_drive_out is not None and node.rover_drive_out[0] > 0.1,
            3.0, pub_fn=lambda: pub_drive(0.5, 0.5),
        )
        spin_for(node, 0.4, pub_fn=lambda: pub_drive(0.5, 0.5))
        print(f'  /rover/manual    = {node.rover_manual}')
        print(f'  /rover/drive_cmd = {node.rover_drive_cmd}  (time to non-zero: {t_cmd_nz:.3f}s)')
        print(f'  /rover/drive_out = {node.rover_drive_out}  (additional time to non-zero: {t_out_nz:.3f}s)')

        # Test 1: Stop publishing /station/drive_cmd -> output goes to 0,0 within timeout
        print('\n--- TEST 1: Stop publishing /station/drive_cmd (station cmd_timeout=1.0s) ---')
        t0 = time.monotonic()
        t_cmd_zero = None
        t_out_zero = None
        while time.monotonic() - t0 < 3.0:
            rclpy.spin_once(node, timeout_sec=0.01)
            dt = time.monotonic() - t0
            if t_cmd_zero is None and node.rover_drive_cmd == (0.0, 0.0):
                t_cmd_zero = dt
            if t_out_zero is None and node.rover_drive_out == (0.0, 0.0):
                t_out_zero = dt
            if t_cmd_zero is not None and t_out_zero is not None:
                break
        print(f'  /rover/drive_cmd -> (0.0, 0.0) in {t_cmd_zero:.3f}s')
        print(f'  /rover/drive_out -> (0.0, 0.0) in {t_out_zero:.3f}s')
        print(f'  /rover/link_ok   = {node.rover_link_ok}')
        if t_out_zero is None:
            failures.append('TEST 1: /rover/drive_out did not return to 0,0')

        # Test 2: E-stop hold and UNSCALED neutral threshold (0.08 must NOT clear; 0.03 MUST clear)
        print('\n--- TEST 2: /station/estop True, unscaled neutral check (speed_scale=0.5, neutral=0.05) ---')
        wait_until(
            node, lambda: node.rover_drive_out is not None and node.rover_drive_out[0] > 0.1,
            2.0, pub_fn=lambda: pub_drive(0.5, 0.5),
        )
        print(f'  Before e-stop: /rover/drive_out = {node.rover_drive_out}')
        estop_before = node.rover_estop_count
        t_estop_pub = time.monotonic()
        node.estop_pub.publish(Bool(data=True))
        t_estop_rx = None
        t_estop_zero = None
        max_out_05 = (0.0, 0.0)
        next_pub = t_estop_pub + 0.1
        while time.monotonic() - t_estop_pub < 1.8:
            now = time.monotonic()
            if now >= next_pub:
                pub_drive(0.5, 0.5)
                next_pub = now + 0.1
            rclpy.spin_once(node, timeout_sec=0.01)
            dt = now - t_estop_pub
            if t_estop_rx is None and node.rover_estop_count > estop_before:
                t_estop_rx = dt
            if t_estop_zero is None and node.rover_drive_out == (0.0, 0.0):
                t_estop_zero = dt
            if t_estop_zero is not None and node.rover_drive_out is not None:
                if abs(node.rover_drive_out[0]) > abs(max_out_05[0]) or \
                   abs(node.rover_drive_out[1]) > abs(max_out_05[1]):
                    max_out_05 = node.rover_drive_out
        print(f'  /rover/estop received: {node.rover_estop_count - estop_before} msgs (first in {t_estop_rx:.3f}s)')
        print(f'  /rover/drive_out -> (0.0, 0.0) in {t_estop_zero:.3f}s')
        print(f'  Max |drive_out| over 1.8s at stick [0.5, 0.5]: {max_out_05}')
        if max_out_05 != (0.0, 0.0):
            failures.append(f'TEST 2a: e-stop did not hold at [0.5, 0.5]: {max_out_05}')

        # Stick at 0.08 (scaled output would be ~0.039 <= 0.05, unscaled is ~0.079 > 0.05) -> MUST NOT clear
        wait_until(
            node, lambda: node.rover_drive_cmd is not None and node.rover_drive_cmd[0] < 0.1,
            1.5, pub_fn=lambda: pub_drive(0.08, 0.08),
        )
        max_out_008 = spin_for(node, 1.3, pub_fn=lambda: pub_drive(0.08, 0.08))
        print(f'  At stick [0.08, 0.08] (rx cmd={node.rover_drive_cmd}) for 1.3s: max |drive_out| = {max_out_008}')
        if max_out_008 != (0.0, 0.0):
            failures.append(f'TEST 2b: e-stop wrongly cleared at unscaled 0.08: {max_out_008}')

        # Stick at 0.03 (unscaled ~0.031 <= 0.05) -> MUST clear e-stop and pass scaled output
        wait_until(
            node, lambda: node.rover_drive_cmd is not None and node.rover_drive_cmd[0] < 0.05,
            1.5, pub_fn=lambda: pub_drive(0.03, 0.03),
        )
        t_clear_003 = wait_until(
            node, lambda: node.rover_drive_out is not None and node.rover_drive_out[0] > 0.0,
            1.5, pub_fn=lambda: pub_drive(0.03, 0.03),
        )
        print(f'  At stick [0.03, 0.03] (rx cmd={node.rover_drive_cmd}): /rover/drive_out={node.rover_drive_out} '
              f'(cleared in {t_clear_003:.3f}s)' if t_clear_003 is not None else
              f'  At stick [0.03, 0.03]: FAILED to clear e-stop')
        if t_clear_003 is None:
            failures.append('TEST 2c: e-stop did not clear at unscaled 0.03')

        # Re-command [0.5, 0.5] to confirm full resume
        t_resume = wait_until(
            node, lambda: node.rover_drive_out is not None and node.rover_drive_out[0] > 0.1,
            2.0, pub_fn=lambda: pub_drive(0.5, 0.5),
        )
        print(f'  After re-commanding [0.5, 0.5]: /rover/drive_out={node.rover_drive_out} in {t_resume:.3f}s')

        # Test 3: Radio silence -> /rover/link_ok False, /rover/drive_cmd & /rover/drive_out -> 0,0
        print('\n--- TEST 3: Radio silence (pause PTY forwarding mid-drive) ---')
        spin_for(node, 0.3, pub_fn=lambda: pub_drive(0.5, 0.5))
        print(f'  Before silence: link_ok={node.rover_link_ok}, station_link_ok={node.station_link_ok}, '
              f'drive_cmd={node.rover_drive_cmd}, drive_out={node.rover_drive_out}')
        t_sil = time.monotonic()
        bridge.forward = False
        t_cmd_s = None
        t_out_s = None
        t_rlink_f = None
        t_slink_f = None
        while time.monotonic() - t_sil < 3.5:
            rclpy.spin_once(node, timeout_sec=0.01)
            dt = time.monotonic() - t_sil
            if t_cmd_s is None and node.rover_drive_cmd == (0.0, 0.0):
                t_cmd_s = dt
            if t_out_s is None and node.rover_drive_out == (0.0, 0.0):
                t_out_s = dt
            if t_rlink_f is None and node.rover_link_ok is False:
                t_rlink_f = dt
            if t_slink_f is None and node.station_link_ok is False:
                t_slink_f = dt
            if all(x is not None for x in (t_cmd_s, t_out_s, t_rlink_f, t_slink_f)):
                break
        print(f'  /rover/drive_cmd -> (0.0, 0.0) in {t_cmd_s:.3f}s  (rover watchdog_timeout=0.5s)')
        print(f'  /rover/drive_out -> (0.0, 0.0) in {t_out_s:.3f}s')
        print(f'  /rover/link_ok   -> False      in {t_rlink_f:.3f}s  (rover watchdog_timeout=0.5s)')
        print(f'  /station/link_ok -> False      in {t_slink_f:.3f}s  (station link_timeout=2.0s)')
        if t_rlink_f is None or t_out_s is None:
            failures.append('TEST 3: radio silence failsafe did not trigger')

        node.destroy_node()
        rclpy.shutdown()
    finally:
        for mp in procs:
            mp.stop()
        bridge.close()

        print('\n--- Node logs (tail) ---')
        for mp in procs:
            print(f'[{mp.name}]')
            for line in mp.lines[-12:]:
                print(f'  {line}')

    if failures:
        print('\nFAILURES:')
        for f in failures:
            print(f'  - {f}')
        sys.exit(1)
    print('\nALL SMOKE TESTS PASSED')


if __name__ == '__main__':
    main()
