"""fake_lite3: a stand-in for the Lite3 motion program (jy_exe) to test the base bridge without the robot.

Receives the same UDP command packets (lite3_protocol), keeps a planar kinematic pose and sends 0x0901
state packets back at 50 Hz. Velocities are executed only while it has been switched to AUTONOMOUS +
MOVE_MODE and heartbeats arrive (< 1 s apart); MANUAL or a lost heartbeat stops it. Like the real
program it does NOT stop by itself when velocity packets stop arriving: the bridge must send zero.
Pure Python, no ROS. Never point the bridge at the real robot and this at the same time.

Run:  ros2 run dog_nav_base fake_lite3 [--listen-port 43993] [--state-to 127.0.0.1:43997] [--basic-state 6]
"""
import argparse
import math
import socket
import threading
import time

from dog_nav_base import lite3_protocol as P


class FakeLite3:
    def __init__(self, basic_state=6, battery=88.0):
        self.basic_state = basic_state
        self.battery = battery
        self.autonomous = self.move_mode = False
        self.last_heartbeat = None
        self.native = {P.VX: 0.0, P.VY: 0.0, P.WZ: 0.0}     # raw values as received (wz negated)
        self.x = self.y = self.yaw = 0.0
        self.vx = self.vy = self.wz = 0.0                     # executed, ROS convention
        self.log = []                                         # (code, value) of every command received

    def command(self, packet, now):
        code, value = P.decode_command(packet)
        self.log.append((code, value))
        if code == P.HEARTBEAT:
            self.last_heartbeat = now
        elif code == P.AUTONOMOUS:
            self.autonomous = True
        elif code == P.MOVE_MODE:
            self.move_mode = True
        elif code == P.MANUAL:
            self.autonomous = self.move_mode = False
        elif code in self.native:
            self.native[code] = float(value)

    def active(self, now):
        return (self.autonomous and self.move_mode and self.basic_state == 6
                and self.last_heartbeat is not None and now - self.last_heartbeat < 1.0)

    def step(self, dt, now):
        if self.active(now):
            self.vx, self.vy, self.wz = self.native[P.VX], self.native[P.VY], -self.native[P.WZ]
        else:
            self.vx = self.vy = self.wz = 0.0
        self.yaw += self.wz * dt
        self.x += (self.vx * math.cos(self.yaw) - self.vy * math.sin(self.yaw)) * dt
        self.y += (self.vx * math.sin(self.yaw) + self.vy * math.cos(self.yaw)) * dt

    def state(self):
        return P.Lite3State(basic_state=self.basic_state, rpy_deg=(0.0, 0.0, math.degrees(self.yaw)),
                            angular_velocity=(0.0, 0.0, self.wz), position_world=(self.x, self.y, 0.0),
                            body_velocity=(self.vx, self.vy, 0.0), battery_level=self.battery)


def main():
    ap = argparse.ArgumentParser(description="fake Lite3 motion host (UDP)")
    ap.add_argument("--listen-ip", default="127.0.0.1")
    ap.add_argument("--listen-port", type=int, default=43993)
    ap.add_argument("--state-to", default="127.0.0.1:43997", help="host:port the 0x0901 state goes to")
    ap.add_argument("--basic-state", type=int, default=6)
    a = ap.parse_args()
    host, port = a.state_to.rsplit(":", 1)
    robot = FakeLite3(a.basic_state)
    lock = threading.Lock()
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind((a.listen_ip, a.listen_port))
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx.bind((a.listen_ip, 0))

    def receive():
        while True:
            data, _ = rx.recvfrom(256)
            try:
                with lock:
                    robot.command(data, time.monotonic())
            except ValueError:
                pass

    threading.Thread(target=receive, daemon=True).start()
    print(f"fake_lite3: commands on {a.listen_ip}:{a.listen_port}, state to {host}:{port}", flush=True)
    seq, last, last_print = 0, time.monotonic(), 0.0
    try:
        while True:
            time.sleep(0.02)
            now = time.monotonic()
            with lock:
                robot.step(now - last, now)
                packet = P.encode_state(robot.state(), seq)
                line = (f"active={robot.active(now)} x={robot.x:.2f} y={robot.y:.2f} "
                        f"yaw={math.degrees(robot.yaw):.1f} vx={robot.vx:.2f} vy={robot.vy:.2f} wz={robot.wz:.2f}")
            last, seq = now, seq + 1
            tx.sendto(packet, (host, int(port)))
            if now - last_print > 1.0:
                print(line, flush=True)
                last_print = now
    except KeyboardInterrupt:
        pass
