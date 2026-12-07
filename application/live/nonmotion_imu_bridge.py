"""Read-only existing IMU relay to ROS; no robot control interface."""
import sys, socket, time, secrets, signal, json, math
from collections import Counter
from pathlib import Path

sys.dont_write_bytecode = True
_BUILD_BENCH = Path('/home/zhaolab/Code/build_bench')
if not _BUILD_BENCH.exists():
    _BUILD_BENCH = Path(__file__).resolve().parents[2] / 'external' / 'build_bench'
sys.path.insert(0, str(_BUILD_BENCH))
from imu_relay import QUERY, REPLY, DATA, NATIVE
from imu import ImuClock
import rclpy
from sensor_msgs.msg import Imu
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy

SENSOR_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
TARGET = ('192.168.1.120', 43970)
run = True


def stop(*_a):
    global run
    run = False


signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
n = rclpy.create_node('nonmotion_imu_bridge')
p = n.create_publisher(Imu, '/sensors/imu/data', SENSOR_QOS)

# Use an unconnected UDP socket so the kernel dynamically re-evaluates the route
# when enP2p1s0 comes UP after startup (avoids pinning Wi-Fi source IP on connect()).
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.settimeout(0.1)

nonce = secrets.randbits(64)
pending = set()
lastprobe = 0
session = None
clock = ImuClock()
count = 0
first = None
last = None
seqprev = None
gaps = 0
start = time.monotonic()
native_packets = 0
observed = Counter()
last_report = 0.0
printed_initial = False
last_native = None
max_native_gap = 0
max_publish_gap = 0
max_anchor_age = 0
last_net_warn = 0.0
win_count = 0
win_start = start
report_file = Path('imu_live.json')

try:
    while run:
        now_ns = time.monotonic_ns()
        if now_ns - lastprobe > 400_000_000:
            pending.add(now_ns)
            if len(pending) > 64:
                pending.clear()
                pending.add(now_ns)
            try:
                s.sendto(QUERY.pack(b'BBQ1', nonce, now_ns), TARGET)
            except OSError as exc:
                now_m = time.monotonic()
                if now_m - last_net_warn >= 5.0:
                    print(f'[imu_bridge] waiting for route/link to {TARGET[0]}:{TARGET[1]} ({exc})', flush=True)
                    last_net_warn = now_m
            lastprobe = now_ns
        try:
            b, addr = s.recvfrom(65535)
        except socket.timeout:
            continue
        except OSError as exc:
            now_m = time.monotonic()
            if now_m - last_net_warn >= 5.0:
                print(f'[imu_bridge] recvfrom warning ({exc}); retrying...', flush=True)
                last_net_warn = now_m
            time.sleep(0.05)
            continue
        if addr[0] != TARGET[0]:
            continue
        m = time.monotonic_ns()
        w = time.time_ns()
        if b[:4] == b'BBR1' and len(b) == REPLY.size:
            _, nn, t1, t2, t3, sid = REPLY.unpack(b)
            if nn != nonce or t1 not in pending:
                continue
            pending.remove(t1)
            if sid != session:
                if session is not None:
                    observed['relay_session_change'] += 1
                session = sid
                clock = ImuClock()
                seqprev = None
            delay = clock.probe(t1, t2, t3, m)
            if not 0 <= delay <= 10_000_000:
                observed['clock_reply_delay'] += 1
            continue
        if b[:4] != b'BBD1' or len(b) < DATA.size + 12 + NATIVE.size:
            continue
        _, nn, sid, seq, dog = DATA.unpack_from(b)
        payload = b[DATA.size:]
        if nn != nonce or sid != session or payload[:4] != b'\x01\x09\x01\x00':
            continue
        native_packets += 1
        if last_native is not None:
            max_native_gap = max(max_native_gap, m - last_native)
        last_native = m
        raw, *v = NATIVE.unpack_from(payload, 12)
        previous = clock.previous
        ext, stamp = clock.sample(raw, dog, m, w)
        max_anchor_age = max(max_anchor_age, m - clock.last_anchor)
        if raw == previous:
            observed['duplicate_device_stamp'] += 1
        if not clock.device.healthy() or not clock.link.healthy():
            observed['fit_quality'] += 1
        if m - clock.last_anchor >= 1.5e9:
            observed['clock_anchor_stale'] += 1
        if abs(dog - clock.device.at(ext * 1_000_000)) > 10e6:
            observed['device_fit_residual'] += 1
        if not -500_000_000 <= stamp - w <= 30_000_000:
            observed['stamp_age'] += 1
        if last is not None and stamp <= last:
            observed['stamp_nonincreasing'] += 1
        if not all(map(math.isfinite, v)):
            observed['nonfinite'] += 1
        msg = Imu()
        msg.header.frame_id = 'base_link'
        msg.header.stamp.sec = stamp // 1_000_000_000
        msg.header.stamp.nanosec = stamp % 1_000_000_000
        msg.orientation_covariance[0] = -1.0
        for axis, val in zip('xyz', v[3:6]):
            setattr(msg.angular_velocity, axis, float(val))
        for axis, val in zip('xyz', v[6:9]):
            setattr(msg.linear_acceleration, axis, float(val))
        p.publish(msg)
        count += 1
        win_count += 1
        if last is not None:
            max_publish_gap = max(max_publish_gap, stamp - last)
        first = stamp if first is None else first
        last = stamp
        if seqprev is not None:
            gaps += max(0, seq - seqprev - 1)
        seqprev = seq
        now_m = time.monotonic()
        if (last_report == 0.0 and count >= 20 and last > first) or (now_m - last_report >= 2.0 and last > first):
            dt_win = max(1e-3, now_m - win_start)
            recent_hz = win_count / dt_win
            win_count = 0
            win_start = now_m
            result = dict(
                count=count,
                hz=(count - 1) * 1e9 / (last - first),
                recent_hz=round(recent_hz, 2),
                updated_utc=time.time(),
                sequence_gaps=gaps,
                frame='base_link',
                angular_velocity='rad/s per existing convert_recording.py verified audit',
                linear_acceleration='m/s^2',
                orientation='unavailable covariance[0]=-1',
                stamp='device->dog monotonic->Thor monotonic->CLOCK_REALTIME affine fits',
                device_fit_residual_ns=clock.device.residual,
                relay_fit_residual_ns=clock.link.residual,
                native_packets=native_packets,
                native_sequence_gaps=gaps,
                max_native_receive_gap_ms=max_native_gap / 1e6,
                max_publish_gap_ms=max_publish_gap / 1e6,
                max_anchor_age_ms=max_anchor_age / 1e6,
                observed=dict(observed),
            )
            temporary = report_file.with_suffix('.tmp')
            temporary.write_text(json.dumps(result, indent=2) + '\n')
            temporary.replace(report_file)
            if not printed_initial and now_m - start > 12:
                print(json.dumps(result), flush=True)
                printed_initial = True
            last_report = now_m
finally:
    s.close()
    n.destroy_node()
    rclpy.try_shutdown()
    print('IMU_STOPPED', flush=True)
