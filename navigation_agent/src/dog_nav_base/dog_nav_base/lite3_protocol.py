"""DEEP Robotics Lite3 high-level UDP protocol (motion program jy_exe on the motion host).

Sources (no vendor document on the robot itself): the vendor interface notes compiled by the team
(A6000 .../tmp/api.md: sections 2, 3, 5, 13), the vendor ROS bridge Lite3_ROS (ros2-foxy, transfer
CmdVelCallback) as quoted there, and the team's field-tested tools (lite3_avoidance_v1/MOTION_CONTROL.md,
/home/ysc/lite3_avoidance_motion_probe.py). Pure functions, no sockets, no ROS.

Commands go to <motion host>:43893 (little endian):
  simple  12 B  <III  code, value=0, type=0      heartbeat / mode switches
  complex 20 B  <IIId code, size=8, type=1, double  velocities: 0x0140 vx, 0x0145 vy, 0x0141 -wz
State comes from jy_exe to the address(es) in ~/jy_exe/conf/network.toml, port 43897:
  0x0901, 220 B: header <III (code, payload size 208, type/sequence) + V1.1.0 natural-aligned layout.
"""
import math
import struct
from dataclasses import dataclass, field

COMMAND_PORT = 43893
STATE_PORT = 43897

HEARTBEAT = 0x21040001        # client heartbeat, >= 2 Hz, separate from velocity packets
AUTONOMOUS = 0x21010C03       # control source = autonomous (required by the double velocity interface)
MOVE_MODE = 0x21010D06        # moving mode (not the in-place posture mode)
# Official DEEP Robotics Lite3 flatland speed gears (simple 12B UDP commands in MOVE_MODE).
GAIT_SLOW = 0x21010300        # low gear (flatland slow gait, ~0.6 m/s at 0x0140=1.0)
GAIT_MEDIUM = 0x21010307      # medium gear (flatland medium gait, ~1.0 m/s at 0x0140=1.0)
GAIT_FAST = 0x21010303        # high gear (flatland fast gait, ~1.5 m/s at 0x0140=1.0)
# Read-only disassembly of Deeprcs 2.0.158 / DeepRAS 4.1.7. These commands
# are opt-in and require state feedback; the standard autonomous range remains +/-1 m/s.
RL_ENTER = 0x21010528
RL_EXIT = 0x2101052B
RL_SPEED = 0x2101052E
RL_BASIC_STATE, RL_MOTION_STATE, RL_SPEED_POLICY = 16, 14, 9
MANUAL = 0x21010C02           # give control back to the remote controller
VX = 0x0140                   # forward velocity, m/s (protocol range -1..1)
# Vendor Lite3_ROS e4ab5dc1c7f3ff46274162a1ef302253936578aa, Jetson2Motion.cpp:325-354:
# linear.y is passed directly; official control/state interface range is +/-0.5 m/s.
VY = 0x0145                   # lateral velocity, m/s (protocol range -0.5..0.5; ROS left positive)
WZ = 0x0141                   # yaw rate, rad/s, NEGATED w.r.t. ROS (vendor bridge sends -angular.z)

STATE_CODE = 0x0901
STATE_SIZE = 220
_SIMPLE = struct.Struct("<III")
_COMPLEX = struct.Struct("<IIId")


def simple(code):
    return _SIMPLE.pack(code, 0, 0)


def velocity_packets(vx, wz, vy=0.0, forward_sign=1, yaw_sign=-1, lateral_sign=1):
    """Three 20-byte packets for a ROS-convention twist (vx forward, vy left, wz counter-clockwise)."""
    return [_COMPLEX.pack(VX, 8, 1, float(vx) * forward_sign),
            _COMPLEX.pack(VY, 8, 1, float(vy) * lateral_sign),
            _COMPLEX.pack(WZ, 8, 1, float(wz) * yaw_sign)]


def decode_command(b):
    """(code, value) of a command packet (used by the fake robot and tests)."""
    if len(b) == _SIMPLE.size:
        code, value, _ = _SIMPLE.unpack(b)
        return code, value
    if len(b) == _COMPLEX.size:
        code, _, _, value = _COMPLEX.unpack(b)
        return code, value
    raise ValueError(f"unknown command packet of {len(b)} bytes")


@dataclass
class Lite3State:
    basic_state: int = 0              # 6 = normal force-control state (team's motion gate)
    gait_state: int = 0
    policy_state: int = 0
    rpy_deg: tuple = (0.0, 0.0, 0.0)  # roll, pitch, yaw in degrees
    angular_velocity: tuple = (0.0, 0.0, 0.0)   # [2] = yaw rate, rad/s (robot convention = ROS: CCW +)
    linear_acceleration: tuple = (0.0, 0.0, 0.0)
    position_world: tuple = (0.0, 0.0, 0.0)     # x, y in m; third value's meaning unconfirmed (not yaw)
    world_velocity: tuple = (0.0, 0.0, 0.0)
    body_velocity: tuple = (0.0, 0.0, 0.0)      # [0] forward, [1] left, m/s
    touch_down_and_stair_trot: int = 0
    is_charging: int = 0                         # documented as placeholder, not reliable
    error_state: int = 0                         # documented as placeholder, not reliable
    motion_state: int = 0
    battery_level: float = -1.0                  # percent (field reading 96.0)
    task_state: int = 0
    ultrasound: tuple = (0.0, 0.0)               # [0] front, [1] rear
    extra: dict = field(default_factory=dict)


# byte offsets in the 220-byte packet (12-byte header + 208-byte payload, doubles 8-aligned in the payload)
_OFF_INTS = 12          # basic, gait, policy (int32 x3)
_OFF_DOUBLES = 28       # 18 doubles: rpy, angular_velocity, linear_acceleration, position_world,
#                         world_velocity, body_velocity
_OFF_FLAGS = 172        # touch_down_and_stair_trot, is_charging, error_state, motion_state (int32 x4)
_OFF_BATTERY = 188      # double
_OFF_TASK = 196         # int32 (+ feature/padding bytes)
_OFF_ULTRA = 204        # 2 doubles


def decode_state(b):
    """Lite3State from a 0x0901 packet; ValueError for anything else or non-finite values."""
    if len(b) != STATE_SIZE:
        raise ValueError(f"state packet of {len(b)} bytes, expected {STATE_SIZE}")
    code, size, _ = struct.unpack_from("<III", b, 0)
    if code != STATE_CODE or size != STATE_SIZE - 12:
        raise ValueError(f"not a 0x0901 state packet (code 0x{code:x}, size {size})")
    basic, gait, policy = struct.unpack_from("<iii", b, _OFF_INTS)
    d = struct.unpack_from("<18d", b, _OFF_DOUBLES)
    flags = struct.unpack_from("<iiii", b, _OFF_FLAGS)
    battery = struct.unpack_from("<d", b, _OFF_BATTERY)[0]
    task = struct.unpack_from("<i", b, _OFF_TASK)[0]
    ultra = struct.unpack_from("<2d", b, _OFF_ULTRA)
    if not all(math.isfinite(v) for v in d + (battery,) + ultra):
        raise ValueError("non-finite value in state packet")
    return Lite3State(basic, gait, policy, d[0:3], d[3:6], d[6:9], d[9:12], d[12:15], d[15:18],
                      flags[0], flags[1], flags[2], flags[3], battery, task, ultra)


def encode_state(s, sequence=1):
    """0x0901 packet for a Lite3State (fake robot and tests)."""
    b = bytearray(STATE_SIZE)
    struct.pack_into("<III", b, 0, STATE_CODE, STATE_SIZE - 12, sequence)
    struct.pack_into("<iii", b, _OFF_INTS, s.basic_state, s.gait_state, s.policy_state)
    struct.pack_into("<18d", b, _OFF_DOUBLES, *(tuple(s.rpy_deg) + tuple(s.angular_velocity)
                                                 + tuple(s.linear_acceleration) + tuple(s.position_world)
                                                 + tuple(s.world_velocity) + tuple(s.body_velocity)))
    struct.pack_into("<iiii", b, _OFF_FLAGS, s.touch_down_and_stair_trot, s.is_charging, s.error_state,
                     s.motion_state)
    struct.pack_into("<d", b, _OFF_BATTERY, s.battery_level)
    struct.pack_into("<i", b, _OFF_TASK, s.task_state)
    struct.pack_into("<2d", b, _OFF_ULTRA, *s.ultrasound)
    return bytes(b)
