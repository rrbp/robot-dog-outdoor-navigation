"""Safety state machine of the Lite3 base bridge. No sockets, no ROS: tick() returns the packets to send.

States
  DISARMED   sends nothing at all. Start-up state; any fault returns here (operator must ~/arm again).
  ARMED      operator allowed control, bridge does not hold it yet; sends nothing.
  CONTROL    bridge holds autonomous control: velocity packets every tick, heartbeat at heartbeat_rate.

ARMED -> CONTROL   a fresh non-zero /cmd_vel while the robot is ready: zero velocity, heartbeat,
                   AUTONOMOUS, MOVE_MODE, then velocities (the team's tools take control the same way).
CONTROL -> ARMED   optional idle release after idle_release_s without a non-zero command.
                   With idle_release_s == 0, keep control and send zeros until disarm or a fault.
CONTROL -> DISARMED on a fault: state packets stale, basic_state != ready_basic_state,
                   measured speed over independent measured limits. Zero + MANUAL, fault recorded.
disarm() / shutdown: zero + MANUAL if in control.
Command lease: a /cmd_vel older than cmd_timeout_s is replaced by zero velocity (the vendor's 250 ms
auto-stop applies to joystick axes only, not to these velocity packets).
Software stop is not an emergency stop: if the cable is cut, nothing can be guaranteed.
"""
import math

from dog_nav_base import lite3_protocol as P

DISARMED, ARMED, CONTROL = "DISARMED", "ARMED", "CONTROL"
FAST_FIRMWARE = "2.0.158"
NORMAL_MAX_VX = 1.0
GEAR_MAX_VX = 1.5
SPEED_GEARS = {
    "low": {"code": P.GAIT_SLOW, "max_vx": 0.6, "scale": 0.6, "label": "低速档"},
    "medium": {"code": P.GAIT_MEDIUM, "max_vx": 1.0, "scale": 1.0, "label": "中速档"},
    "high": {"code": P.GAIT_FAST, "max_vx": 1.5, "scale": 1.5, "label": "高速档"},
}
GEAR_DOWNSHIFT_GRACE_S = 1.5
TRANSITIONS = ("entering", "selecting", "exiting")
STOP_ROUNDS = 3          # zero velocity / MANUAL are each sent this many times when releasing


class BridgeCore:
    def __init__(self, p):
        """p: dict of parameters (see config/lite3_base.yaml)."""
        if not math.isfinite(p["idle_release_s"]) or p["idle_release_s"] < 0.0:
            raise ValueError("idle_release_s must be zero (hold control) or a positive timeout.")
        self.p = p
        self.mode = DISARMED
        self.fault = ""
        self.yaw_over_since = None
        self.yaw_trip = None          # (signed measurement, duration), held until the next control tick
        self.state = None              # last Lite3State
        self.state_time = None         # receive time of the last state
        self.cmd = (0.0, 0.0, 0.0)     # last (vx, vy, wz) requested, ROS convention
        self.cmd_time = None
        self.last_nonzero = None       # time of the last non-zero command
        self.last_heartbeat = None
        self.phase = "normal"
        gear = str(p.get("speed_gear", "medium"))
        if gear not in SPEED_GEARS:
            raise ValueError(f"Invalid speed_gear: {gear}")
        self.speed_gear = gear
        self.gear_dirty = bool(p.get("sync_gear_on_control", False))
        self.high_gear_grace_until = None
        self.still_since = self.phase_since = self.confirm_since = self.deadline = None
        self.sent = (0.0, 0.0, 0.0)    # last (vx, vy, wz) actually sent, after limits

    # ------------------------------------------------------------------ inputs
    def on_state(self, state, now):
        continuous = self.connected(now)
        if self.mode == CONTROL:
            self._observe_yaw(state.angular_velocity[2], now, continuous)
        self.state, self.state_time = state, now
        if max(abs(v) for v in state.body_velocity[:2]) > 0.05 or abs(state.angular_velocity[2]) > 0.05:
            self.still_since = None
        elif not continuous or self.still_since is None:
            self.still_since = now
        if self.phase in TRANSITIONS:
            expected = (self.normal_stand() if self.phase == "exiting"
                        else self.rl_state(require_policy=self.phase == "selecting"))
            if not expected or self.still_since is None or now <= self.phase_since:
                self.confirm_since = None
            elif not continuous or self.confirm_since is None:
                self.confirm_since = now

    def on_cmd(self, vx, wz, now, vy=0.0):
        self.cmd, self.cmd_time = (float(vx), float(vy), float(wz)), now
        if any(abs(v) > self.p["deadband"] for v in self.limited(*self.cmd)):
            self.last_nonzero = now

    def arm(self, now=None):
        if self.mode != DISARMED or self.phase not in ("normal", "fast"):
            return []
        if self.phase == "normal" and self.state is not None and self.rl_state(False):
            return []  # A restart never adopts a robot already in RL mode.
        if self.phase == "fast":
            if now is None or not self.ready(now) or not self.stationary(now):
                return []
            self.cmd_time = self.last_nonzero = None
        self.cmd_time = self.last_nonzero = None
        self.mode, self.fault = ARMED, ""
        return []

    def disarm(self, reason=""):
        interrupted = self.phase in TRANSITIONS
        if interrupted:
            self.phase = "uncertain"
        out = self._release() if interrupted or self.mode == CONTROL else []
        self.mode = DISARMED
        if interrupted and not reason:
            reason = "FAST_TRANSITION_INTERRUPTED"
        if reason:
            self.fault = reason
        return out

    # ------------------------------------------------------------------ checks
    def connected(self, now):
        return self.state_time is not None and now - self.state_time <= self.p["state_timeout_s"]

    def problem(self, now):
        """Why the robot may not be driven right now, or "" when it may."""
        if not self.connected(now):
            return "STATE_STALE"
        s = self.state
        if self.phase not in ("normal", "fast"):
            return "MODE_" + self.phase.upper()
        if self.phase == "fast":
            if not self.rl_state():
                return "FAST_STATE_UNCONFIRMED"
        elif s.basic_state != self.p["ready_basic_state"]:
            return f"BASIC_STATE_{s.basic_state}"
        return ""

    def tilted(self):
        return max(abs(self.state.rpy_deg[0]), abs(self.state.rpy_deg[1])) > self.p["max_tilt_deg"]

    def normal_stand(self):
        return (self.state.basic_state == self.p["ready_basic_state"]
                and self.state.motion_state == 0)

    def rl_state(self, require_policy=True):
        s = self.state
        return (s.basic_state == P.RL_BASIC_STATE and s.motion_state == P.RL_MOTION_STATE
                and (not require_policy or s.policy_state == P.RL_SPEED_POLICY))

    def stationary(self, now):
        return (self.connected(now) and self.still_since is not None
                and now - self.still_since >= self.p["fast_settle_s"])

    def set_speed_gear(self, gear, now=None):
        """Select Lite3 flatland speed gear (low/medium/high). Sends UDP only in CONTROL."""
        if gear not in SPEED_GEARS:
            raise ValueError(f"Unknown speed_gear: {gear}")
        prev = self.speed_gear
        if prev == "high" and gear != "high" and now is not None:
            self.high_gear_grace_until = now + GEAR_DOWNSHIFT_GRACE_S
        elif gear == "high":
            self.high_gear_grace_until = None
        self.speed_gear = gear
        if self.mode == CONTROL and self.phase == "normal":
            self.gear_dirty = False
            code = SPEED_GEARS[gear]["code"]
            return [P.simple(code), P.simple(code)]
        self.gear_dirty = True
        return []

    def max_forward(self, now):
        if self.phase == "normal":
            if self.p.get("enable_speed_gears", False):
                return GEAR_MAX_VX
            return SPEED_GEARS[self.speed_gear]["max_vx"]
        if self.phase == "fast" and self.ready(now):
            return self.p["fast_max_vx"]
        return 0.0

    def forward_limit(self):
        ceiling = (self.p["fast_max_vx"] if self.phase == "fast"
                   else SPEED_GEARS[self.speed_gear]["max_vx"])
        return min(self.p["max_vx"], ceiling)

    def request_fast(self, enable, now):
        """Accept a disarmed mode request. Completion comes only from subsequent telemetry."""
        if self.p["fast_firmware"] != FAST_FIRMWARE:
            raise RuntimeError("Fast mode is not enabled for this firmware.")
        if self.mode != DISARMED or self.phase in TRANSITIONS:
            raise RuntimeError("Disarm and wait for the current mode transition.")
        if not self.stationary(now):
            raise RuntimeError("Fresh stationary base feedback is required.")
        if enable and (self.phase != "normal" or not self.normal_stand()):
            raise RuntimeError("Fast mode requires confirmed normal standing.")
        if not enable and self.normal_stand():
            self.phase, self.fault = "normal", ""
            return []
        if not enable and not self.rl_state(False):
            raise RuntimeError("Cannot confirm a stationary RL state for exit.")
        self.phase = "entering" if enable else "exiting"
        self.phase_since, self.confirm_since = now, None
        self.deadline = now + self.p["fast_transition_timeout_s"]
        self.fault = ""
        self.cmd_time = self.last_nonzero = None
        self.last_heartbeat = now
        out = self._velocity(0.0, 0.0, 0.0) + [P.simple(P.HEARTBEAT), P.simple(P.AUTONOMOUS)]
        return out + [P.simple(P.RL_ENTER if enable else P.RL_EXIT)]

    def _fast_transition(self, now):
        phase = self.phase
        if (now >= self.deadline or not self.connected(now)
                or self.still_since is None
                or self.state.basic_state not in (self.p["ready_basic_state"], P.RL_BASIC_STATE)):
            rollback = (phase != "exiting" and self.stationary(now)
                        and (self.normal_stand() or self.rl_state(False)))
            out = self.disarm("FAST_TRANSITION_UNCONFIRMED")
            return out + ([P.simple(P.RL_EXIT)] if rollback else [])
        out = self._velocity(0.0, 0.0, 0.0)
        if now - self.last_heartbeat >= 1.0 / self.p["heartbeat_rate_hz"]:
            out.append(P.simple(P.HEARTBEAT))
            self.last_heartbeat = now
        if self.confirm_since is None or now - self.confirm_since < self.p["fast_settle_s"]:
            return out
        if phase == "entering":
            self.phase, self.phase_since, self.confirm_since = "selecting", now, None
            return out + [P.simple(P.RL_SPEED)]
        self.phase = "fast" if phase == "selecting" else "normal"
        out += self._release()
        self.mode = DISARMED
        return out

    def _observe_yaw(self, wz, now, continuous):
        # Check every new device sample. Timer ticks must never count the same sample twice.
        limit = self.p["measured_wz_limit"]
        if abs(wz) <= limit:
            self.yaw_over_since = None
            return
        if self.yaw_over_since is None or not continuous:
            self.yaw_over_since = now
        duration = now - self.yaw_over_since
        if self.yaw_trip is None and (abs(wz) >= limit + self.p["measured_wz_trip_margin"]
                                      or duration >= self.p["measured_wz_confirm_s"]):
            self.yaw_trip = (wz, duration)

    def overspeed(self, now=None):
        s = self.state
        vx, vy, wz = self.measured_limits(now)
        return (abs(s.body_velocity[0]) > vx
                or abs(s.body_velocity[1]) > vy
                or self.yaw_trip is not None
                or abs(s.angular_velocity[2]) >= wz + self.p["measured_wz_trip_margin"])

    def measured_limits(self, now=None):
        """Telemetry thresholds are independent of commanded speed settings."""
        in_grace = (now is not None and self.high_gear_grace_until is not None
                    and now <= self.high_gear_grace_until)
        if self.phase == "fast" or self.speed_gear == "high" or in_grace:
            vx = max(self.p["measured_vx_limit"], self.p["fast_measured_vx_limit"])
        else:
            vx = self.p["measured_vx_limit"]
        return vx, self.p["measured_vy_limit"], self.p["measured_wz_limit"]

    def ready(self, now):
        return self.problem(now) == ""

    # ------------------------------------------------------------------ output
    def limited(self, vx, vy, wz):
        vx = min(max(vx, -self.p["max_reverse_vx"]), self.forward_limit())
        vy = min(max(vy, -self.p["max_vy"]), self.p["max_vy"])
        wz = min(max(wz, -self.p["max_wz"]), self.p["max_wz"])
        return vx, vy, wz

    def _velocity(self, vx, vy, wz):
        self.sent = (vx, vy, wz)
        if self.phase == "normal" and vx > 0.0:
            scale = SPEED_GEARS[self.speed_gear]["scale"]
            cmd_vx = min(1.0, vx / scale)
        else:
            cmd_vx = vx
        return P.velocity_packets(cmd_vx, wz, vy, self.p["forward_sign"], self.p["yaw_sign"], self.p["lateral_sign"])

    def _release(self):
        self.yaw_over_since = self.yaw_trip = None
        out = []
        for _ in range(STOP_ROUNDS):
            out += self._velocity(0.0, 0.0, 0.0)
        out += [P.simple(P.MANUAL)] * STOP_ROUNDS
        self.mode = ARMED
        self.last_heartbeat = None
        self.cmd_time = self.last_nonzero = None
        return out

    def tick(self, now):
        """Packets to send now (list of bytes)."""
        if self.phase in TRANSITIONS:
            return self._fast_transition(now)
        problem = self.problem(now)
        if self.phase == "fast" and problem:
            self.phase = "uncertain"
            return self.disarm(problem)
        if self.mode == DISARMED:
            return []
        if self.mode == ARMED:
            fresh_move = (self.last_nonzero is not None and self.cmd_time is not None
                          and now - self.cmd_time <= self.p["cmd_timeout_s"] and self.last_nonzero == self.cmd_time)
            if not fresh_move or problem or (self.phase == "fast" and not self.stationary(now)):
                return []
            out = self._velocity(0.0, 0.0, 0.0) + [P.simple(P.HEARTBEAT), P.simple(P.AUTONOMOUS), P.simple(P.MOVE_MODE)]
            if self.phase == "normal" and self.gear_dirty:
                code = SPEED_GEARS[self.speed_gear]["code"]
                out += [P.simple(code), P.simple(code)]
                self.gear_dirty = False
            self.mode, self.last_heartbeat = CONTROL, now
            return out + self._velocity(*self.limited(*self.cmd))
        # CONTROL
        if problem or self.overspeed(now):
            return self.disarm(problem or "OVERSPEED")
        idle_release = self.p["idle_release_s"]
        if idle_release > 0.0 and (self.last_nonzero is None or now - self.last_nonzero > idle_release):
            return self._release()
        out = []
        if self.last_heartbeat is None or now - self.last_heartbeat >= 1.0 / self.p["heartbeat_rate_hz"]:
            out.append(P.simple(P.HEARTBEAT))
            self.last_heartbeat = now
        if self.cmd_time is not None and now - self.cmd_time <= self.p["cmd_timeout_s"]:
            vx, vy, wz = self.limited(*self.cmd)
        else:
            vx, vy, wz = 0.0, 0.0, 0.0                       # lease expired
        return out + self._velocity(vx, vy, wz)


def yaw_rad(state):
    return math.radians(state.rpy_deg[2])
