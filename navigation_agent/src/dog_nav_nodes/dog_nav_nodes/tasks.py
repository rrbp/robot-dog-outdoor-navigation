"""Navigation task record (manual 4.4) without ROS, so it can be unit-tested.

Times are float seconds of the node clock. Every field set here names its source in a comment;
nothing is guessed: fields without a source stay unset (has_* False).
"""

FINAL_STATES = ("SUCCEEDED", "FAILED", "CANCELED")


def progress_text(edge_name, distance_remaining_m, recoveries):
    """Fixed template (manual 4.4): 正在{edge}，剩余约{distance rounded to 10}米[；已尝试恢复{n}次]."""
    metres = int(round(distance_remaining_m / 10.0)) * 10
    text = f"正在{edge_name}，剩余约{metres}米" if edge_name else f"剩余约{metres}米"
    if recoveries > 0:
        text += f"；已尝试恢复{recoveries}次"
    return text


class TaskRecord:
    def __init__(self, task_id, place_id, place_name, now):
        self.task_id = task_id                  # nav_executive
        self.place_id = place_id                # start_navigation input, checked against places.json
        self.place_name = place_name            # places.json name
        self.state = "ACTIVE"
        self.phase = "PLANNING"
        self.pause_reason = ""
        self.state_since = now
        self.accepted_at = now                  # navigate_to_pose goal accepted
        self.finished_at = None
        self.has_feedback = False
        self.navigation_time_s = 0.0            # feedback.navigation_time
        self.distance_remaining_m = 0.0         # feedback.distance_remaining
        self.eta_s = 0.0                        # feedback.estimated_time_remaining
        self.recoveries = 0                     # feedback.number_of_recoveries
        self.current_edge_id = None             # feedback.current_pose projected on route graph
        self.current_edge_name = ""             # edge metadata.name
        self.has_last_error = False
        self.last_error_code = 0                # action result error_code
        self.last_error_msg = ""                # action result error_msg
        self.failure_reason = ""
        self.cancel_reason = ""                 # internal: why nav_executive canceled the goal
        self.route_edges = []                   # edge ids of the preview_route that preceded the start

    @property
    def is_final(self):
        return self.state in FINAL_STATES

    def _set_state(self, state, now):
        self.state = state
        self.state_since = now

    def pause(self, now, reason):
        self._set_state("PAUSED", now)
        self.pause_reason, self.phase, self.has_feedback = reason, "PAUSED", False

    def rejected(self, now):
        """Goal rejected by Nav2."""
        self._set_state("FAILED", now)
        self.failure_reason = "GOAL_REJECTED"
        self.finished_at = now

    def feedback(self, navigation_time_s, distance_remaining_m, eta_s, recoveries, edge_id, edge_name):
        """Apply one navigate_to_pose feedback; return list of (event_type, detail dict)."""
        events = []
        if self.has_feedback and recoveries > self.recoveries:
            events.append(("recovery", {"task_id": self.task_id, "recoveries": recoveries}))
        if edge_id is not None and edge_id != self.current_edge_id:
            detail = {"task_id": self.task_id, "from_edge_id": self.current_edge_id, "to_edge_id": edge_id}
            if edge_name:
                detail["to_edge_name"] = edge_name
            events.append(("edge_changed", detail))
        self.has_feedback = True
        self.navigation_time_s = navigation_time_s
        self.distance_remaining_m = distance_remaining_m
        self.eta_s = eta_s
        self.recoveries = recoveries
        if edge_id is not None:
            self.current_edge_id = edge_id
            self.current_edge_name = edge_name
        return events

    def finished(self, status, error_code, error_msg, now):
        """status: SUCCEEDED / ABORTED / CANCELED (navigate_to_pose result). Returns task_finished event."""
        # Nav2 copies error codes of earlier, recovered BT steps into the result even on success;
        # report them only when the task did not succeed.
        if error_code and status != "SUCCEEDED":
            self.has_last_error = True
            self.last_error_code = error_code
            self.last_error_msg = error_msg
        if self.cancel_reason in ("LOCALIZATION_LOST", "BASE_FAULT"):
            self._set_state("FAILED", now)
            self.failure_reason = self.cancel_reason
        elif status == "SUCCEEDED":
            self._set_state("SUCCEEDED", now)
        elif status == "CANCELED":
            self._set_state("CANCELED", now)
        else:
            self._set_state("FAILED", now)
            self.failure_reason = "NAV2_ABORTED:" + self.phase
        self.finished_at = now
        detail = {"task_id": self.task_id, "place_id": self.place_id, "state": self.state}
        if self.failure_reason:
            detail["failure_reason"] = self.failure_reason
        if self.has_last_error:
            detail["error_code"] = self.last_error_code
            detail["error_msg"] = self.last_error_msg
        return ("task_finished", detail)

    def fields(self, now):
        """Status-record fields owned by the task (localization, closures, events are added by the node)."""
        end = self.finished_at if self.finished_at is not None else now
        if self.is_final:
            progress = {"SUCCEEDED": "已到达目标。", "CANCELED": "任务已取消。", "FAILED": "导航任务失败。"}[self.state]
        elif self.has_feedback:
            progress = progress_text(self.current_edge_name, self.distance_remaining_m, self.recoveries)
        else:
            progress = {
                "PLANNING": "正在规划，尚未开始跟随路线。",
                "RECOVERING": "正在等待恢复或重新规划。",
                "WAITING_OBSTACLE": "路线受阻，保留当前目标，每 3 秒重试一次。",
                "PAUSED": "已暂停：" + self.pause_reason,
            }.get(self.phase, "等待新的进度反馈。")
        return {
            "task_id": self.task_id, "place_id": self.place_id, "place_name": self.place_name,
            "state": self.state, "state_since": self.state_since,
            "elapsed_s": max(0.0, end - self.accepted_at),
            "has_feedback": self.has_feedback, "navigation_time_s": self.navigation_time_s,
            "distance_remaining_m": self.distance_remaining_m, "eta_s": self.eta_s,
            "recoveries": self.recoveries,
            "has_current_edge": self.current_edge_id is not None,
            "current_edge_id": self.current_edge_id or 0, "current_edge_name": self.current_edge_name,
            "has_last_error": self.has_last_error, "last_error_code": self.last_error_code,
            "last_error_msg": self.last_error_msg, "failure_reason": self.failure_reason,
            "progress_text": progress,
        }
