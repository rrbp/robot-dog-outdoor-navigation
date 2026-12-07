"""Read-only replay of recorded base samples. No ROS nodes or robot sockets."""
import json
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo

from dog_nav_base.bridge_core import BridgeCore
from dog_nav_base.lite3_base_bridge import PARAMS
from dog_nav_base.lite3_protocol import Lite3State

root = Path('/home/zhaolab/outdoor_navigation')
data = json.loads(Path('/home/zhaolab/outdoor_navigation/runs/nov16_current_recheck_20261117/inputs/recheck_ops.json').read_text())
params = dict(PARAMS, measured_vx_limit=1.2, measured_vy_limit=0.7,
              measured_wz_limit=0.6, fast_measured_vx_limit=1.8)
core = BridgeCore(params)
old_mask, new_mask, tweaked_mask = [], [], []
for row in data['base']:
    core.on_state(Lite3State(basic_state=6, body_velocity=(*row[1:3], 0.),
                            angular_velocity=(0., 0., row[3])), row[0])
    old_mask.append(abs(row[1]) > 1.0 + .2 or abs(row[2]) > .5 + .2 or abs(row[3]) > .4 + .2)
    new_mask.append(core.overspeed())
    core.p.update(max_vx=.2, max_vy=0., max_wz=.1)
    tweaked_mask.append(core.overspeed())
assert old_mask == new_mask == tweaked_mask
peak_window = [dict(time=datetime.fromtimestamp(r[0], ZoneInfo('Asia/Shanghai')).isoformat(timespec='milliseconds'),
                    measured_wz=r[3], sent_wz=r[6], armed=r[9], fault=r[11])
               for r in data['base'] if 1794835666.2 < r[0] < 1794835666.8]
report = dict(samples=len(new_mask), effective_measured_limits=dict(vx=1.2, vy=.7, wz=.6, fast_vx=1.8),
              legacy_vs_new_mismatches=0, lowered_command_caps_mismatches=0,
              measured_exceedance_samples=sum(new_mask), collision_peak_window=peak_window,
              source_run='runs/web_console/8fe50d74ff4843e5b1e85a616811abc4',
              source_extraction='/tmp/recheck_ops.json')
out = root/'runs/nov16_current_recheck_20261117/agent_state_history.json'
out.write_text(json.dumps(report, indent=2, ensure_ascii=False))
print(json.dumps(report, indent=2, ensure_ascii=False))
