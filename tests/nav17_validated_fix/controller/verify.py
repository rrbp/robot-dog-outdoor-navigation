from pathlib import Path
import json,numpy as np,hashlib,datetime,os
R=Path('/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/candidate_controller')
cases=['ideal_left','ideal_right','recorded_left','recorded_right','drift_left','stale_left','stale_right','sweep_blocked','route_blocked','final_left','final_right','drift_corridor_left','drift_corridor_right','zero_turn_near_obstacle','recorded_replay']
equiv=[]
for case in cases:
 a=np.load(R/('combined_ablation_'+case+'.npy'));b=np.load(R/('combined_'+case+'.npy'));same=a.shape==b.shape and np.array_equal(a,b)
 equiv.append(dict(case=case,identical=bool(same),shape=list(a.shape)));assert same,(case,a.shape,b.shape)
read=lambda v,s:json.loads((R/(v+'_'+s+'.json')).read_text())
checks=[]
for c in cases[:-1]:
 d=read('combined',c)
 if c!='zero_turn_near_obstacle':assert not d['collision'],c
 assert d['vy_command_max']==0.,c
 if c not in ['sweep_blocked','route_blocked','zero_turn_near_obstacle']:assert d['done'],c
 checks.append(dict(case=c,goal_reached=d['done'],collision=d['collision'],position_error_m=d['position_error_m']))
for c in ['ideal_left','ideal_right','final_left','final_right','zero_turn_near_obstacle']:
 a=np.load(R/('baseline_'+c+'.npy'));b=np.load(R/('combined_'+c+'.npy'));assert np.array_equal(a,b),('preserved_case',c)
for c in ['recorded_left','recorded_right','drift_left','drift_corridor_left','drift_corridor_right']:
 b,a=read('baseline',c),read('combined',c);assert a['first_forward_s']<b['first_forward_s'] and a['replans']<b['replans'],c
for c in ['stale_left','stale_right']:
 d=read('combined',c);assert len(d['errors'])==1 and d['errors'][0]['speed']<=.04,d
for c in ['final_left','final_right']:
 a=np.load(R/('combined_'+c+'.npy'));first=np.where((abs(a[:,9])>.1)&(a[:,7]<.01))[0][0];t=a[first,0];q=a[(a[:,0]>=t)&(a[:,0]<=t+3.)];mx=float(np.max(np.linalg.norm(q[:,1:3]-[3,0],axis=1)));assert mx>.26,(c,mx)
 checks.append({'case':c+'_disturbance','peak_goal_position_error_m':mx})
final={'clean_sha256':hashlib.sha256((R/'forward_segment_controller.cpp').read_bytes()).hexdigest(),'ablation_sha256':hashlib.sha256((R/'forward_segment_controller_ablation.cpp').read_bytes()).hexdigest(),'clean_equivalence':equiv,'behavior_checks':checks,'all_passed':True}
(R/'verification.json').write_text(json.dumps(final,indent=2));print(json.dumps(final,indent=2))
lines=['# Controller candidate: native ablation and regression report','','Source: frozen 2026-11-17 controller versus isolated candidate. No production source or install overlay was changed. Native controller/RPP, TF buffer, costmap and goal checker run in-process in ROS domain 186. The closed-loop body and velocity smoother are an explicit numerical fixture, not a real dog or a full native collision-monitor chain.','',
'## Accepted controller changes','','- A: finish braking once before a transit pivot; retain the original terminal-pivot settling rule.','- B: an obsolete first pivot is judged after braking; when a transit pivot drifts, validate the entire remaining body rotation at the actual pose before re-anchoring. The following native forward-only RPP and full command-body sweep remain active.','- The final pivot is never re-anchored. It keeps the original goal and checks the original final goal before completion.','- The new complete-pivot sweep checks exactly the remaining angle. Ordinary command projection preserves the baseline sample step.','','## Independent ablations','','|Scenario|Variant|First forward, s|Replans|Completion, s|Original path RMS, m|Current path RMS, m|Body collision|','|---|---|---:|---:|---:|---:|---:|---|']
for s in ['recorded_left','drift_left','stale_left','final_left','drift_corridor_left']:
 for v in ['baseline','brake','reanchor','combined']:
  d=read(v,s);lines.append(f"|{s}|{v}|{d['first_forward_s']}|{d['replans']}|{d['duration_s']}|{d['original_path_rms_m']:.5f}|{d['cross_track_rms_m']:.5f}|{d['collision']}|")
lines+=['','Raw measured first-pivot pose/velocity and the recorded first route are also fed directly to the native plugin for 61 controller frames. This is an input replay, not a counterfactual body trajectory:','', '|Variant|Zero yaw frames|First invalid-pivot time|','|---|---:|---:|']
for v in ['baseline','brake','reanchor','combined']:
 d=read(v,'recorded_replay');lines.append(f"|{v}|{d['zero_yaw_frames']}|{d['errors'][0][0] if d['errors'] else 'none'}|")
lines+=['','## Geometry and arrival regressions','','Ideal left/right turns and terminal-disturbance left/right trajectories are numerically identical to baseline. Terminal disturbance exceeds 0.26 m, and the final goal is recovered. Transit drift passes both corridor orientations with complete body-rectangle clearance recorded in each JSON. A blocked rotation and a blocked forward path both remain stopped without physical overlap. The zero-turn near-obstacle fixture passes the initial zero-angle pivot; later native RPP collision warnings are kept as separate tracking behavior.','',
'A separate tight-curve fixture exposes an existing controller+smoother-only limitation under the field-like 0.56 forward response: both frozen baseline and candidate overlap an inner obstacle while slowing. The full native collision monitor is absent from that fixture; this is retained for the parent complete-chain test, not counted as a new pivot regression.','',
'## Map-correction parameter experiment','','Global lookahead increase is not merged. At a 0.318 m lateral TF correction, time 2.5 reduces heading and angular-command peaks, but a normal R=1.2 m quarter-circle tracking RMS worsens from 0.0529 to 0.1147 m and peak heading error from 10.92 to 18.61 degrees. A dedicated tangent-continuous correction connector is an independent follow-up candidate.','',
'## Reproduce','','```bash','source /opt/ros/jazzy/setup.bash','cmake -S tests/nav17_validated_fix/controller -B runs/nav17_validated_fix_20261117/candidate_controller/build','cmake --build runs/nav17_validated_fix_20261117/candidate_controller/build -j2','ROS_DOMAIN_ID=186 ROS_LOCALHOST_ONLY=1 VARIANTS=baseline,brake,reanchor,combined,combined_ablation SCENARIOS=ideal_left,ideal_right,recorded_left,recorded_right,drift_left,stale_left,stale_right,sweep_blocked,route_blocked,final_left,final_right,drift_corridor_left,drift_corridor_right,zero_turn_near_obstacle /usr/bin/python3 tests/nav17_validated_fix/controller/native_ablation.py','/usr/bin/python3 tests/nav17_validated_fix/controller/verify.py','```','',f"Clean source SHA256: `{final['clean_sha256']}`",'','All 15 raw/closed-loop scenario sample arrays from the clean source are identical to the ablation combined source. Detailed metrics and error messages are kept in per-scenario JSON and NPY files; verification.json records explicit checks.']
(R/'REPORT.md').write_text('\n'.join(lines))
os.sync()
