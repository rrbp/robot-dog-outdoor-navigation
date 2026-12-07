"""Compare z>10m AND elevation>30deg cropping against the completed max3/stride4/60k run."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np
import pandas as pd

from compare_iterations import load_run, parse_fields, describe, stats
from compare_sampling import compare_paths, point_counts

BASE = Path(__file__).resolve().parents[1] / 'output/raw_720_20261113'
REF = BASE / 'lio_iter3_streaming'
TRIAL = BASE / 'lio_iter3_stride4_60k_crop_z10_a30'
OUT = BASE / 'height_angle_comparison'
OUT.mkdir(parents=True, exist_ok=True)
LABELS = ['未裁剪：3 次 / 4 取 1 / 60k', '裁剪 z>10 m 且仰角>30°：其余相同']
COLORS = ['#2563a6', '#dc7b1f']
plt.style.use('seaborn-v0_8-whitegrid')
plt.rcParams.update({'font.family': FontProperties(fname='C:/Windows/Fonts/msyh.ttc').get_name(),
                     'axes.unicode_minus':False,'font.size':10,'axes.titlesize':12,'legend.fontsize':9})
ref, trial = load_run(REF), load_run(TRIAL)
raw = trial['summary']['replay']
rows = []
for line in (TRIAL/'lio.log').read_text(encoding='utf-8',errors='replace').splitlines():
    if '[LIO_CROP]' in line:
        stamp, fields = parse_fields(line)
        rows.append(dict(source_ns=stamp, **fields))
crop = pd.DataFrame(rows)
crop['t']=(crop.source_ns-raw['source_start_ns'])/1e9
crop['removed_percent']=100*crop.removed/crop.before
f = trial['frames'].merge(crop.drop(columns=['t']).rename(columns={
    'before':'crop_before','kept':'crop_kept','removed':'crop_removed'}),on='source_ns',validate='one_to_one')
assert len(f)==len(trial['frames'])
np.testing.assert_array_equal(f.input, f.crop_kept)
f['timed_with_crop_imu_ms']=f.total_ms+f.crop_ms+f.imu_ms
meta,pairs,p,q,initial,shape = compare_paths(ref['odom'],trial['odom'])
before = ref['frames'][['source_ns','input']].merge(f[['source_ns','crop_before']],on='source_ns')
result = dict(
    reference=describe(ref,3),trial=describe(trial,3),paths=meta,
    reference_points=point_counts(ref),trial_points=point_counts(trial),
    crop=dict(scans_including_initialization=len(crop),mapped_scans=len(f),
              removed_weighted_percent=float(100*f.crop_removed.sum()/f.crop_before.sum()),
              values={col:stats(f[col]) for col in ['crop_before','crop_kept','crop_removed',
                       'removed_percent','crop_ms','imu_ms','timed_with_crop_imu_ms']},
              reference_input_comparison=dict(exact_log_stamps=len(before),
                  different_pre_crop_counts=int((before.input!=before.crop_before).sum())),
              timer_scope='crop+IMU+handleLIO excludes callbacks, synchronization wait and logging between timers'),
    windows=[],
    notes=['No ground truth; trajectory differences are not absolute accuracy errors.',
           'Crop executes after native scan-time/IMU synchronization, before IMU deskew; retained source point times and order are unchanged.',
           'Stride4, 60k, max3, IMU500, LRU60000, 0.5m cap and native gates unchanged.',
           'Production crop remains disabled; test-only YAML enables this setting.',
           'A pre-existing model is resident on the board. Background load differs from the historical reference; this is a single-run comparison.'])
for lo,hi in [(0,30),(185,215),(480,512),(670,721)]:
    a=ref['frames'].query('@lo <= t <= @hi'); b=f.query('@lo <= t <= @hi')
    result['windows'].append(dict(source_s=[lo,hi],
        reference={c:stats(a[c]) for c in ['total_ms','icp_ms','map_ms','input','kept','age_ms']},
        trial={c:stats(b[c]) for c in ['total_ms','icp_ms','map_ms','input','kept','age_ms','crop_ms','imu_ms','removed_percent']}))
crop.to_csv(OUT/'crop_scans.csv',index=False)
f.to_csv(OUT/'trial_frames.csv',index=False)
ref['frames'].to_csv(OUT/'reference_frames.csv',index=False)
pairs.to_csv(OUT/'paired_paths.csv',index=False)
(OUT/'comparison.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')

fig,axes=plt.subplots(2,2,figsize=(13,10),layout='constrained')
for xyz,label,color in zip((p,q),LABELS,COLORS):
    axes[0,0].plot(xyz[:,0],xyz[:,1],label=label,color=color,lw=1.2,alpha=.85)
    axes[1,0].plot(pairs.t,xyz[:,2]-xyz[0,2],label=label,color=color,lw=1.2)
axes[0,0].set(title='原始 XY：未进行整条轨迹配准',xlabel='X / m',ylabel='Y / m')
axes[0,1].plot(p[:,0],p[:,1],color=COLORS[0],lw=1.2,label=LABELS[0])
axes[0,1].plot(shape[:,0],shape[:,1],color=COLORS[1],lw=1.2,alpha=.85,label='裁剪组：仅为比较形状进行平面配准')
axes[0,1].set(title=f"形状对比：旋转 {meta['shape_only_fit']['yaw_correction_deg']:.2f}° + XY 平移，无缩放",xlabel='X / m',ylabel='Y / m')
for ax in axes[0]:ax.axis('equal')
axes[1,0].set(title='Z 高度：相对各自起点，没有高度拟合',xlabel='源时间 / s',ylabel='Z / m')
axes[1,1].plot(pairs.t,pairs.initial_aligned_z_difference_m,color=COLORS[1],label='裁剪组 − 未裁剪组')
axes[1,1].axhline(0,color='grey',ls='--',lw=.7)
axes[1,1].set(title='高度差：两组都不是真值',xlabel='源时间 / s',ylabel='ΔZ / m')
for ax in axes.flat:ax.legend(fontsize=8)
fig.savefig(OUT/'trajectories.png',dpi=170);plt.close(fig)

fig,axes=plt.subplots(3,2,figsize=(14,11),sharex=True,layout='constrained')
for run,label,color in zip((ref,trial),LABELS,COLORS):
    frame=run['frames']; resource=run['lio']
    axes[0,0].plot(frame.t,frame.total_ms,color=color,lw=.7,label=label,alpha=.8)
    axes[0,1].plot(frame.t,frame.age_ms,color=color,lw=.7,label=label,alpha=.8)
    axes[1,0].plot(resource.t,resource.cpu_percent_one_core,color=color,lw=.7,label=label)
    axes[1,1].plot(resource.t,resource.rss_mib,color=color,lw=.7,label=label)
    axes[2,0].plot(frame.t,frame.kept,color=color,lw=.7,label=label)
    axes[2,1].plot(frame.t,frame.leaf,color=color,lw=.7,label=label)
axes[0,0].axhline(50,color='grey',ls='--',lw=.8)
axes[0,0].set(title='handleLIO：不含入口、裁剪及 IMU 去畸变',ylabel='每帧耗时 / ms')
axes[0,1].set(title='位姿 source age：包含计算与传输等待',ylabel='age / ms')
axes[1,0].set(title='FAST 进程 CPU（100% = 一核）',ylabel='CPU / %')
axes[1,1].set(title='FAST 进程常驻内存',ylabel='RSS / MiB')
axes[2,0].set(title='实际参与匹配的空间降采样点数',ylabel='点 / 帧',xlabel='源时间 / s')
axes[2,1].set(title='动态空间格子大小（上限不变）',ylabel='边长 / m',xlabel='源时间 / s')
for ax in axes.flat:ax.legend(fontsize=8);ax.set_xlim(0,725)
fig.savefig(OUT/'performance.png',dpi=170);plt.close(fig)

fig,axes=plt.subplots(3,1,figsize=(13,9),sharex=True,layout='constrained')
axes[0].plot(f.t,f.crop_before,color=COLORS[0],lw=.7,label='4 取 1 + 原生盲区过滤后，裁剪前')
axes[0].plot(f.t,f.crop_kept,color=COLORS[1],lw=.7,label='高度和角度裁剪后，空间降采样前')
axes[0].set(title='本次裁剪实际删除的点',ylabel='点 / 帧');axes[0].legend()
axes[1].plot(f.t,f.removed_percent,color=COLORS[1],lw=.8)
axes[1].set(ylabel='删除比例 / %')
axes[2].plot(f.t,f.crop_ms,color='#15916f',lw=.8,label='筛选自身')
axes[2].plot(f.t,f.imu_ms,color=COLORS[0],lw=.8,label='IMU 处理 + 去畸变')
axes[2].set(ylabel='耗时 / ms',xlabel='源时间 / s');axes[2].legend()
fig.savefig(OUT/'crop_effect.png',dpi=170);plt.close(fig)

# The two previously requested raw SDK frames illustrate the exact joint predicate.
fig,axes=plt.subplots(2,2,figsize=(14,8),sharex=True,sharey=True,layout='constrained')
selection=[]
for row,sec in enumerate([200,500]):
    cloud=np.load(BASE/f'angle_frames/cloud_{sec}s.npy')
    xyz=np.column_stack([-cloud['y'],cloud['x'],cloud['z']]).astype(float)
    x,y,z=xyz.T
    valid=(xyz*xyz).sum(axis=1)>=.25
    cut=(z>10)&(z*z>np.tan(np.deg2rad(30))**2*(x*x+y*y))
    displayed=valid&(np.hypot(x,y)<=35)
    kept=displayed&~cut; removed=displayed&cut
    axes[row,0].scatter(x[kept],z[kept],s=.6,c=COLORS[0],alpha=.65,linewidths=0,label='保留')
    axes[row,0].scatter(x[removed],z[removed],s=.6,c=COLORS[1],alpha=.65,linewidths=0,label='删除：z>10 m 且仰角>30°')
    axes[row,1].scatter(x[kept],z[kept],s=.6,c=COLORS[0],alpha=.65,linewidths=0)
    axes[row,0].set_title(f'{sec} s 裁剪前：按保留 / 删除着色')
    axes[row,1].set_title(f'{sec} s 裁剪后：没有额外 stride 或体素降采样')
    for ax in axes[row]:
        ax.scatter([0],[0],c='black',marker='*',s=50)
        ax.axhline(10,c='grey',ls='--',lw=.8)
        ax.set(xlim=(-35,35),ylim=(-3,25),xlabel='X / m（前后）',ylabel='Z / m（相对雷达）')
        ax.set_aspect('equal',adjustable='box')
    axes[row,0].legend(fontsize=8)
    selected=valid&(np.arange(len(cloud))%4==0)
    selection.append(dict(source_target_s=sec,after_stride4=int(selected.sum()),
                          removed=int((selected&cut).sum()),kept=int((selected&~cut).sum())))
fig.suptitle('空间裁剪示意：同时满足两个条件才删点；此图是原始单帧侧视，不是 LIO 地图',fontsize=14)
fig.savefig(OUT/'crop_clouds.png',dpi=170);plt.close(fig)
(OUT/'sample_selection.json').write_text(json.dumps(selection,indent=2)+'\n',encoding='utf-8')
print(OUT/'comparison.json')
