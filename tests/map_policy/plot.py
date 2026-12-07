"""Render retained CSV evidence only; no ROS connection or replay."""
import csv
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).parents[1] / 'output/map_policy'
fig, axes = plt.subplots(3, 2, figsize=(15, 12), constrained_layout=True)
for mode, color in zip(('baseline','voxel1','lru'), ('#2368ae','#c06432','#26804d')):
    folder = ROOT / mode
    odom = list(csv.DictReader((folder/'odom.csv').open()))
    frames = list(csv.DictReader((folder/'frames.csv').open()))
    process = list(csv.DictReader((folder/'process.csv').open()))
    stamp = np.array([float(r['stamp']) for r in frames]); t=stamp-stamp[0]
    axes[0,0].plot([float(r['x']) for r in odom],[float(r['y']) for r in odom],color=color,label=mode.replace('lru60000','LRU60000').replace('lru','LRU86800'),lw=1)
    os = np.array([int(r['source_ns']) for r in odom],dtype=np.int64)
    axes[0,1].plot((os-os[0])/1e9,[float(r['z']) for r in odom],color=color,label=mode.replace('lru60000','LRU60000').replace('lru','LRU86800'),lw=1)
    axes[1,0].plot(t,[float(r['total_ms']) for r in frames],color=color,label=mode.replace('lru60000','LRU60000').replace('lru','LRU86800'),lw=.7,alpha=.8)
    cleanup = np.array([float(r['cleanup_ms']) for r in frames])
    axes[1,1].plot(t,cleanup,color=color,label=mode.replace('lru60000','LRU60000').replace('lru','LRU86800'),lw=.8)
    axes[2,0].plot(t,[float(r['roots_after']) for r in frames],color=color,label=mode.replace('lru60000','LRU60000').replace('lru','LRU86800'),lw=1)
    wall=np.array([int(r['wall_ns']) for r in process],dtype=np.int64)
    axes[2,1].plot((wall-wall[0])/1e9,[float(r['rss_kib'])/1024 for r in process],color=color,label=mode.replace('lru60000','LRU60000').replace('lru','LRU86800'),lw=1)
axes[0,0].set_aspect('equal',adjustable='datalim')
axes[1,0].axhline(100,color='black',ls=':',lw=1)
titles=('Uncorrected LIO trajectories (not truth)','Vertical trajectory vs source time','handleLIO total duration','Map cleanup long tail','Retained root voxels after cleanup','LIO PID resident memory')
xlabels=('X (m)','Source seconds from first odom','Source seconds from first frame','Source seconds from first frame','Source seconds from first frame','Wall seconds from first process sample')
ylabels=('Y (m)','Z (m)','Milliseconds','Milliseconds','Root count','RSS (MiB)')
for ax,title,x,y in zip(axes.flat,titles,xlabels,ylabels):
    ax.set(title=title,xlabel=x,ylabel=y); ax.grid(alpha=.25); ax.legend(fontsize=8)
fig.savefig(ROOT/'comparison.png',dpi=180)
plt.close(fig)

fig, axes = plt.subplots(1,2,figsize=(12,4.5),constrained_layout=True)
for mode,color in zip(('baseline','voxel1','lru'),('#2368ae','#c06432','#26804d')):
    frames=list(csv.DictReader((ROOT/mode/'frames.csv').open()))
    active=[float(r['cleanup_ms']) for r in frames if (r['mode']=='spatial' and float(r['visited'])>0) or (r['mode']=='lru' and float(r['erased'])>0)]
    for ax,values in ((axes[0],active),(axes[1],[float(r['total_ms']) for r in frames])):
        x=np.sort(values); survival=(len(x)-np.arange(len(x)))/len(x)
        ax.step(x,survival,where='post',color=color,label=mode.replace('lru60000','LRU60000').replace('lru','LRU86800')+' (n='+str(len(x))+')')
axes[0].set(title='Active-only cleanup survival tail',xlabel='Cleanup milliseconds (log scale)',ylabel='Fraction at or above duration')
axes[1].set(title='All-frame handleLIO survival tail',xlabel='Total milliseconds (log scale)',ylabel='Fraction at or above duration')
for ax in axes:
    ax.set_xscale('log');ax.set_yscale('log');ax.grid(alpha=.25);ax.legend(fontsize=8)
fig.savefig(ROOT/'cleanup_tail.png',dpi=180)
plt.close(fig)

fig, axes = plt.subplots(2,1,figsize=(12,6),sharex=True,constrained_layout=True)
for mode,color in zip(('voxel1','lru'),('#c06432','#26804d')):
    rows=list(csv.DictReader((ROOT/(mode+'_pose_differences.csv')).open()))
    source=np.array([int(r['source_ns']) for r in rows],dtype=np.int64);t=(source-source[0])/1e9
    axes[0].plot(t,[float(r['xy_m']) for r in rows],color=color,label=mode.replace('lru60000','LRU60000').replace('lru','LRU86800')+' vs baseline',lw=1)
    axes[1].plot(t,[float(r['dz_m']) for r in rows],color=color,label=mode.replace('lru60000','LRU60000').replace('lru','LRU86800')+' minus baseline',lw=1)
axes[0].set(title='Exact-source-stamp trajectory disagreement (not truth error)',ylabel='XY distance (m)')
axes[1].set(xlabel='Source seconds from first common odom',ylabel='Signed delta Z (m)')
for ax in axes:ax.grid(alpha=.25);ax.legend(fontsize=8)
fig.savefig(ROOT/'pose_differences.png',dpi=180)
plt.close(fig)
