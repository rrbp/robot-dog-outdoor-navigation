from pathlib import Path
import json,hashlib,os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib import font_manager
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov16_current_recheck_20261117/planner';results=json.loads((O/'native_results.json').read_text());checks=json.loads((O/'independent_checks.json').read_text())
old=np.load(O/'afternoon17/plan0.npy');now=np.loadtxt(O/'afternoon17_plan0_current.path');closed=np.loadtxt(O/'afternoon17_plan0_current_without_direct.path')
exact={'shape_recorded':list(old.shape),'shape_without_new_direct':list(closed[:,:3].shape),'max_abs_diff':float(abs(old-closed[:,:3]).max())}
source={'installed_library':str(R/'install/nav2_smac_planner/lib/libnav2_smac_planner_lattice.so'),'native_fixture':str(O/'build/planner_native')}
source={k:{'path':v,'sha256':hashlib.sha256(Path(v).read_bytes()).hexdigest()}for k,v in source.items()}
summary={'recorded_reproduction_17':exact,'current_path_count':len(checks['dense_current_paths']),'independent_sample_count':sum(x['samples']for x in checks['dense_current_paths']),'independent_collision_samples':sum(x['collisions']for x in checks['dense_current_paths']),'start_occupied_still_present':bool(checks['morning_start']['current_body_collisions']),'source':source,'comparisons':results[:15]}
(O/'summary.json').write_text(json.dumps(summary,indent=2))
g=np.load(O/'afternoon17/plan0_grid.npy');m=json.loads((O/'afternoon17/plan0_map.json').read_text());r=m['resolution'];ox,oy=m['origin'];c=np.zeros_like(g);c[g==255]=1;c[g==254]=2;c[(g>0)&(g<254)]=3
fontfile='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
font_manager.fontManager.addfont(fontfile)
plt.rcParams.update({'font.family':font_manager.FontProperties(fname=fontfile).get_name(),'axes.unicode_minus':False,'font.size':13})
fig,(ax,bx)=plt.subplots(1,2,figsize=(14,8),gridspec_kw={'width_ratios':[1.25,1]})
for a in [ax,bx]:
 a.imshow(c,origin='lower',extent=[ox,ox+g.shape[1]*r,oy,oy+g.shape[0]*r],cmap=ListedColormap(['white','#c7cacf','#33383f','#dceafa']),vmin=0,vmax=3,interpolation='nearest')
 a.plot(old[:,0],old[:,1],'--',color='#d08100',lw=2.2,label='11.16 录包中的规划路线')
 a.plot(now[:,0],now[:,1],color='#078672',lw=2.3,label='当前算法：同地图、起终点')
 a.scatter(old[0,0],old[0,1],c='#bb3650',s=50,zorder=4)
 a.set_aspect('equal');a.set_xlabel('地图 X / 米');a.set_ylabel('地图 Y / 米');a.grid(alpha=.2)
ax.set_title('完整全局代价地图');ax.legend(loc='upper right',fontsize=10);ax.scatter(old[-1,0],old[-1,1],marker='*',s=160,c='#982b80');ax.annotate('目标',(old[-1,0]+3,old[-1,1]))
bx.set_xlim(-9,2);bx.set_ylim(-28,-4);bx.set_title('起步路段放大');bx.text(-8.5,-25,'前 10 米地图 X 变化\n原路线：4.09 米\n当前：0.63 米',bbox=dict(facecolor='white',alpha=.92,edgecolor='#ccc'),fontsize=12)
fig.suptitle('11.16 16:57 真实地图的规划对照',fontsize=21)
fig.text(.5,.025,'两条线均为规划路线；当前位置及目标沿用录包。当前新路线通过完整身体检查。',ha='center',fontsize=12)
fig.tight_layout(rect=[0,.06,1,.94]);fig.savefig(O/'planner17_comparison.png',dpi=150);plt.close(fig)
text='''# 11.16 历史地图：当前原生全局规划复核

生产代码只读。本次在 ROS 域 196 使用当前已安装的 Smac Lattice 原生规划器，输入 11.16 的真实全局代价地图及录包规划起终点；没有启动底盘、发运动指令或修改配置。

## 代表场景结果

| 数据窗口 | 当时录包路线 | 当前原生规划 | 检查结果 |
|---|---|---|---|
| 16:57 第一次规划 | 前10米向X增大移动4.0875米；全长87.4713米 | 前10米X变化0.6309米；全长85.0501米 | 完整直线连接通过，移动中不再先拐向路边；起终点原地转到要求朝向 |
| 16:57 第二次规划 | 前10米X变化4.0875米；全长87.4709米 | 前10米X变化0.6311米；全长85.0498米 | 同样改善 |
| 13:14 首次规划 | 首段原本直行；全长64.3687米 | 沿目标方向直连，全长62.9670米 | 首段原本没有横切，不把这一段计为“横切减少”；整体路线减少后段弯曲 |
| 13:14 后续两次规划 | 全长64.3649、54.8578米 | 全长62.9710、52.8447米 | 均可用完整直连 |
| 11:21:54.931 起点拒绝 | 录包工具返回PATH_FAILED_205，无/plan | 真实TF起点与当前身体仍碰同一占据格(273,420) | 此次拒绝仍应保留，不计为改善 |

五条当前路线原生25毫米/0.02弧度稠密检查均零碰撞；另按1厘米/0.01弧度独立矩形与占据格相交检查共57,042个姿态，碰撞为0。检查包含路径第一个原始精确位姿、第一段连接的全部插值、原地转向扫掠和最终目标，并非只检查整数栅格搜索节点。

## 如何验证比较对应同一算法输入

16:57 首条录包有2966个规划姿态。使用当前代码但关闭新增完整直连，保持当前前向格点搜索，2966个点与录包路线逐点复现；最大坐标/朝向数值差记录在summary.json。这说明该场景当前路线减少横切，确实来自本次完整连接策略，而非换了起点或地图。

原地图中0～253的代价先还原为非占据格，再按当前0.10米膨胀、同一身体重新计算代价；254障碍和255未知格全部保留。13/17时身体尺寸和当前相同。起点使用当时/plan的第一个姿态；最近真实TF相对其差异约毫米量级、朝向差13时1.15°/17时2.40°，这是当时格点规划表示的离散朝向。

13点原始路线与“仅关闭新增直连”结果并不完全相同，前向格点文件此前也有调整，因此13点仅报告整套当前方法与录包的比较，不把全部差异都归给今天的单项修改。

## 11:21 起点检查的证据与范围

地图采样11:21:54.782，查询对应TF位姿(54.5674,7.8109,-0.10378)。旧含padding身体为前后0.41米/半宽0.27米，当前为前0.25米、后0.40米、半宽0.195米，两者均与同一254占据格相交。工具日志只保留地点名和拒绝码，没有当时完整目标位姿。因此该场景采用目标无关的起点身体检查。

native_results.json中晨间两条诊断probe使用了当前semantic目标值，已明确标记historical_goal_known=false、not_used_for_effectiveness=true，不进入导航成功或改善统计。该诊断还出现规划器取整起点可返回前几采样身体相交的路线：旧身体原生CHECK为13个稠密碰撞/11个切向碰撞、输出路径5个姿态碰撞；当前身体为11/11、输出路径4个姿态碰撞。这是实际得到的诊断输出；这些路线不能通过完整身体路径校验，未计为可用路线。

## 会话索引

metadata共识别11点6包、13:14一包、16:57一包，见session_inventory.json。21点包未写出metadata.yaml，另按MCAP footer恢复：21:17:31.721～21:32:37.913，68个文件中65个具有完整footer，完整文件记录459,349条消息。见session21_footer_inventory.json；没有把不完整文件记成完整数据。

## 文件

- native_results.json：每张地图、起点、终点、native stdout、路径指标。
- independent_checks.json：独立身体检查和11:21同格碰撞结果。
- summary.json：当前安装库/测试程序SHA及17点录包路线复现误差。
- afternoon13/、afternoon17/、morning_occupied/：从录包提取的TF、事件、路径、地图及时间戳。
- planner17_comparison.png：完整地图与起步放大的规划路线对照。

![17点规划对照](planner17_comparison.png)
'''
(O/'REPORT.zh.md').write_text(text);os.sync();print(json.dumps({k:v for k,v in summary.items()if k!='comparisons'},indent=2))
