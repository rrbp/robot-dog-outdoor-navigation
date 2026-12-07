from pathlib import Path
import json,hashlib,shutil
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov17_evening_review_20261117/obstacles';S=O/'scenes'
report='''# 11 月 17 日 17:29 近人拦停与 17:34 转角停车：证据、修改和验证

本轮读取会话 `runs/web_console/fe51e214a10443cb9a8b0e074e13cf2c` 的八段录包、field.log、运行参数、RGB、深度、雷达分类点、持久地形障碍点、两张代价地图、TF、速度指令与底盘状态。时间均为北京时间。所有复算在隔离 ROS_DOMAIN_ID 196 完成，没有发布真实底盘运动命令。

## 1. 17:29：先因近人制动，随后粗全局格阻止绕行

- RGB 的 17:29:04、06 帧显示人在机器人正前方很近，17:29:40 仍有人在前方。
- 17:29:03.942，Collision Monitor 的 FootprintApproach 开始限速；17:29:04.005～04.255，RPP 反复报告 `detected collision ahead`，随后 `Controller patience exceeded`。
- 17:29:06～14，规划器多次报告 `no valid path found`。将录包全局地图、实测位姿和同一目标输入原生规划器，复现相同失败。
- 此时机器狗精确起点身体没有与全局或局部障碍格相交。问题发生在离开起点的动作：全局 30 厘米障碍格占去了本来可以转身和绕开的部分空间。
- 17:29:15.911，底盘状态变成 basic_state=7、ready=false；17:29:16.636 一次重规划已计算出路线，但 16.698 任务因底盘未就绪暂停。
- 17:29:40 的“继续导航”已被接受，但随后七次规划失败，17:29:52.626 任务 FAILED。17:29:58 再说继续，Agent 回复“没有可恢复的暂停任务”。这是失败任务恢复入口的问题，与第一次遇人制动分开处理。

## 2. 17:34：第一次是 TILT，继续后的停车还涉及粗格与路线短段

- 17:33:53.425，实测 pitch=-10.1916°、roll=0.2615°，超过原来 10° 倾斜阈值，桥接从 CONTROL 进入 DISARMED，fault=TILT。
- 17:33:54.064，执行器暂停任务。此刻首先触发的是倾斜判据。
- 17:34:16.298，“继续导航”被接受，重新规划出 3769 点路线。
- 这条旧路线的开头依次是：左原地转向约 0.446 rad、只前进约 0.395 m、再右原地转向约 0.644 rad、进入长直行。17:34:16.6～24.58，定位净位移约 0.197 m，最终指令平均前进速度约 0.066 m/s。159 帧 Collision Monitor 输入输出相同，踏步感来自这些短段和原地转向。
- 17:34:24.578，原路线被全局地图判堵，重新规划失败；17:34:31.423 basic_state=7、ready=false，32.066 任务再次暂停。
- 17:35:23 再继续，仍无法规划，17:35:35.932 报 FAILED:PLANNING。
- 后续 17:36:18.601 与 17:37:51.011 又分别以 pitch=-10.3564°、-10.8179° 触发 TILT。

## 3. 为什么眼前有空间，全局图却规划不出来

运行参数里全局 resolution 写着 0.05，但原生 StaticLayer 收到 0.30 米静态图后把主代价地图调整为 0.30 米。录包确认全局实际分辨率是 0.3000000119 米，局部实际是 0.05000000075 米。

转角的关键格是全局 `(87,381)`。该格在原始静态 PGM 中为空闲。持久地形障碍快照中仅有 3 个点落入此格，坐标范围为：

- X：−1.54336～−1.52553 米；Y：−3.80044～−3.78579 米。
- 整个被标记的 30 厘米格却覆盖 X：−1.81845～−1.51845，Y：−3.80358～−3.50358。

这三个点只占格子角上的很小一段，整格标占据后扩到了身体附近。17:34:24 和 17:35:23，身体与该全局格相交，但与同时间的 5 厘米局部障碍格不相交。取消额外 5 厘米 footprint padding 也无法消除这两个粗格相交，所以本轮没有通过缩小身体解决。

![真实相机帧](scenes/rgb_contact.jpg)

![同一输入不同动态地图精度的对照](resolution_comparison.png)

图中蓝线是原生规划器在离线环境算出的路线，红色是同一实测位姿与身体轮廓。右图保留人体和路沿点，改变的是投影格子的大小。左列给出完整全局地图位置。

## 4. 实现

- 新增 `ResolutionStaticLayer`，让全局地图保持配置的 0.10 米分辨率。原图每个 30 厘米格复制为 3×3 个 10 厘米格，原有静态障碍格归属不变。
- 障碍层和地形层在这张 10 厘米主地图上接收实时点云，人体、路沿不再先扩大成 30 厘米块。
- 局部地图仍为 5 厘米。
- 新 10 厘米 lattice 只改变 grid_resolution 元数据；所有以米为单位的运动轨迹、转弯半径、头向、前进模式均保留。
- 机身轮廓仍为 nav_base 前 0.20、后 0.35、半宽 0.145 米，原 0.05 米 padding 保留；检查用范围为前 0.25、后 0.40、半宽 0.195 米。没有删除路沿点、缩小机身、关闭碰撞检查或新增通行判据。
- 原地图增量更新先更新原图缓存，再细分到导航图。尺寸与数据长度检查保留。

源码：`application/nav2_field_plugins/resolution_static_layer.cpp`、`resolution_static_plugins.xml`、`CMakeLists.txt`；`application/outdoor_navigation/field_profile.py`；`application/config/lite3_forward_only_lattice_10cm.json`。

## 5. 修改前后的实际对照

同一静态图、同一现场点云快照、同一实测位姿、同一中部石柱目标：

| 现场时刻 | 30 厘米原生层复算 | 10 厘米生产安装版原生层复算 |
|---|---|---|
| 17:29:06 | 无路，error 208 | 成功，4892 点 |
| 17:29:40 | 无路，error 208 | 成功，4894 点 |
| 17:34:16 | 返回 3769 点，开头与粗障碍格相交 | 成功，3719 点，身体检查通过 |
| 17:34:24 | 无路，error 208 | 成功，3734 点 |
| 17:35:23 | 无路，error 208 | 成功，3737 点 |

本轮直接运行了真实 StaticLayer、ObstacleLayer、TerrainLayer、InflationLayer 和 ComputePathToPose。安装后的 5 次端到端规划为 0.299～0.360 秒。另测 5 厘米全局图也均成功，10 厘米已恢复上述通路，所需格数是 5 厘米的四分之一。

- 独立 SAT 检查：覆盖精确起点、起点连接、全部转向扫掠、最后目标连接，1 厘米/0.01 rad 密采 **89,840** 个身体姿态，**零碰撞**。
- 五条完整新路线的原生控制器合成底盘闭环：**5/5 到达**，终点误差 0.241～0.244 米，处于原 0.25 米容差内；独立检查 **91,050** 个身体姿态，零碰撞。第 8 号场景起步 0.2 秒有 4 帧 NoValidControl，随后恢复；其余四条无此错误。
- 包含原生 Nav2 行为树、当前控制器、速度平滑和 Collision Monitor 的完整局部绕行：近人案例向前完成 5.020 米、用时 15.24 秒；路沿案例完成 5.018 米、用时 7.19 秒。检查 **3861** 个身体姿态，零碰撞；与真实输入障碍点最近身体间距分别 0.099、0.294 米。通过局部障碍后测试主动取消远端目标。
- 静态图所有 lethal 格严格对应原图 3×3 复制，未新增或删除静态占据；分辨率 float32 带来的整图范围差约 4.37 微米。
- 生产安装版增量更新测试：原图 1 格增加障碍后对应 9 个细格占据，恢复原值后细格占据全部恢复。

证据：`native/results.json` 是直接使用录包全局地图的原生回算；`resolution_ab/results.json` 是同一真实点云的 30/10/5 厘米投影对照；`layer_baseline`、`layer_fine_installed` 是实际 ROS 插件与规划 action 验证；`resolution_ab/independent_sat.json` 是独立身体检查。完整控制闭环结果位于同级 `../tracking/`。

所有图像、地图和点云的原始帧时间、坐标系、录包位置记录在 `scenes/frames.json`；状态与工具时间线为 `timeline.json`，速度统计为 `stop_metrics.json`，关键格来源为 `source_cells.json`。现场过程和重算过程分别记录，没有将重算轨迹描述为已经发生的实机轨迹。
'''
(O/'REPORT.zh.md').write_text(report)
(O/'native_diag/INVALID.md').write_text('This prototype diagnostic had heap cleanup corruption and is excluded from evidence and validation. Original native harness, independently reconstructed layers, planner action tests and SAT checks are used instead. No production code used this prototype.\n')
manifest=json.loads((O/'applied_manifest.json').read_text());manifest['installed_library_sha256']=hashlib.sha256((R/'install/outdoor_nav2_field_plugins/lib/libresolution_static_layer.so').read_bytes()).hexdigest();manifest['production_source_matches_applied']=all(hashlib.sha256((R/p).read_bytes()).hexdigest()==v for p,v in manifest.items()if p.startswith('application/'));manifest['no_hardware_motion']=True;(O/'deployment_verified.json').write_text(json.dumps(manifest,indent=2))
T=R/'tests/nov17_evening_review/obstacles';T.mkdir(parents=True,exist_ok=True)
for p in Path('/tmp').glob('nov17_obstacle_*.py'):shutil.copy2(p,T/p.name)
for p in Path('/tmp').glob('nov17_evening_obstacles_*.py'):shutil.copy2(p,T/p.name)
print(O/'REPORT.zh.md')
