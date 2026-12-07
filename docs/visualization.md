# 保存地图分层查看

**需要编辑人工标注时，使用独立的[8769网页标注入口](http://10.162.254.63:8769/)**，直接加载当前正式0.3m导航图；点/多边形命名、拖动、保存与重载见[操作说明](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/docs/web_annotation_editor.md)。下述8768页面仍是冻结地图的只读三维查看器，不承担标注编辑。

如果先想知道“文件里实际存了什么，以及如何接入寻路与人工地名”，请读[历史冻结地图文件解读](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/docs/saved_map_structure.md)。本页侧重查看入口，不把高度或位姿连线当成可通行地图。

原生补洞插件的最新离线效果见[480秒补洞对照图](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/terrain_inpainting/comparison.png)与[统一报告](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/terrain_inpainting/REPORT.md)。该派生层未替换本页网页的原始高度，也未改动实时配置。

Windows 浏览器打开 **http://10.162.254.63:8768/**。首页按录制分别进入独立地图，服务只提供 `maps/browser_index/` 内的派生 HTML/清单，不启动传感器、建图或机器人控制。

当前已发布原有192秒、新300秒与新480秒结果，三个入口分别指向各自冻结地图。原有地图文件保持不变。服务是普通静态进程，未设置开机自启；当前进程记录在 `logs/map_viewer.pid`，访问日志在 `logs/map_viewer.log`。

## 保存结果与实际显示范围

| 录制 / 冻结目录 | 优化关键帧 | 有效无向图边：顺序 / 视觉 / 空间近邻 | RGB-D语义表面点 | RTAB地面点 | 原生全局有效格 | 最后局部高度 / 语义有效格 |
|---|---:|---:|---:|---:|---:|---:|
| 原有192秒 `rtab_full192_frozen_v3` | 160 | 159 / 1 / 72 | 2,619,822 | 78,865 | 7,890 | 23,606 / 6,649 |
| 新300秒 `lite3_300s_frozen` | 285 | 284 / 0 / 0 | 2,481,025 | 443,111 | 20,809 | 65,919 / 21,873 |
| 新480秒 `lite3_480s_frozen` | 466 | 465 / 21 / 1 | 4,030,583 | 617,541 | 37,379 | 48,005 / 14,392 |

图边先保留两端都有最终优化位姿的约束，再按无向端点和类型去重。480秒运行的Info记录有21次视觉接受与20次空间近邻接受；冻结图实际只有1条空间近邻边。300秒Info没有视觉/近邻接受；数据库虽然另有7行type1记录，但端点不在最终有效图中，不能称为此次视觉回环成功。运行接受次数与SQLite原始Link行数都不能直接当最终边数。

两份新图都以0.5倍速离线回放。300秒LIO连续覆盖源scan28–2996，480秒覆盖22–4794，均无初始化后漏圈/重复；各自后两圈超出最后IMU的时间支撑，保留原输入但没有补造IMU。局部末图时间分别为1793846936.8950474、1793847668.0475833秒，均和对应最后LIO输出相同。300秒采用以前段UTC为锚的连续回放时轴，不能将修复后的后段时间称为原始UTC。原生全局格图消息的header时间为0，不能把它当作采集时间；它的来源是暂停后按最终优化图导出的地面观测。

新录制的时钟旁路恢复与数据边界见 `tests/output/recording_timing/REPORT.md`，正式运行结果见 `logs/new_recordings/REPORT.md`。相机光学外参仍是明确的test-only候选，地图不能用于物理标定、户外精度或跨次定位效果验收。局部variance未包含完整LIO位姿不确定性传播。

## 每一层实际是什么

先在「全局map」查看RGB-D可见表面和青色关键帧轨迹。拖动旋转、滚轮缩放、Shift或右键拖动平移；「俯视XY」使x向右、y向上，参考格间隔1米。单击已显示点可读其XYZ和图层数值。关闭其它表面层，可分别检查地面点或格图；图线绘制在表面上方只是为了看清连接。

| 页面入口 | 保存来源 | 坐标与含义 |
|---|---|---|
| RGB-D可见表面 | `semantic_surfaces.npz` | `map`；各关键帧观测的可见表面，经最终优化位姿重摆放。按高度、最大概率类别或六类概率着色；不是完整LiDAR地图。 |
| RTAB地面分类点 | `global_ground.pcd` | `map`；RTAB分类为地面的观测点，分类可能有误。 |
| 原生全局格图 | `global_elevation_bag/` | `map`；grid_map_pcl生成的0.10米格图。未知保持空白，网页显示全部有效格，不采用`simplified_terrain.npz`中位数对照图。 |
| 轨迹 / 图约束 | `semantic_keyframes/optimized_poses.json`、数据库Node/Link | 青色type0为顺序里程计约束，橙色type1为视觉回环，紫色type2为空间近邻约束。它们不是可行走路线。 |
| 局部odom | 对应运行的`final_local_map/` | LIO连续里程计坐标，16×16米、0.05米格，最后保存的滚动窗口。与全局map分开展示，不套用单位变换。 |
| 坡度 / 相邻格高度差 | 对应原生保存高度，经现有`derive_layers` | 坡度需中心及x/y两侧四格有效，网页显示度、接口保存弧度；高度差是有效四邻格最大绝对高度差，单位米。缺少支撑的格保持未知。 |
| 六类语义 | 表面点六项概率、局部格图六层概率 | road / sidewalk / building / vegetation / terrain / other；最大概率类别只取最大项。局部是近表面筛选后的融合概率，不等同于可通行判断。 |
| 已保存标注 | `annotations.yaml` | `map`；旧192秒的`interface_test_*`是接口示例。新录制保持空标注，不沿用旧测试标签。 |

全局map经过RTAB回环优化，局部odom保持LIO连续坐标；两者是同一录制的不同产品，并非同一坐标系、同一覆盖范围的两份地图。全局地面/语义使用同一最终图，局部图没有因全局回环而重摆放。

## 网页文件与重新导出

每个冻结目录的`browser/index.html`为完整内嵌数据的WebGL页面，无CDN依赖，复制到Windows后可直接打开。旁边的`manifest.json`记录图层数量、字段、坐标、时间、数据库SHA256和抽样步长。RGB-D表面按原数组固定步长抽样至约12万点；地面点和有效格不抽样。原地图与概率不变。

首页源码为`application/viewer/maps.html`。专用服务目录`maps/browser_index/`只包含首页及各冻结`browser/`中的`index.html`和`manifest.json`副本，不暴露数据库、原录制或工程根目录。副本与冻结browser原文件的SHA256逐项核对。

例如重新导出480秒网页：

```bash
cd /home/zhaolab/outdoor_navigation
FROZEN_MAP="$PWD/maps/lite3_480s_frozen" \
MAP_LOCAL="$PWD/tests/output/lite3_480s_run/final_local_map" \
bash application/scripts/export_saved_viewer.sh
```

此命令只读取已保存的GridMap bag、SQLite和NumPy文件，不运行建图或模型。导出后将该`browser/`的两个文件复制到同名`maps/browser_index/<地图版本>/`，并按实际结果更新首页；未完成地图不开放链接。

前台启动静态服务：

```bash
cd /home/zhaolab/outdoor_navigation
bash application/scripts/serve_saved_map.sh
```

服务绑定`0.0.0.0:8768`，仅静态GET/HEAD。已有进程运行时无需再启动；停止前台进程用Ctrl-C。计算板重启或Wi-Fi地址改变后，按当前可达地址和上述脚本恢复入口。

## RViz与原生数据库查看

RViz脚本使用独立ROS域86，仅发布保存数据。选择全局/局部时编辑`view_saved_rviz.sh`顶部`VIEW=global`或`local`，分别使用`map`或`odom`。通过和网页导出相同的环境变量选择地图：

```bash
cd /home/zhaolab/outdoor_navigation
FROZEN_MAP="$PWD/maps/lite3_480s_frozen" \
MAP_LOCAL="$PWD/tests/output/lite3_480s_run/final_local_map" \
bash application/scripts/view_saved_rviz.sh
```

GridMap的Height Layer保持`elevation`，Color Layer可切换`slope_rad`、`neighbor_height_difference`或局部六类概率。RViz坡度仍是弧度。未知格不填零；发布使用reliable/transient-local，后启动RViz也能读取保存消息。

原生DatabaseViewer入口为`application/scripts/view_database.sh`；先将顶部`SOURCE`改为目标冻结数据库。脚本复制到`maps/database_view_session/rtabmap.db`后再打开，避免GUI的编辑操作改动冻结原件。Graph可查看约束，3D Map可查看完整原生观测，逐关键帧可检查RGB、深度和扫描。两个原生GUI入口尚未在本轮启动验收。
