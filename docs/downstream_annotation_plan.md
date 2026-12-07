# 下游地图对接与人工标注方案（2026-11-08 研究记录）

> 本页记录当时的 route 接入方案与源码约束。当前入口支持基于 NavFn 的栅格路线，网页可单独保存到达姿态；定位状态和地图协议以[接口](../api.md)与[地图包](map_package.md)为准。

日期：2026-11-08。范围：只读源码与既有证据研究；本次没有部署、改代码、调用ROS、写数据库、测试、回放、传感器运行或运动。随后基础annotation-only入口已实现并安装，支持点/多边形命名、XY拖动、保存及重载；操作见[manual_annotation_editor.md](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/docs/manual_annotation_editor.md)，尚未GUI运行验收。随后又部署独立[8769浏览器编辑器](http://10.162.254.63:8769/)，共用YAML；[网页操作说明](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/docs/web_annotation_editor.md)支持命名/拖动/保存/重载，无需ROS，已启动且HTTP读取正常，未做交互写入验收。2026-11-09已将正式地图/定位库/标记迁入maps/lite3_480s_b，新增不可执行的semantic_places.json及生产NavFn入口；用户明确到达点和朝向稍后人工指定。保存格式与当前交付见[map_package.md](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/docs/map_package.md)。本文其余yaw、可执行places与路网转换器仍未实现，下面研究阶段建议不是已部署功能。

## 1. 先分清三个不同的东西

**最新静态规划证据（2026-11-08）**：已复用现有下游Nav2/NavFn，将正式0.3m图与用户“下坡/校门”标注送入`ComputePathToPose`。原配置与禁止Unknown对照均成功，返回相同194.324m路线，原生约7ms。未启动控制/底盘；这只验证栅格规划阶段，下面所述`places.json`/`route_graph.geojson`与executive `ComputeRoute`缺口仍存在。[路线图与统一报告](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/route_preview/REPORT.md)明确临时区域中心终点及全部验收边界。

1. **导航底图**回答“哪些格子曾得到地面支持，哪些是障碍或未知”。正式产物已有：`maps/lite3_480s_b/nav_grid.yaml`、PGM和`map_meta.yaml`，版本`lite3_480s_b_e3a44588fb_3c68bec704`，0.3m，563×583。36,684个Free格与历史位置的四邻域连通不包含机器人尺寸、门宽或现场安全验收。
2. **地点标注**回答“这块区域叫图书馆，门在哪里，到门外哪个位置停下、朝哪边”。区域中心可以在建筑墙内；所以建筑边界与到达姿态必须分开保存。
3. **道路网络**回答“哪些人工认可的通道互相连接”。它不是RTAB位姿图：视觉回环连接的是两次观察，不保证中间存在可走直线。已有历史轨迹也只是路网草稿的参考，不能直接把相邻采样点全当成已验收道路。

```text
占据底图：Free / Occupied / Unknown
                 ↑ 人工对照图像、现场知识和几何
地点：建筑区域 ── 门外到达点+朝向 ── 路网接入节点 ── 人工认可的通道
                 ↑ 不把建筑中心当目标      ↑ 非RTAB节点ID
```

## 2. 当前真实接口与证据边界

### 2.1 建图/定位端已经提供

| 接口 | 数据、坐标、时间 | 下游应如何理解 |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid`，map，0/100/-1，分辨率和原点来自正式YAML | 地图消息无地图版本字段；不要用header时间代替版本；版本由同包meta绑定 |
| TF | RTAB独占map→odom；FAST独占odom→base_link | 同一源时刻组合出机器人在正式地图中的位置；不得再让底盘桥发布同一TF |
| `/odom` | `nav_msgs/Odometry`；完整转发`/lio/odom`，保留header、child frame、速度、协方差及源戳 | 不是地图坐标位姿，也不是转发节点的完成时间 |
| `/localization/pose` | `PoseWithCovarianceStamped`；完整转发RTAB原生pose | 不改frame/stamp/covariance；既有证据是原样转发，不是独立精度保证 |
| `/localization/status` | `dog_nav_interfaces/LocalizationStatus`；stamp、state、score | OK/NO_MATCH为原生事件，score 1/0不是成功概率；不带map_version |
| `/localization/state` | `std_msgs/String` JSON；map_version、source_stamp_ns、event及原生接受信息 | 诊断与版本关联；transient-local会保留最后事件，不表示最后事件仍新鲜 |
| 文件`map_meta.yaml` | nav_grid、source_database、固定图、外参、配置及来源指纹 | 坐标版本的文件入口；当前hash是来源，不因不匹配拒绝启动 |

源码：[localization_state.py:19](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/outdoor_navigation/localization_state.py:19)，输出创建29–38行，源事件40–71行，pose/odom原样转发77–93行；[saved_map_localization.launch.py:19](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/launch/saved_map_localization.launch.py:19)按meta加载地图、数据库及版本。

**这已修正旧盘点中的状态“类型/话题未接通”缺口，但没有自动解决状态语义。** 下游若把一条NO_MATCH当成必须立即停机的LOST，或把最后OK永远当可用，均没有正确使用当前接口。下游如何判断数据新鲜、何时允许运动属于其独立运行契约，本任务不新增门控或安全状态机。首次原生loop>0之后set→原生update启用proximity是定位内部已有逻辑，不要求下游再次控制。

**已实测**：同录制Reg0三窗口72/72pose、751/751odom原样有序，核心proximity实际应用。**未验收**：正式Reg2、完整FAST链、独立逆向重访成功率、现场导航。不能把已有relay实验扩大成后四项成立。

### 2.2 navigation_agent已有代码期待什么

当前源码已由主任务于2026-11-08通过只读SFTP取得，位于`tests/output/saved_map_inventory/current_source/navigation_agent/`；已直接阅读当前map_package.py、nav_executive.py、LocalizationStatus.msg。样例包内容/配置指向仍引用2026-11-06只读盘点，不能声称实时运行配置与历史快照一致。

**这些附加文件是当前定制navigation_agent的依赖，不是所有导航系统都要求路网与地点表。** 标准栅格导航通常可用地图、TF/里程计与目标姿态工作；本任务不替它实现目标接口，也不要求所有下游都采用route_graph。

板端根目录`/home/zhaolab/outdoor_navigation/navigation_agent`：

| 文件/接口 | 既有用途 | 与正式图接入差距 |
|---|---|---|
| `src/dog_nav_map/dog_nav_map/map_package.py:76`（76–155） | 加载meta、栅格、route_graph、places并验证引用/可走格 | 没有RTAB DB、annotations.yaml或semantic_surfaces导入器；正式meta不能仅因同名就假定符合该加载器全部字段 |
| `src/dog_nav_nodes/dog_nav_nodes/place_registry.py:23`（23–85） | 地点结构、find_place/get_place_info | 搜名称/别名，不是视觉或点云检索 |
| `src/dog_nav_nodes/dog_nav_nodes/textmatch.py:16` | 精确、别名、字符串模糊匹配 | 六类语义概率不会自动变成“图书馆” |
| `src/dog_nav_nodes/dog_nav_nodes/nav_executive.py:172`（172–229） | 路图切换并发布active_map供地点表重载 | 不能推断该函数也热加载map_server底图；整包切换需统一版本 |
| 同文件323–407 | 道路搜索、preview_route等已有调用逻辑 | 本任务不调用、不扩展目标或agent接口 |
| `tools/make_sample_map.py:1` | 从Nav2 depot仿真样例手工生成地图/地点 | sample-v1/v2不是实测480秒地图 |

2026-11-06保存配置中，map_root为`navigation_agent/maps/sample`，current→sample-v2；v2有12节点、24有向边、5地点（东/西门、图书馆、食堂、看台），栅格5cm。正式图30cm，当前只具备底图、定位与meta，**缺少真实`route_graph.geojson`、`places.json`及完整下游包schema对齐**。不能把样例坐标换个版本名就接到真实场地。现有NavFn/MPPI/CollisionMonitor代码存在不等于实测地图已被消费或实机走通。

当前源码确认加载器要求meta的`frame_id: map`（不是建图meta已有的`frame: map`），且meta、route_graph、places三个map_version一致。节点/边ID需在0..65535且互不复用，边端点和地点approach_node_id必须存在，approach_pose落在Free格。该校验没有审核整条边的身体净空，所以“包校验通过”仍不等于通道安全。

**当前状态消费存在实质语义不匹配：**消息常量/注释只列OK、DEGRADED、LOST；字符串虽能传NO_MATCH，但不符合原约定。nav_executive.py:255只记录消息到达时刻；281行用到达年龄判断fresh（默认2s），不读源stamp/score。285行仅对LOST累计持续（默认5s）触发活动任务取消；NO_MATCH本身、以及断流后得到的UNKNOWN，都不会触发这条LOST取消。新任务457行要求loc_state==OK。因此新链可以出现“新任务拒绝、已有任务却不因该状态分支取消”的差异。这里需要下游维护者先决定事件/健康两种概念的契约；本研究不擅自把NO_MATCH改成LOST，不恢复mapping门控、不加置信度或TTL算法。

源码证据：[map_package.py:112](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/saved_map_inventory/current_source/navigation_agent/src/dog_nav_map/dog_nav_map/map_package.py:112)、[nav_executive.py:255](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/saved_map_inventory/current_source/navigation_agent/src/dog_nav_nodes/dog_nav_nodes/nav_executive.py:255)、[LocalizationStatus.msg:1](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/saved_map_inventory/current_source/navigation_agent/src/dog_nav_interfaces/msg/LocalizationStatus.msg:1)。map_server切换、TF发布权与odom配置仍需核对bringup，不得调用ROS服务或getMap重新优化。

## 3. 现有人工标注工具具体能做什么

[annotations.py:19](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/outdoor_navigation/annotations.py:19)已有：

- 参数annotation_name/type、map_version、output_directory、input_file；输入文件可恢复标注。以name为字典键；同名finish会替换旧条目，没有独立稳定ID。
- RViz PublishPoint发`/clicked_point`，程序按点击顺序累加XYZ；**没有坐标变换，操作者必须使用map Fixed Frame**。不是在任意frame点了再自动转到map。
- `/annotations/finish`结束当前点/多边形；polygon显示时自动闭合。`save`写YAML，`delete`按当前name删除，`clear_draft`丢弃当前未完成点列。拖动InteractiveMarker可改既有/草稿顶点；保存必须显式调用。
- 画线、文字和可移动球；并没有完整地点表单、别名编辑、朝向箭头、路网边连接、单位换算或导出places/route_graph功能。type为point也没有代码限制只能点一个点，操作者需按工具约定使用。
- `/annotations/label_keyframe`调用`/rtabmap/rtabmap/set_label`，请求包含参数rtab_node_id与当前annotation_name。**它写RTAB节点标签，与任意点/多边形坐标无绑定**。不应在只读冻结图标注工作流中调用；本次也没有调用。

[RViz mapping.rviz](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/rviz/mapping.rviz:1)已有MarkerArray、InteractiveMarkers、PublishPoint；[saved_global.rviz:8](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/rviz/saved_global.rviz:8)是map视图，但尚非完整编辑入口。已有网页能俯视、选择显示点读XYZ，是查看器，不会保存地点或道路。

**证据**：192秒地图有接口示例point/polygon，另一个RTAB节点被赋名；300/480冻结标注均为空。`tests/exercise_annotations.py`证明的是程序化接口使用，不证明完整RViz人工拖点流程已验收。正式3807节点dense45地图尚无已完成的场地地点库证据。

### 3.1 从当前标注到下游字段，不可省略的差别

| 当前YAML | 下游已用字段 | 最小补充/转换（建议） |
|---|---|---|
| name | name | 保留；另填place_id作为稳定身份，改名不能改ID |
| polygon vertices: XYZ | area_polygon: XY | 在同一map取XY；区域是描述用途，不自动转成障碍或导航目标 |
| point vertices: XYZ | approach_pose: x,y,yaw | 选门外位置并额外指定朝向；单个点无法恢复yaw |
| 无 | aliases/category/description | 简单表单或人工编辑小JSON/YAML，不让模型猜名称 |
| 无 | approach_node_id | 指向新路网节点，非RTAB关键帧ID；需人工选择/建立连接 |
| map_version | 同包版本 | meta、places、route_graph和底图同时绑定，不能只改字符串冒充迁移 |
| 无 | 路网Point/边 | 复用既有GeoJSON schema，不另建一套图协议 |

用户称region_polygon/access_pose的概念，对应当前快照源码字段实际叫**area_polygon/approach_pose**；除非新板端源码已改名，不能在输出文件中自造同义字段。路线节点properties有id/frame/metadata，边有id/startid/endid/overridable/metadata；metadata包含name/class/length_m/slope_max_deg/width_min_m。路长可从折线计算，但坡度/宽度不能无证据填成安全值；具体必填项先按加载器核对。

## 4. 最低复杂度的人工流程：先完成一处，再批量

推荐复用RViz现有标注节点，首版用小型人工编辑的地点属性文件与转换脚本，不新建Web GIS/通用标注框架。以下是**建议作业步骤，不是本次已执行命令**。

1. **固定工作版本。** 选正式dense45 meta，记录map_version、底图与优化图指纹，建立独立标注输出目录。只读地图/DB，标注只写sidecar文件。先不把标注写回RTAB，不运行mapping或freeze_map重新生成地图。
2. **显示准确底图。** 独立无机器人运动的编辑环境里，由map_server加载正式nav_grid.yaml；RViz Fixed Frame=map、俯视XY、显示`/map`。再叠加同一3807节点固定图的历史轨迹/地面作为辨认参考。不要把旧466节点网页地图叠到新图，只因它们都叫map。现有saved-map发布者可作基础，但其旧冻结输入需明确改为当前同图数据，不能直接沿用旧默认。
3. **画建筑/地点区域。** 启动annotations节点时显式给当前版本、输入/输出路径；在界面外用参数设置当前名称/type=polygon，PublishPoint按边界顺序点选，finish后拖球修正，save。点选基于底图/同图点云可见面；建筑边界未知处不要假装补全。区域外形用作命名，不修改占据底图。
4. **选门外到达姿态。** 在同一图选机器人应停的地面位置P，再选“面向门”的方向点Q；建议新增小适配器计算`yaw=atan2(Qy-Py,Qx-Px)`。也可首版人工把yaw填入属性文件，避免先做复杂面板。yaw=0朝map +X，π/2朝+Y；单位弧度。P必须位于人工认可且有足够身体/腿部余量的地方，不是建筑中心、门槛上或仅一个Free像素。
5. **绘制小路网。** 先在门外P附近建route节点，再在岔路、转弯和长通道处分段放节点，用连续点列标出每条通道；可暂用现有annotation顶点采集作草稿，但它不区分有向边，也没有已有导出器。首版人工编辑小GeoJSON或增加薄转换脚本，把节点ID与边端点显式关联。双向可行才录两条有向边；禁止把未知区直线、回环边或照片相似性直接当通道。
6. **填地点属性。** 为同一地点填place_id、name、aliases、category、description、area_polygon、approach_pose、approach_node_id。区域可粗于门外到达点；门口朝向需要更细的人工复核。30cm地图不能支撑厘米级到达精度声明。
7. **只交付可审阅包。** 薄转换脚本输出places.json和route_graph.geojson，不写DB、不重算图、不改占据底图。把区域、到达箭头、路网ID/方向重新显示在同一底图上，由操作者逐项确认，再交给既有加载器。以后需要运行校验或静态预览，另行获得授权；本次未运行它们。

这套作业首批只标一个真实地点与通往它的一段通道，核对版本、XY、朝向和ID链完整后再扩展。现有网页适合远程共同看图和讨论名称；若以后必须让非ROS用户全程在浏览器操作，再在它上面加最小编辑/导出功能，当前不必另起框架。

## 5. 地图变更后怎样维护标注

仅仅把map_version改成新名字不会移动坐标。[freeze_map.py:19](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/scripts/freeze_map.py:19)只改版本字符串并复制顶点；annotations.py不订阅图优化，也没有node-local锚点。

- **同一固定图，仅底图重栅格/参数变更：** 几何XY可保留，但版本与来源需更新；重新检查到达点及整条路网在新底图的位置。旧Free变成新Occupied时不能沿用旧可走结论。
- **整图只发生一个已知刚体变换：** 对区域、路网折线、到达位置一起应用同一变换，朝向一并旋转；重新审阅。只移地点不移路网会制造错接。
- **回环优化使不同片区发生不同改动：** 不存在一套全局平移/yaw能修好所有标注。最低复杂度做法是保留旧版只读，在新版底图叠加旧标注，人工逐处校正，再生成新包。
- **可选将来增强：** 每个顶点保存参考RTAB节点i与局部坐标`p_i=T_old_i^-1 p_old`，新版以`p_new=T_new_i p_i`产生迁移候选。朝向也需按参考旋转迁移。这只是候选：建筑面、路中心或跨节点大多边形不必随某一机器人姿态刚性运动；节点消失、重建地图或不同采集要重新关联，始终人工复核。不要把“绑定节点”宣传成自动正确。

为标注单独保留revision，并记录base_map_version、固定图/底图来源指纹。重优化后的地图、路网、地点一次性交付；不要在运行中分别切current、路图和map_server，造成版本混搭。现有下游地图切换是否同时重载底图需重新核对源码，不能从active_map话题猜测。

## 6. 建议阶段与真正需要改的文件

| 阶段 | 最小交付 | 文件（尚未修改） |
|---|---|---|
| A：完成契约决策与补充只读核对 | 当前schema/状态源码已取得；补查launch与版本切换 | 板端map_package.py、place_registry.py、nav_executive.py、消息定义和bringup launch；只读 |
| B：离线人工编辑入口（已部署） | 优先8769浏览器页面，正式图+独立YAML；不启动ROS/FAST/RTAB/底盘，已HTTP读取，未交互写入验收 | serve_annotation_editor.py + annotation_editor.html；现有annotation_editor.launch.py/RViz为替代入口；不改变定位launch |
| C：补齐到达点和路网 | P/Q朝向采集、稳定ID与属性文件、sidecar输出 | 最小扩展annotations.py或独立薄采集脚本；新增一个annotations→places/route_graph转换脚本，复用下游现有格式，不新增agent API |
| D：静态审阅与交付 | 同图叠加预览、版本统一的完整地图包 | 新的真实地图包目录；明确区分建图meta与下游包meta字段；适配bringup配置读取新包，不改sample伪装真实数据 |
| E：另案运行验收 | 获授权后再作加载/定位/导航验收 | 本文不部署，不自动运行验证或测试；动态障碍、运动、agent目标接口不在本任务内 |

尚需明确：下游对NO_MATCH事件与旧LOST健康等级的契约决策（已确认现有代码不相容）；地图切换是否重载map_server；底盘桥TF默认值；当前view入口能否加载dense45同图点云/轨迹；人工地点名称/门口实况；机器人实际安全余量。**本轮不应为缺失信息捏造路宽、通行坡度、真实地点坐标或成功率。**

## 7. 证据入口

- 当前地图/定位契约：[global_navigation.md](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/docs/global_navigation.md)。
- 人工标注实现：[annotations.py:19](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/application/outdoor_navigation/annotations.py:19)（参数/接口19–37，顶点/持久化40–67，节点标签83–88，显示90–127）。
- 历史下游盘点与源码hash：[annotation_navigation_inventory.json](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/saved_map_inventory/annotation_navigation_inventory.json)。
- 查看器能力：[visualization.md](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/docs/visualization.md)。该页旧冻结图不自动等于当前dense45正式图。
- 当前定位复测：[heldout_localization/REPORT.md](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/heldout_localization/REPORT.md)。

旧`saved_map_structure.md`的§7“尚无状态桥”与§8“下一步生成导航格”是历史描述：现在已有桥和正式导航格；其关于标注无自动优化跟随、地点/路网缺失、sample不是实测场地的结论仍适用。本文不修改该旧文，主报告应统一更新避免矛盾。
