# 当前导航地图的离线人工标注

**优先使用[浏览器标注](http://10.162.254.63:8769/)**，不需要ROS或远程桌面；[网页操作说明](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/docs/web_annotation_editor.md)支持同样的点、多边形、命名、拖动、保存与重载，与下述RViz方式共用YAML。不要同时编辑同一文件。以下保留为RViz替代入口。

2026-11-08：源码已同步算力板，应用包构建安装成功（exit 0）。2026-11-09默认input/output已统一到maps/lite3_480s_b/annotations，保存同时更新同包semantic_places.json。本轮未自动启动ROS、RViz或传感器，未进行GUI操作验收；下述为实际入口和操作方法，不是已录制的UI测试结果。

## 1. 范围和文件

独立入口只启动map_server、其生命周期管理、annotations和RViz。默认加载当前正式0.3m导航图及map_version，不启动FAST、RTAB、局部高程、导航规划器、传感器或底盘。标注是独立图层，不修改PGM、数据库、地图优化图或可通行状态。

- 入口：`application/launch/annotation_editor.launch.py`。
- RViz配置：`application/rviz/annotation_editor.rviz`，Fixed Frame=map、俯视XY；初始视图中心接近当前地图中心(-1,-54)m。
- 默认meta：`maps/lite3_480s_b/map_meta.yaml`。
- 保存文件：`/home/zhaolab/outdoor_navigation/maps/lite3_480s_b/annotations/annotations.yaml`。
- 新点和拖动后的顶点z=0；原`/clicked_point`三维输入功能保留，但此编辑配置使用专用平面话题。

当前只做点、多边形名称、拖动、保存与重新加载；不含yaw、路网、places.json或目标导航。现有RTAB关键帧标签服务不属于本次操作，不要调用`/annotations/label_keyframe`。

## 2. 在图形桌面启动

在算力板的图形桌面终端运行，例如已有NoMachine虚拟桌面；普通SSH没有图形DISPLAY时不会出现RViz窗口。本任务不更改桌面/显示服务。

两个终端都先执行：

```bash
cd /home/zhaolab/outdoor_navigation
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1
```

第一个终端启动：

```bash
ros2 launch outdoor_navigation annotation_editor.launch.py
```

默认input_file指向正式地图包的既有annotations.yaml，启动即加载四项真实标记；明确传input_file:=""才新建空会话，空会话保存会覆盖输出，勿误用。

第二个终端留作命名/完成/保存。RViz显示底图、橙色顶点、名称和边界；先放大到需要标注的局部，全园区视图下15cm顶点球会很小。滚轮缩放，必要时选择Move Camera平移。

## 3. 新建点和多边形

### 命名一个点

第二个终端设置下一条标注的名字和类型：

```bash
ros2 param set /annotations annotation_name '东门'
ros2 param set /annotations annotation_type point
```

在RViz工具栏选择 **2D Goal Pose**，在点的位置按下左键、稍作拖动后松开；一次动作增加一个顶点。方向被忽略，仅采用按下时的XY位置。这里的工具发送`/annotations/ground_point`，**不是导航的/goal_pose，不会让机器人行动**。然后完成：

```bash
ros2 service call /annotations/finish std_srvs/srv/Trigger '{}'
```

点完成后会显示名字。`finish`只提交到内存，不写文件。

### 命名一个多边形

```bash
ros2 param set /annotations annotation_name 'A楼'
ros2 param set /annotations annotation_type polygon
```

按边界顺序添加至少三个顶点。每个顶点都选择2D Goal Pose后按下、短拖、松开；如果工具自动返回Interact，就再次选择2D Goal Pose。最后执行：

```bash
ros2 service call /annotations/finish std_srvs/srv/Trigger '{}'
```

完成时边界自动闭合，不必最后再重复点击起点。建筑区域允许覆盖障碍颜色，它只是名称标注，不把建筑变成可通行区域。

名称/类型参数作用于下一次finish，不会自动重命名已经完成的对象。**同名finish会替换内存中的同名标注**，本版不增加重名拦截或备份。

## 4. 拖动、清草稿与保存

切换RViz的 **Interact** 工具，拖动橙色顶点球。草稿和已完成对象都可拖；编辑入口将移动限定在XY平面。

画错但还没finish，可清空当前草稿（不删除已完成对象）：

```bash
ros2 service call /annotations/clear_draft std_srvs/srv/Trigger '{}'
```

删除已完成对象时，先把annotation_name设为要删除的名字，再调用delete：

```bash
ros2 param set /annotations annotation_name '东门'
ros2 service call /annotations/delete std_srvs/srv/Trigger '{}'
```

完成全部编辑后保存：

```bash
ros2 service call /annotations/save std_srvs/srv/Trigger '{}'
```

响应给出保存路径。save覆盖当前输出文件，保存的是所有已完成对象；**尚未finish的草稿不保存**。拖动或删除后也需再次save。退出不会自动保存。

YAML记录frame=map、units=m、map_version和annotations，每项包含name/type/vertices/map_version。没有虚构到达朝向或路网节点。

## 5. 重新加载并继续编辑

先save，再在第一个终端Ctrl+C关闭该编辑会话，然后用同环境重开：

```bash
ros2 launch outdoor_navigation annotation_editor.launch.py \
  input_file:=/home/zhaolab/outdoor_navigation/maps/lite3_480s_b/annotations/annotations.yaml
```

已保存名称、点和多边形将从文件加载，之后仍可拖动和保存到同一默认文件。没有另加reload服务或自动文件探测。

若加载其他目录的文件并希望原处续存，要同时传输出目录：

```bash
ros2 launch outdoor_navigation annotation_editor.launch.py \
  input_file:=/home/zhaolab/outdoor_navigation/annotations/custom/annotations.yaml \
  output_directory:=/home/zhaolab/outdoor_navigation/annotations/custom
```

input_file决定读哪里，output_directory决定save写哪里，两者互相独立。

## 6. 可选启动参数和边界

- `rviz:=false`仅启动底图和标注节点，可在同域同机另开RViz加载本配置；不会变成导航。
- `map_meta:=绝对路径`选择别的正式地图；标注应使用同一坐标版本，版本变化不会自动移动旧顶点，初始视图可能需手动调整。
- `annotation_name:=名字 annotation_type:=point或polygon`可设置初始名称和类型。
- 原生平面拾取基于RViz的SetGoal/XY投影，不依赖OccupancyGrid是否支持3D拾取；独立话题避免误发导航目标。

本次没有自动进行GUI/服务验收、没有创建示例地点数据或覆盖人工文件。实际首次试用时，应观察地图是否显示、点选/拖动是否符合预期，再显式保存。
