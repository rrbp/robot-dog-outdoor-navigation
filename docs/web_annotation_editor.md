# 浏览器地图标注

## 打开与使用

在能访问算力板内网的电脑浏览器中打开 **[地图标注页面](http://10.162.254.63:8769/)**。浏览器电脑不需要ROS、RViz或远程桌面。

页面直接加载当前正式0.3m可通行性地图，版本为`lite3_480s_b_e3a44588fb_3c68bec704`。底图白色为Free、黑色为Occupied、灰色为Unknown；标注是叠加图层，不改变格子的通行状态。

1. **标点**：填写名称，选“点”，点击地图，再点“完成”。
2. **标区域**：填写名称，选“区域”，按边界顺序点击顶点，再点“完成”；系统自动闭合，不必重复起点。
3. **调整**：选列表中的对象，或在“移动编辑”模式下点击顶点/边线；拖动顶点修改位置。填写新名字后点“修改名称”。
4. **保存**：点“保存到磁盘”，看到保存数量和路径后即写入算力板。仅“完成”的对象保存，草稿不保存；退出页面不会自动保存。
5. **继续编辑**：下次打开会自动读已保存文件；“从磁盘重载”重新读取文件并丢弃当前未保存修改。

滚轮围绕鼠标缩放，拖动空白处平移，“全图”恢复总览。“新建”、切换工具或列表选择对象会清除未完成草稿。已完成对象可删除，删除后仍需保存才写入文件。同名完成会替换同名对象，重命名为已有名称也会替换该对象。

## 文件与坐标

- 地图入口：`/home/zhaolab/outdoor_navigation/maps/lite3_480s_b/map_meta.yaml`，关联正式PGM；页面不是旧8768三维冻结地图查看器。
- 人工标记源文件：`/home/zhaolab/outdoor_navigation/maps/lite3_480s_b/annotations/annotations.yaml`，与RViz编辑器共用。
- YAML包含`frame: map`、`units: m`、`map_version`和`annotations`；每项为`name/type/vertices/map_version`。`type`为`point`或`polygon`，顶点为米制`[x,y,z]`。
- 页面按PGM的左上行序与地图原点/yaw进行坐标转换。新建和拖动顶点为XY平面、Z=0；未编辑的已加载顶点保留完整XYZ。
- 保存采用同目录临时文件原子替换，无备份；版本元信息采用当前地图版本。不自动移动旧地图版本的标注。保存后更新同包semantic_places.json，GET /api/places也按最新标记导出；它不是可执行places.json。

**不要同时使用多个浏览器或RViz修改同一文件：没有协同合并，最后一次保存覆盖全文件。** 页面只提供名称与几何，不生成yaw、门外到达点、`places.json`或路网，也不发布导航目标。

## 服务管理

服务源码为`application/scripts/serve_annotation_editor.py`，页面为`application/viewer/annotation_editor.html`。使用系统Python标准库和已有PyYAML，不需要ROS、安装前端依赖或重新构建应用包。

2026-11-09经用户许可重启8769服务，采用正式地图包并增加GET /api/places语义目录，记录位于`logs/annotation_editor_web.pid`和`logs/annotation_editor_web.log`。没有配置开机自启；下次重启板子后需手动启动。在没有本服务运行时执行：

```bash
cd /home/zhaolab/outdoor_navigation
nohup /usr/bin/python3 -u application/scripts/serve_annotation_editor.py \
  > logs/annotation_editor_web.log 2>&1 < /dev/null &
echo $! > logs/annotation_editor_web.pid
```

停止前先查看PID和对应命令，确认是本服务，再发送普通终止信号：

```bash
cd /home/zhaolab/outdoor_navigation
ps -p "$(cat logs/annotation_editor_web.pid)" -o pid,args
kill "$(cat logs/annotation_editor_web.pid)"
```

服务绑定`0.0.0.0:8769`，**无鉴权，仅供受信内网使用；任何能访问该端口的人均可读写标注。不要映射到公网。** 本次没有修改防火墙、8768服务或系统服务，也没有启动ROS、定位、传感器、规划器或底盘。

### 端口占用与连接阻塞

启动时报`Address already in use`表示8769已有监听服务，不应重复启动。可用`ss -ltnp 'sport = :8769'`查看所属进程。

2026-11-09曾观察到原标注进程39751仍监听，但本机HTTP请求等待8秒超时；已接入连接没有新请求数据，其余连接排队。这与单线程`HTTPServer`等待浏览器预建连接的已知行为一致，不能仅凭端口占用判断是其他程序冲突。[Python官方说明](https://docs.python.org/3.12/library/http.server.html#http.server.ThreadingHTTPServer)明确说明了此问题。

现已改用原生`ThreadingHTTPServer`：每个连接独立处理，不新增进程、重试或数据门控。标注保存与`GET /api/places`的目录导出共用一把文件写入锁，避免固定临时文件竞争；读取网络请求和发送响应均在锁外。该锁不协调外部RViz写入，仍应避免同时编辑。

仅8769服务已重启。用户授权的复查保持一个空闲TCP连接，并从Windows读取`/`、`/api/map`、`/api/annotations`、`/map.pgm`，四项均HTTP200，总请求各自耗时约75–1564ms（含网络及传输）。四处标注、PGM、map_meta的SHA256均未改变；未调用保存接口、未做GUI交互验收。紧凑记录：`logs/annotation_http_fix.json`。

## 已观察范围

已从当前Windows电脑读取页面、地图API、PGM及标注API，均返回HTTP200。部署时标注为空；随后用户自行保存了“下坡”“曹东楼入口”“校门”“上坡”4项，已从固定YAML/API读到其真实坐标，并用于[现有下游静态求路](E:/github_repo/RobotDog_3D_reconstruction/assets/cache/outdoor_navigation/tests/output/route_preview/REPORT.md)。浏览器控制工具曾读取界面超时，因此没有代理画点/拖动的交互验收；代理没有提交标注写入请求或创建示例数据。

## 固定HTTP接口

| 请求 | 内容 |
|---|---|
| `GET /` | 无外部依赖的HTML页面 |
| `GET /api/map` | 当前`map_version/frame/resolution/origin/image/annotations_path` |
| `GET /map.pgm` | 正式导航图PGM，只读 |
| `GET /api/annotations` | 每次从固定YAML读取；首次无文件时返回空列表，不写文件 |
| `GET /api/places` | 从最新标注导出并返回`semantic_places.json`；不是可执行运动目标 |
| `POST /api/annotations` | `application/json`，请求`{annotations:[{name,type,vertices,map_version}]}`；保存当前地图元信息与完整XYZ；响应`saved/path/count/map_version` |

不提供目录浏览、任意路径读写、跨域CORS或执行命令接口。

Explicit annotation approach_pose (map-frame x/y in metres, yaw in radians) is preserved by saves and same-name replacement and exported to semantic_places.json. Catalog navigation_ready denotes grid goal configuration completeness only; it does not establish field safety or chassis readiness. A grid goal does not require approach_node_id. The catalog remains separate from runtime places.json.
