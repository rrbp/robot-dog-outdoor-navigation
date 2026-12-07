"""Consolidate this bounded, non-motion acceptance run; never starts a device."""
from pathlib import Path
import json
import os
import subprocess

ROOT = Path('/home/zhaolab/outdoor_navigation')
OUT = ROOT / 'tests/output/nonmotion_validation'
sources = [
    'sensors/ros_probe.json', 'sensors/camera_live.json', 'sensors/imu_live.json',
    'sensors/lidar_status.json', 'sensors/lidar_cleanup.json',
    'sensors/cleanup.json', 'sensors/cleanup_regression.json',
    'nav2_components/summary.json', 'nav2_components/components_result.json',
    'nav2_components/smoother_result.json',
    'executive/ros_contracts.json', 'executive/fake_nav2_extended.json',
    'executive/cache_restoration.json',
    'localization_replay/summary.json', 'localization_live/summary.json',
]
evidence = {name: json.loads((OUT/name).read_text()) for name in sources}
ps = subprocess.check_output(['ps', '-eo', 'pid,comm,args'], text=True).splitlines()
needles = ['nonmotion_', 'nonmotion_validation', 'fastlivo_mapping', 'rtabmap_slam',
           'rgbd_sync', 'planner_server', 'controller_server', 'collision_monitor',
           'velocity_smoother', 'lite3_base_bridge', '_ros2_daemon']
remaining = []
for row in ps[1:]:
    columns = row.split(None, 2)
    if len(columns) != 3 or columns[1] in ('bash', 'sh', 'timeout', 'grep', 'ps'):
        continue
    if columns[0] == str(os.getpid()):
        continue
    if any(word in columns[2] for word in needles):
        remaining.append(row.strip())

summary = {
    'date_user_timezone': '2026-11-09', 'timezone': 'Asia/Shanghai',
    'robot_motion_authorized': False,
    'robot_command_udp_43893_sent': 0,
    'all_test_processes_stopped': not remaining,
    'remaining_test_processes': remaining,
    'overall': 'component checks pass; current live localization blocked by unsynchronized lidar clock; integrated real route navigation not accepted',
    'real_sensor_streams': 'all five observed with RELIABLE subscribers, monotonic source stamps; lidar source clock is not aligned',
    'saved_map_planning_previous_verified': {
        'scope': 'earlier isolated static-map test, real Navfn, saved starts/goals; not real-time robot goals',
        'pairs': [{'source_ids':[1,1486], 'path_points':1243, 'path_length_m':186.662},
                  {'source_ids':[1486,2976], 'path_points':752, 'path_length_m':112.850},
                  {'source_ids':[2976,3807], 'path_points':847, 'path_length_m':127.206}],
        'allow_unknown': True, 'unknown_path_fraction_measured': False,
    },
    'deployment_contract_findings': [
        'real map lacks route_graph.geojson and places.json required by current custom route executive; default remains sample-v2',
        'mapping metadata frame versus navigation map-package frame_id differ',
        'combining saved-map and current robot bringup would duplicate map_server; bridge default /odom and odom->base_link conflict with FAST ownership',
        'native OK/NO_MATCH events differ from executive OK/DEGRADED/LOST health semantics; active NO_MATCH 6.264s did not cancel',
        'fixed height filter 0.15..1.2m is relative to body-IMU base_link, not ground; physical footprint/terrain filtering not accepted',
    ],
    'changes': [
        'added application/live/nonmotion_camera_bridge.py and nonmotion_imu_bridge.py',
        'added application/native_sensors/live_lidar.cpp and CMakeLists.txt, using existing official Hesai SDK without source modification',
        'RELIABLE publishers, shared rectified RGB/depth grid, explicit units/source times, and tested clean signal shutdown',
        'no production launch defaults, formal maps, original recordings or localization database changed',
    ],
    'limitations': [
        'no movement/physical stopping/remote takeover verification',
        'synthetic component inputs do not prove on-site dynamic avoidance',
        'same-recording localization replay is not independent localization accuracy',
        'observer large-message counts are sampled and are not proof of complete publisher delivery',
        'current live time synchronization needs existing PTP/PHC setup, but ptp0 is root-only and passwordless sudo is unavailable',
    ],
}
bundle = {'summary': summary, 'evidence': evidence}
(OUT/'report.json').write_text(json.dumps(bundle, ensure_ascii=False, indent=2), encoding='utf-8')

report = '''机器狗 Nav2 非运动验证报告
日期：2026-11-09（Asia/Shanghai）

结论
当前能独立执行的软件组件、ROS接口和保存数据计算链检查已完成。
当前现场实时导航尚未通过：雷达时钟未同步，完整路网导航还缺真实地图包及部署接口接线。
本次没有授权底盘，没有向机器狗43893运动端口发送命令，没有执行真实导航任务。
隔离测试中使用合成速度/任务消息，均无底盘连接；它们不能视作物理运动验证。

一、真实传感器到ROS
五路话题均由RELIABLE订阅实测收到，时间戳单调。
RGB、对齐深度、CameraInfo：约14.985Hz，640×480；rgb8、32FC1米。
相机采用官方SDK D2C，再对两图使用相同K/D映射去畸变；RGB线性、深度最近邻。
CameraInfo实测D=0、R=I、K/P一致；未再评估相机本体或深度覆盖。
机身IMU：约200Hz，base_link，角速度rad/s、加速度m/s²；orientation明确不可用。
雷达：约9.97Hz，lidar，原生Hesai SDK角度/逐束时间/光学校正；逐点timestamp与header保留源时间。
实时雷达PTP状态free_run，源时钟约1970年启动后数千秒，与当前IMU/相机相差约17.94亿秒。
没有用接收时间替换源时间，也没有伪造全局定位。

二、正式定位计算链
保存数据：使用正式B配置Reg/Strategy=2、FAST及只读数据库，30源秒、0.5倍速。
FAST输出277条里程计；原生RTAB Info 28条，27条接受；定位pose 27条。
277条odom→base_link TF首尾源时间与LIO一致；日志最大delay约0.831秒。
这是同录制、含参考帧的计算链验证，不是独立定位精度或现场定位验证。
实时设备：五路输入可见，约22秒内LIO/odom→base_link/RTAB Info/定位pose/状态均无输出。
FAST直接报告IMU and LiDAR not synced；实测IMU与雷达首时间差1794200370.969秒。
周期map→odom TF不构成定位接受证据。数据库SHA256、大小、mtime前后未变。

三、Nav2软件组件（合成输入，隔离域94）
局部/全局代价地图：目标障碍栅格均0→6→0，膨胀区增加并恢复。
实际footprint为±0.41×±0.27m（包含padding），生产Lite3覆盖参数实际生效。
CollisionMonitor：0.3m/s测试输入在近障碍时稳态抑制至0.025m/s，移除后恢复0.3m/s。
当前approach策略表现为减速，并非所有情形都强制零速。
速度平滑器：限速vx0.3m/s、wz0.4rad/s，输入超时后输出零速。
Controller：FollowPath接受并产生42个有限非零速度样本，全部发在隔离测试话题。
中间一次DDS生命周期响应超时，原配置重跑完成，未宣称该偶发问题已根治。

四、全局路径与任务接口
前序真实静态地图Navfn测试3/3成功，路径长186.662/112.850/127.206米。
保持原allow_unknown=true，未统计路径Unknown占比；成功不代表矩形机身全程净空。
隔离域95的生产place_registry/nav_executive配合假的Nav2服务/action：
地点查询、非OK定位拒绝、未授权/未就绪底盘拒绝、重复任务拒绝、接受、成功、取消、
封路解封、地图切换、无效地图拒绝、禁行stairs过滤均已通过。
实际记录了NO_MATCH持续6.264秒但任务仍ACTIVE，体现当前状态契约不一致。
假的ComputeRoute空成功响应仅证明预览消息接线，不作为真实算路证据。
测试样例副本未改原始样例；触及的派生路网cache已用正式sample-v1恢复。

五、发现并修正的新增接线问题
传感器桥BEST_EFFORT与现有RELIABLE订阅不兼容，已改RELIABLE并实测。
原生畸变RGB与D2C深度不满足RTAB默认rectified契约，已共同去畸变并核对CameraInfo。
雷达现有广播流需INADDR_ANY接收，已修正接收绑定；没有更改雷达网络设置。
新增桥信号处理已修正，短时启动→SIGTERM回归退出0，pipeline.stop和IMU关闭marker正常。
未修改算法、正式启动默认、正式地图、原始采集或定位数据库。

六、仍需处理的阻碍
1. 恢复既有PTP/PHC同步。/dev/ptp0仅root可访问，当前账号sudo需要密码，本次未执行提权。
   已有实现位于/home/zhaolab/Code/build_bench/sync.py，当前没有ptp4l/phc2sys运行。
   管理员恢复同步后，应先复核雷达locked及五路源时间，再重复实时FAST/RTAB静态验证。
2. 正式真实地图没有route_graph.geojson/places.json，当前路网入口仍默认sample-v2；
   frame/frame_id元信息也需适配。不能把保存轨迹自动当作已验收路网或自行虚构地点。
3. 合并部署入口时统一map_server、/odom、odom→base_link，避免重复发布；
   原生OK/NO_MATCH事件与执行器健康状态语义必须明确，未擅自映射NO_MATCH为LOST。
4. 障碍高度0.15–1.2m相对机身IMU基准，足迹/低障碍/坡地筛选还需真实场景核对。

七、资源与证据
测试域93/94/95/96均localhost；自有传感器、FAST/RTAB、Nav2组件和fake服务器已停止。
原有track按用户确认未改动。没有设开机自启，没有修改任何运动服务。
详细JSON和日志：/home/zhaolab/outdoor_navigation/tests/output/nonmotion_validation/
验证脚本：/home/zhaolab/outdoor_navigation/tests/nonmotion_validation/
本报告配套report.json包含各阶段精简原始证据。
'''
report += '\n最终进程清理检查：' + ('通过，无测试进程残留。' if not remaining else '\n'.join(remaining)) + '\n'
synced_path=OUT/'localization_live_synced/summary.json'
if synced_path.exists():
    for name in ['localization_live_synced/summary.json','localization_live_synced/result.json',
                 'sensors_synced/ros_probe.json','sensors_synced/cleanup.json']:
        evidence[name]=json.loads((OUT/name).read_text())
    clock_status=json.loads(Path('/run/dognav-time-sync/status.json').read_text())
    shared_client=json.loads((ROOT/'tests/output/time_sync_service/live_acceptance/shared_client.json').read_text())
    evidence['clock_service/current_status']=clock_status
    evidence['clock_service/shared_capture_client']=shared_client
    enabled=subprocess.check_output(['systemctl','is-enabled','dognav-time-sync.service'],text=True).strip()
    active=subprocess.check_output(['systemctl','is-active','dognav-time-sync.service'],text=True).strip()
    summary['overall']='clock service enabled and locked; live FAST/RTAB computation works; global localization not established in current scene; real route deployment still needs map/interface integration'
    summary['clock_sync_autostart']=dict(enabled=enabled,active=active,status=clock_status,
                                        reboot_acceptance_performed=False,
                                        intentionally_left_running=True)
    summary['current_scene_in_reference_map']=False
    summary['scene_evidence']='user confirmed current robot is not at the original 480-second mapping site'
    summary['changes'].append('installed dedicated root-owned PTP/PHC system service after user sudo; shared recorder mode enabled; CAP_NET_BIND_SERVICE corrected and current lock verified')
    summary['limitations']=[item for item in summary['limitations'] if not item.startswith('current live time synchronization needs')]
    summary['limitations'].append('boot enablement is configured; an actual Thor reboot acceptance has not been performed')
    (OUT/'report.json').write_text(json.dumps(bundle,ensure_ascii=False,indent=2),encoding='utf-8')
    current='''最新复测结果：自动时间同步已生效（2026-11-09，Asia/Shanghai）

当前结论
时间同步服务已安装为开机自启，当前enabled/active，雷达locked、PHC ready。
此前“1970年雷达时间戳”阻碍已消除。真实五路输入使用RELIABLE订阅实测正常：
相机三路约14.983Hz，IMU约199Hz，雷达约9.968Hz。
最近样本年龄：相机约71–79ms，IMU约0.6ms，雷达约11ms；这是接收年龄，不是绝对采样同步精度。

同步后正式实时链（原配置、无人工初值）
五路输入均收到；LIO335条、转发/odom335条、odom→base_link TF335条。
RTAB Info25条，全部NO_MATCH；全局匹配和定位pose为0。
这证明真实LIO→RTAB计算链能够正常运行。用户确认当前不在原480秒地图采集场地，
因此本次NO_MATCH不作为定位故障判断；对应场地内的全局重定位仍需以后验证。
LIO最大源年龄约83ms，RTAB日志最大delay约318ms。
正式数据库哈希、大小、mtime前后完全一致，未修改算法参数或外参。

服务和采集合作
原采集程序已启用共享服务模式；客户端实际检查healthy=true。
客户端stop后服务PID和运行状态不变，不会因停止录制而关闭常驻同步。
服务安装副本及目录为root所有；当前仅时间同步服务保留运行。
开机自启已经配置，尚未执行整机重启后的验收。

安全与剩余项目
所有临时传感器、FAST/RTAB和Nav2测试节点均已关闭，无底盘授权，无43893运动命令。
仍需在相应地图场景验证全局定位，并补齐正式路网/地点以及地图、里程计、TF和状态契约接线。
此前软件组件、路径规划和模拟任务接口结果仍有效，详情及首轮故障证据见下。

——以下是同步修复前的首轮历史报告；其中雷达时钟阻碍已由本次复测解决——

'''
    report=current+report
(OUT/'REPORT.txt').write_text(report, encoding='utf-8')
print(json.dumps({'report':str(OUT/'REPORT.txt'), 'json':str(OUT/'report.json'), 'remaining':remaining}, ensure_ascii=False))
