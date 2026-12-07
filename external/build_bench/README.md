# RGB-D 与 JT128 原始数据采集

## 当前默认：机身 IMU + Gemini RGB-D + JT128

在黑盒执行 `./record.sh --name room01`。黑盒有线口必须与机器狗处于同一网络，
并能到达雷达。相机连接已验证的左侧 USB-C。看到“开始录制 / RECORDING”再出发。
无默认时限；Ctrl+C 正常结束。要显式保留旧版双传感器行为使用
`./record.sh --no-imu --name room01`，仅相机仍用 `--camera-only`。
旧数据集继续按自身 manifest 检查；下方 2026-10-30 的表述为当时的历史验收结果。

机器狗的独立 `build-bench-imu.service` 在 UDP 43970 等待 192.168.1.210 的探测。
收到请求后仅旁路读取 lo 上发往 UDP 43897 的 0x010901 机身 IMU，不占用运动 SDK 端口，
不发运动指令，不更改 jy_exe 配置或已有遥测目的地。3 秒无请求即停止采样和转发。
查状态：在狗上执行 `systemctl status build-bench-imu`；停用：`sudo systemctl disable --now build-bench-imu`。
重新安装只需将 imu_relay.py 以 root 所有、0644 安装到 /usr/local/lib/build-bench-imu/，
将同目录提供的 service 文件安装到 /etc/systemd/system/，再 daemon-reload、enable --now。

三路模式在原有数据目录额外生成：

- `imu.csv`：约 200 Hz，全部原始消息（payload_hex）、毫秒计数及展开值、狗端读取的单调时间、
  黑盒收到包的 UTC 和单调时间、估算采样 UTC、有效标记、误差估计，以及姿态、角速度、加速度原值。
- `imu_clock.csv`：四时间戳双向探测、RTT 和是否纳入拟合。采样时钟先按低延迟观测映射到狗的单调时间，
  再映射到黑盒单调时间并换算为黑盒 UTC；补偿时钟漂移。不调整机器狗时间。
  RTT 过高、锚点过旧或时间跳变会拒绝当前映射。无效期间保留原包，映射 UTC 留空。
  误差列是拟合和链路的估计，不能证明物理同步精度。
- `calibration/body_imu.json`：机身 IMU 单位、坐标系和外参状态。已有标定时在配置
  `imu_extrinsic` 中给出 JSON 路径，包含 4×4 `T_lidar_from_imu`（平移单位米）及 source。
  未提供时明确记录未标定。
- `quality.json` 增加机身 IMU 频率、序号缺口、异常设备时间间隔、无效时间样本和
  RGB、深度、雷达、机身 IMU 的共同 UTC 覆盖。默认不把 200 Hz 样本降采样到 15 fps。

机上 SDK 标注加速度 m/s²、角速度 °/s；旧脚本把未换算的角速度直接标作 rad/s。
本工具默认总是保存原值，`gx_rad_s/gy_rad_s/gz_rad_s` 在物理验证前留空。
在狗静止时，在黑盒独立验证传输：`.venv/bin/python probe_imu.py /tmp/imu_probe_new --seconds 30`
（输出必须是新目录）。单位验证需由操作者在已知原生轴上做已知方向、角度的转动，起始至少 0.5 秒静止；
例如实际绕 +Z 转过 90°，运动覆盖样本第 2 到 6 秒时，运行
`.venv/bin/python check_imu_rotation.py /tmp/imu_probe_new/imu.csv --axis z --degrees 90 --start 2 --end 6`。
核实各轴和方向，留存结果；再将 `imu_verified_gyro_unit` 设置为实测的 deg/s 或 rad/s，
并填写 `imu_unit_evidence`。验证脚本只分析文件，不控制机器人，不自动改配置。

代码：`/home/zhaolab/Code/build_bench`；数据：`/home/zhaolab/Data/benchmark_data`。
运行环境是项目自己的 `.venv`，不修改已有 `rgbd` 环境。依赖版本见 `requirements.lock.txt`。

## 当前验收状态（2026-10-30）

相机部分已通过 30 秒和 10 分钟实机录制。10 分钟 RGB、深度各 9003 帧，约 14.98 fps；全部 PNG 像素哈希一致，帧号缺口和队列溢出均为 0。
Ctrl+C、重复启动拦截、SSH 断开后续录与重新接入已验证。真实相机配合模拟写盘失败、低空间、断流和时间映射异常的测试均通过；模拟故障不会填满磁盘。
雷达原始包解析和离线 PCAP 分卷已检查，但重启后机器狗尚未供电，**完整 RGB-D＋雷达录制及 PTP 的 30 秒/10 分钟验收仍待完成**。人工行走与跨传感器时间精度也尚未实测。
不要把 `camera_only` 的通过结果当作完整系统通过；故障注入目录和断电中断目录也不应作为正常建图基准数据。

## 录制

```bash
cd /home/zhaolab/Code/build_bench
./record.sh --name room01
```

首次运行需要 `./setup.sh` 安装依赖和相机 USB 权限；已部署机器无需重复执行。
在 tmux 中根据提示输入黑盒的 sudo 密码，供 tcpdump 和 PTP 辅助进程使用，程序不保存密码。
看到 **“开始录制 / RECORDING”** 后再操控机器人。RGB、深度均为 640×480、15 fps。
按 Ctrl+C 停止，等待质量摘要。`--duration 30` 可在就绪后自动录制 30 秒。

SSH 断开不会停止录制。Ctrl+B 后按 D 可主动离开终端；重新登录后：

```bash
tmux attach -t build_bench
```

同一时刻仅允许一个采集实例。已结束的 tmux 会话保留最后输出，下次启动会替换这个已结束会话。
修改默认参数使用 `config.json`，或传 `--config /absolute/path/config.json`。

雷达未供电时，可显式录制仅含相机的测试数据（无需 sudo，也不启动 PTP）：

```bash
./record.sh --camera-only --name camera_test --duration 30
```

此模式在目录名追加 `_camera_only`，元数据写入 `mode=camera_only`。质量报告只验收相机部分，明确注明雷达未采集。
默认命令仍要求相机和雷达全部就绪；不会因为雷达断电而自动降级。相机模式仍检查全局时间映射、像素保存、帧号和写入队列。

## 数据目录

每次创建 `北京时间_场景名`，带微秒避免重名。目录不会覆盖已有数据：

- `rgb/*.png`、`depth/*.png`：SDK RGB 像素和原始 uint16 深度；PNG 无损。
- `rgb.csv`、`depth.csv`：各自帧号、设备时间（微秒）、SDK 全局时间（Unix UTC 微秒）、SDK 系统时间、程序接收时间（纳秒）、单调接收时间、深度比例、原始像素 SHA256、文件路径。
- `lidar/packets.pcap*`：Ethernet PCAP，完整 UDP 2368/2369 及 PTP 诊断包，约 1000 MB 分卷；数字后缀依次排序。
- `calibration/`：相机内参与畸变、深度→彩色变换、雷达出厂角度 CSV、相机→雷达外参状态。
- `manifest.json`：设备、配置、版本、实际流规格、开始结束时间和退出原因。
- `sync.jsonl`、`events.jsonl`：校时采样和异常事件；`diagnostics/` 保存辅助进程日志及预热抓包。
- `quality.json`、`quality.txt`、`previews/`：质量检查、摘要和预览。

`manifest.state=preparing/failed` 的目录不是通过启动检查的正式数据；只有 `recording_started_ns` 非空才曾开始正式录制。
断电后也可能残留 `state=recording` 的目录。可运行独立检查器评估已经写入的文件；检查器保留原始数据和元数据，不将中断录制自动标成成功。
正常停止但质量检查发现问题时，录制状态仍为 complete，检查结果为 needs_check，进程退出码为 2；启动或运行失败退出码为 1。
`diagnostics/warmup` 的 PCAP 包含校时预热期，不应与正式 `lidar/` 混用。

## 深度值与标定

```python
import csv
import numpy as np
from PIL import Image

dataset = '/home/zhaolab/Data/benchmark_data/某次录制'
with open(dataset + '/depth.csv') as f:
    row = next(csv.DictReader(f))
raw = np.asarray(Image.open(dataset + '/' + row['path']), dtype=np.uint16)
depth_m = raw.astype(np.float32) * float(row['depth_scale_mm']) / 1000
valid = raw != 0
```

深度保持原始深度坐标系，没有重采样到 RGB。0 等原始值逐像素保留；预览经过灰度映射，只用于查看。
彩色使用 SDK 输出的 RGB 像素；如果 SDK 从相机 MJPEG 流转换，PNG 不会消除源图像已有压缩。
相机内参对应实际 640×480 profile；SDK 深度→彩色平移单位为毫米，旋转按行排列。

联合外参未知时记录 `uncalibrated`。没有联合外参，不能直接把 RGB-D 和雷达点放在同一坐标系做融合精度比较。
已有联合外参可准备如下 JSON（方向：原始深度相机 → 雷达；平移：米），在配置 `joint_extrinsic` 中指定绝对路径：

```json
{"T_lidar_from_depth": [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]], "source": "替换为实际标定来源"}
```

上面的单位矩阵只是格式示例，不能当作真实标定。

## 时间含义

黑盒 `CLOCK_REALTIME` 为参考。phc2sys 仅调整网卡 PHC；ptp4l 用该 PHC 给雷达提供 PTP。
PHC 使用 TAI，UTC 差值从未过期的系统 leap-seconds.list 读取，写入 PTP 公告；不把系统时钟作为被调节目标。
网卡驱动启用硬件时间戳时可能短暂重置有线链路，所以先等待 PTP 端口初始化，再校准 PHC；正式录制在全部就绪后开始。
启动时被动监听 PTP 10 秒，发现其他主时钟或已有校时进程即拒绝启动；录制中发现新主时钟则停止。
相机启用 SDK 全局时钟映射，不周期性重置设备计时器。相机原始时间戳按 SDK 语义保存，未转换为曝光中点。

启动必须同时满足：雷达 Locked、PHC 已收敛、雷达 UTC 时间合理、相机全局时间连续有效 10 秒。
数据记录时不强制把图像和点云配对。SDK 帧同步启用，使用 ANY_SITUATION 输出模式保留尚未配对的单路帧。
PCAP 时间是接收时间；雷达采样时间留在每包 payload，逐点时间须依据 JT128 回波模式和发射时序后续解码。
**这台 JT128 当前固件将 PTP TAI 数值直接写入包内日历/微秒字段。** 实机验证原始包时间比 UTC 多 37 秒。
因此离线解码后必须减去本次 `manifest.time_reference.lidar_raw_to_utc_subtract_seconds`，才与相机全局 UTC 时间比较。
该差值来自有效闰秒表，不是通过接收延迟拟合；原 PCAP 不改写。检查器同时保存原始和换算时间。
`master_offset_ns` 是雷达报告的 PTP 伺服偏移，不是相机—雷达实测同步误差。
质量报告分别给出保存完整性、校时状态和实际跨设备时间精度；最后一项目前明确为未知。

失锁期间继续保存原始数据并标记时间区间。任一传感器断流超过 5 秒、写盘失败、低于 5 GiB 空闲空间则停止并保留已有数据。
图像写入采用有界队列，溢出计数。系统突然断电或强制 SIGKILL 可能留下不完整最后文件；检查器会报告，不保证断电零丢失。
PNG 在重命名前执行 fsync，图像目录及 CSV 索引每秒同步一次；正式 PCAP 每秒同步已写出的数据。断电恢复时仍需检查末尾索引与文件，不把运行中的 manifest 当作完整录制证据。

## 独立检查与雷达使用

```bash
.venv/bin/python check_dataset.py /home/zhaolab/Data/benchmark_data/某次录制
.venv/bin/python test_recorder.py
tcpdump -nn -r /home/zhaolab/Data/benchmark_data/某次录制/lidar/packets.pcap0 -c 5
```

开发验收可使用 `.venv/bin/python test_camera_faults.py write_failure`（另有 `low_disk`、`no_data`、`sync_loss`）。
它使用真实相机并模拟对应故障，写入单独带 `test_` 名称的数据集，在配置中标记注入类型；不会填满磁盘，也不启动雷达/PTP。

检查器重读全部 PNG 并与采集时像素 SHA256 比较，检查帧号、帧率、时间戳、PCAP 包序号和抓包内核丢包统计。
序号缺口表示此采集端未观察到连续序列，不能仅凭缺口认定丢失发生在哪台设备。
离线转换点云时使用支持 JT128 的 Hesai SDK，输入 PCAP 和本次 `calibration/lidar_angles.csv`。
本项目不导出点云、ROS bag，不运行建图和机器人运动控制。

协议参考：[Orbbec 时间戳](https://github.com/orbbec/OrbbecSDK_v2/blob/main/docs/tutorial/timestamp.md)、[SDK 全局映射](https://github.com/orbbec/pyorbbecsdk/blob/v2-main/config/OrbbecSDKConfig.md)、[Hesai UDP v1.4](https://github.com/HesaiTechnology/HesaiLidar_SDK_2.0/blob/master/libhesai/UdpProtocol/udp_protocol_v1_4.h)、[JT128 手册](https://www.hesaitech.com/wp-content/uploads/2025/09/JT128_User_Manual_J01-en-250920.pdf)、[linuxptp](https://www.linuxptp.org/documentation/)。
