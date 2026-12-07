# 在算力板直接录制原始数据

通过 Wi-Fi 或有线 SSH 登录算力板，以 `zhaolab` 用户运行：

```bash
cd /home/zhaolab/Code/build_bench
./record.sh --name outdoor_walk --duration 480
```

这会在 `build_bench` tmux 会话中启动原始录制程序。按提示完成本次 `sudo` 授权，等待设备就绪并显示 `开始录制 / RECORDING`，之后才开始计算录制时长。建议此时保持机器人静止约 5 秒，为后续 LIO 初始化保留数据。不要同时运行占用相机的工作台传感器进程。

- 不指定 `--duration`：持续录制，按 **Ctrl+C** 正常结束并进行质量检查。
- **Ctrl+B**，松开，再按 **D**：脱离 tmux，录制继续。
- `tmux attach -t build_bench`：重新进入录制窗口。
- 缺少雷达时添加 `--no-lidar`：仅录制 RGB、深度和机身 IMU。

## 保存内容

原始录制程序：`/home/zhaolab/Code/build_bench/`。

数据目录：`/home/zhaolab/Data/benchmark_data/<时间戳>_<场景名>/`。

默认保存 RGB/深度图及时间戳索引、JT128 原始 PCAP、机身 `imu.csv`、`imu_clock.csv`、标定和 `manifest.json`。结束后查看 `quality.json` / `quality.txt`。录制本身不运行 FAST-LIVO2 或 RTAB-Map；LIO 的 stride 4 和动态降采样不会删减这些原始 LiDAR 数据。

当前录制等待实际数据到达，不再等待时间质量阈值通过。IMU 已解析样本始终保存，`mapping_valid` 表示已有换算时间，`clock_anomalies` 和同步日志另行记录质量；`needs_check` 仍可能出现，不能把开始录制理解为时钟精度已验证。磁盘、写入、无数据故障和资源所有权检查保留。详见[输入门控策略](../../tests/output/input_gate_cleanup/REPORT.md)。

## 后续采集项：机器狗自身里程计（尚未接入）

下一次采集前，核实厂商状态接口是否提供**估计的位置、姿态、线速度/角速度**，而不是控制器收到的运动指令。若有，新增独立状态记录通道，保留原始数据包、设备时间、序号和算力板接收时间，并记录坐标系、单位、重置/跳变标记及估计来源。状态标记作为诊断保存，不据此额外筛除原始样本。

当前 `0x010901` 通道只记录姿态、角速度和加速度；最新 720 s 数据没有机身位置/速度里程计，无法从旧记录补回。此项目前是已确认的后续采集需求，**尚未修改采集器、机器人转发服务或启动任何硬件测试**。

## 保留的依赖

- 小脑 `build-bench-imu.service` 负责转发机身 IMU，和远程触发录制无关，仍需保留。
- 算力板 `dognav-time-sync.service` 负责共享时间同步，仍需保留。
- 本目录 `time_sync_client.py` 被原始 `record.py` 导入，读取 `/run/dognav-time-sync/status.json`；它不负责启动或停止同步服务。
- `patches/build_bench_no_lidar.patch` 保留原始录制程序的修改来源。

小脑触发录制的 HTTP 监听入口（8771）已移除；录制不需要启动工作台、ROS 或现场 agent。
