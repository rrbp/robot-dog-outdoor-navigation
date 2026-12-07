# 定位事件、地图对齐与新目标准入

以 `application/outdoor_navigation/localization_state.py` 为准。旧版 30 秒 / 10 米、输入新鲜度与 LIO/底盘一致性预算已撤下；`application/config/localization_health.yaml` 是空的兼容入口。

| 接口 | 当前含义 |
|---|---|
| `/localization/state`（String JSON） | `native_info.state` 描述该帧 RTAB 是否接受匹配；导航模式另外带 `navigation_state`、`navigation_reason`、`anchor_source`、`anchor_stamp_ns`、`alignment_priority` |
| `/localization/status`（LocalizationStatus） | 导航模式按 0.2 s 发布：已建立地图对齐为 OK，否则 NO_MATCH；收到新的 native_info 等事件也会更新 |
| `/localization/pose`、`/odom` | 选中的对齐位姿；连续 LIO 里程计原样转发 |

单帧未匹配不会清除对齐，也不会改写锚点时间。心跳更新时间描述发布活性，OK 和 score 描述对齐已建立；不能据此推断定位精度或估计器数据新鲜。Nav2 首次激活等待 OK 与 map→base_link TF。执行器新目标读取定位状态与接收时间（默认 2 秒）并独立检查底盘；已有任务的旧 LOST（默认持续 5 秒）与底盘故障取消仍保留。

## TF 与手动对齐

- `own_map_tf=false`：状态节点接收 RTAB 原生定位位姿；RTAB 保有 `map→odom`。FAST 持有 `odom→base_link`。
- `own_map_tf=true`（工作台）：关闭 RTAB wrapper TF，状态节点用 RTAB 位姿同一源时间的 FAST TF 计算 `map_T_odom = map_T_base × inverse(odom_T_base)`，随 LIO 的源 stamp 重发。
- 工作台向 `/localization/set_initial_pose` 发 PoseWithCovarianceStamped，设置 XY 和 yaw、保留当前高度和倾角；向 `/rtabmap/initialpose` 转送搜索提示。在点击时间或更早的延迟 RTAB 位姿不覆盖这次选择。`/localization/alignment_priority` 可选择 `rtab` 或 `manual`；锚点事件保留来源。首个 RTAB 视觉回环仍触发启用原生空间近邻。
