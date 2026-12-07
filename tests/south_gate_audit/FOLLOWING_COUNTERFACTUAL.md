# 为什么规划出的路线没有被持续执行

2026-11-12。问题是图上每条路线都向右收，但实际轨迹没有把这些路线的后续形状执行出来。仅计算“每次路径更新后一秒内距新路径多远”不能完整回答这个问题，因为参考路径本身持续变更。

## 代码中的原因链

1. 板端 `navigation_agent/src/dog_nav_bringup/behavior_trees/navigate_on_grid.xml` 的 `RateController hz="1.0"` 周期执行 `ComputePathToPose` 和 `SmoothPath`。这里没有以旧路径不可通行为前提的检查，也没有新旧路线连续性选择。
2. Nav2 1.3.13 `FollowPathAction::on_wait_for_result()` 发现输入路径改变，就更新目标路径。控制器收到后将它交给 MPPI。
3. `MPPIController::setPlan()` 调用 `PathHandler::setPath()`，后者直接覆盖 `global_plan_` 和工作副本。上一条路径不再参与下一次控制评分。
4. `PathHandler::getGlobalPlanConsideringBoundsInCostmapFrame()` 从当前位置最近路径点起，截取约 `prune_distance=3.130495 m` 的前方路径。实验实际发布的离散局部路径中位长度约 3.00–3.03 m。
5. MPPI 的预测范围为 56×0.05=2.8 s。PathAlign 对预测轨迹与当前局部路径的位置和朝向偏差评分，PathFollow 推进至该局部路径上的前方点。旧路径远处的向右趋势不再是控制约束。

第 8.38 秒那条路径，平滑后前 1.5 m 只向右约 3.3 cm，前 3.13 m 向右约 16.1 cm，前 10 m 向右约 1.40 m。每次只前进约半米，就切换到以新的当前位置重算的路线，使后续明显向右的部分反复失去控制参考地位。

这形成了“每条当前路线只执行开头，后半段被下一条覆盖”的行为。与用户希望规划路线应被有连贯性地执行的目标相比，需要改进的是路径更新与执行的衔接。

## 原生 MPPI 对照实验

使用板端实际安装的 MPPI、现场保存的机器人参数、同一张地图和同一条第 8.38 秒原始路径对应的 `/plan_smoothed`。起点采用现场第 8.4 秒定位姿态。

两组均为合成平面底盘，由最终速度指令积分更新里程计与 TF。局部障碍点云为空，用于隔离路径执行问题。ROS_DOMAIN_ID=117、仅本机通信，末端命令重映射到 `/diagnostic/cmd_vel`，没有启动底盘桥接或传感器。实验结束后已确认该域没有残留节点。

- 固定组：只发送一次该路径，持续执行 30 s。
- 更新组：起始路径相同，按录包间隔约每秒发送后续路径，共 29 次。

先以现场配置的 1.0 m/s 上限做一轮，固定组与更新组在同一 y 截面相差约 1.44 m。合成底盘加速后比现场更快，因此又将两组前进上限统一设为 0.55 m/s，匹配现场行进量级。第二轮结果如下。

| 到达同一地图截面 y=−33.274 m | 地图 X |
|---|---:|
| 第 8.38 秒路径规定的位置 | 49.1761 m |
| 固定该路径的原生 MPPI 合成轨迹 | 49.1698 m |
| 按录包顺序更新路径的原生 MPPI 合成轨迹 | 51.1387 m |

两组横向差约 1.97 m。固定组整个 30 s 距固定路径的平均距离约 0.56 cm，最大 7.24 cm，最大值包含初始定位位置相对路径的偏差。更新组相对这条固定参考线的最大距离约 2.07 m。

这证明原生控制器能够执行这条曲线，周期替换路径足以产生类似现场的右移不足。更新组输入是现场已经生成的路径序列，不是在合成位置上重新调用全局规划器，因此该实验用于隔离路径替换的影响，不代表完整实机重演。

![原生 MPPI 固定路径与更新路径对照](native_mppi_fixed_vs_updates.png)

## 结论和修复方向

现场日志证明每条路径均送达控制器，平均交付延迟约 40 ms。此次原生 MPPI 对照又证明，同一条路径只要持续作为控制参考，控制器就能沿其向右行进。当前主要问题是执行中不断替换参考路线，使规划出的远处转向没有被连续落实。

修复应针对路径更新决策：持续检查当前路线是否有效；当前路线仍可通行时继续执行；遇到阻断、目标变化或其他确有必要的情况再更新全局路线，并检查与正在执行路段的衔接。局部避障与防撞继续实时运行。具体 BT 修改尚未实施。

独立的障碍高度过滤问题仍需修复，才能正确判断新障碍是否阻断当前路线。

复现实验源码在板端 `/home/zhaolab/outdoor_navigation/tests/south_gate_audit/native_following_counterfactual.py` 和 `analyze_native_following.py`。输出位于 `runs/south_gate_audit/following_counterfactual/`。本地 [结果摘要](native_mppi_counterfactual_summary.json)。

源码依据：[FollowPath 输入更新](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.13/nav2_behavior_tree/plugins/action/follow_path_action.cpp)，[MPPI 路径替换和截取](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.13/nav2_mppi_controller/src/path_handler.cpp)，[MPPI 控制调用](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.13/nav2_mppi_controller/src/controller.cpp)，[PathAlign 评分](https://raw.githubusercontent.com/ros-navigation/navigation2/1.3.13/nav2_mppi_controller/src/critics/path_align_critic.cpp)。
