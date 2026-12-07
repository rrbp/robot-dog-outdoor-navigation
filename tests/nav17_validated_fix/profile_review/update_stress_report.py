from pathlib import Path
p=Path('/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/REPORT.zh.md')
s=p.read_text()
start=s.index('**5．紧弯压力场景单独记录**')
end=s.index('**6．Agent 失败后再次去地点的交互**')
section='''**5．紧弯压力场景单独记录：两版都未通过**

另有一项半径 1.2 米、内侧放置半径 0.85 米圆盘障碍的压力测试，包含原生 Controller、Velocity Smoother 和 Collision Monitor，使用前进响应增益 0.56、0.10 秒延迟的合成底盘。冻结基线与最终候选都返回 `FollowPath` 错误 104 并停车，都没有完成路线。

| 压力测试指标 | 冻结基线 | 最终候选 |
|---|---:|---:|
| 身体侵入障碍占据格的最大深度 | 1.706 毫米 | 3.810 毫米 |
| 运动期间身体与占据格相交的采样帧 | 7 帧 | 25 帧 |
| 停稳后身体与占据格相交的采样帧 | 0 帧 | 43 帧 |
| 身体与连续圆盘实体的最小间距 | 29.158 毫米 | 29.446 毫米 |
| 最终速度输出 | 归零 | 归零 |

这里同时检查了栅格地图的方格边界和生成障碍点的连续圆盘：两版身体均接触了地图判为占据的方格，但与圆盘实体仍保有约 2.9 厘米间距。候选停稳后仍有几毫米进入占据格，因此保留全部停稳帧数，没有把它从失败结果里扣掉。

执行记录只有 `track` 和 `collision_stop`，本轮新增的途经转向重锚、地图校正接回分支均未触发。两版前 101 条控制器原始指令逐值相同，首次非零转向对应的诊断状态和输出值相同，身体采样相差一个 50 毫秒周期。该场景暴露的是两版普通路线跟踪、平滑后运动响应和碰撞判定之间仍存在的问题；本轮没有调整 Collision Monitor 参数。这项压力测试列为未解决项，不计入成功到达或零栅格接触的通过数。

[压力测试完整比较](/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/tight_curve_cm/comparison.json)、[基线运行](/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/tight_curve_cm/baseline/report.json)、[候选运行](/home/zhaolab/outdoor_navigation/runs/nav17_validated_fix_20261117/tight_curve_cm/candidate/report.json)。上节两个完整地图任务独立身体检查为零相交，与本项压力测试分别记录。

'''
p.write_text(s[:start]+section+s[end:])
