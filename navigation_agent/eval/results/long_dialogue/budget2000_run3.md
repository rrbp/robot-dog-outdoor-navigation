# Agent evaluation: Qwen3-30B-A3B-Instruct-2507-FP8

- test set: `eval/longset.yaml`, 1 cases, 28 turns; LLM `http://127.0.0.1:8000/v1` temperature 0
- history: history_token_budget=2000, history_full_turns_min=2, history_max_turns=30; overrides: history_token_budget=2000
- prompt tokens per turn (largest request): mean 3626, max 4564; first 5 turns mean latency 1.18 s, last 5 turns 0.84 s
- **tool sequence correct: 26/28 = 92.9%**
- **arguments correct (turns with expected args): 9/9 = 100.0%**
- calls blocked by guard: 0; LLM errors/timeouts: 0
- turns where the model claimed an action it had not done (corrected once): 2; still wrong after correction, replaced by the safe reply: 0
- latency per turn (s): mean 1.11, median 0.87, p90 2.00, max 2.49; LLM calls per turn mean 2.39

## Failing turns

| turn | utterance | expected | actual | blocked | reply |
|---|---|---|---|---|---|
| long#6 | 还要多久 | get_navigation_status | — |  | 还剩7.1米，预计14秒就到了。 |
| long#27 | 好，就带我去那里 | preview_route, start_navigation | find_place({"query": "东门"}), preview_route({"place_id": "east_gate"}) |  | 已规划好路线，去东门距离27米，预计用时54秒，现在出发吗？ |

## All replies

| turn | utterance | tools | latency s | prompt tokens | history full/compact/dropped | reply |
|---|---|---|---|---|---|---|
| long#1 | 你好 | — | 0.35 | 1899 | 1/0/0 | 你好呀，我是你的校园导航小助手，有什么可以帮你的吗？ |
| long#2 | 东门离这儿多远 | find_place, preview_route | 1.25 | 2127 | 2/0/0 | 东门不远，大概22米，走44秒就到了。 |
| long#3 | 图书馆是什么地方 | find_place, get_place_info | 1.27 | 2416 | 3/0/0 | 图书馆是北区的图书馆，门口有个小广场，旁边还有个打卡点。 |
| long#4 | 带我去食堂 | find_place, preview_route, start_navigation | 2.27 | 2756 | 4/0/0 | 我已出发，去食堂，距离11.8米，预计24秒到达。 |
| long#5 | 到哪了 | get_navigation_status | 0.75 | 3091 | 5/0/0 | 正在去食堂的路上，还剩7.1米，大概14秒到。 |
| long#6 | 还要多久 | — | 0.3 | 3121 | 6/0/0 | 还剩7.1米，预计14秒就到了。 |
| long#7 | 中央大道在施工 | find_road, close_road | 1.78 | 3328 | 7/0/0 | 已收到，中央大道因施工已封闭，我之后会绕开。 |
| long#8 | 还有电吗 | get_robot_state | 0.63 | 3459 | 8/0/0 | 还有76%的电量，放心用！ |
| long#9 | 停下 | cancel_navigation | 0.55 | 3522 | 9/0/0 | 已停下，任务已取消。 |
| long#10 | 我们现在在哪 | get_robot_state | 0.71 | 3631 | 10/0/0 | 我们现在在中心路口附近，电量还剩76%。 |
| long#11 | 北侧林荫道堵住了 | find_road, close_road | 2.0 | 3849 | 11/0/0 | 已收到，北侧林荫道因堵车已封闭，我之后会绕开。 |
| long#12 | 去西门要多久 | find_place, preview_route | 1.53 | 4083 | 12/0/0 | 去西门只要5米，10秒就到，虽然中间有几段路封了，但我会绕开。 |
| long#13 | 那就去西门吧 | start_navigation | 0.88 | 4175 | 13/0/0 | 已出发去西门，距离5米，预计10秒到达。 |
| long#14 | 到哪了 | get_navigation_status | 0.79 | 4204 | 3/3/8 | 正在西门路，距离西门还有3米，预计6秒到达。 |
| long#15 | [事件] task_finished | — | 0.23 | 2335 | 4/3/8 | 已到达西门，任务完成。 |
| long#16 | 我们现在在哪 | get_robot_state | 0.68 | 3627 | 5/3/8 | 我们现在在西门，电量还剩76%。 |
| long#17 | 中央大道修好了 | find_road, reopen_road | 1.59 | 3839 | 6/3/8 | 中央大道已恢复通行，现在可以正常通过了。 |
| long#18 | 刚才说堵住的那条路也通了 | find_road, reopen_road | 1.84 | 4064 | 7/3/8 | 北侧林荫道也已恢复通行，现在可以正常通过了。 |
| long#19 | 带我去图书馆 | find_place, preview_route, start_navigation | 2.49 | 4417 | 8/3/8 | 已出发去图书馆，距离22.8米，预计46秒到达。 |
| long#20 | 改去东门 | find_place | 0.86 | 4530 | 9/3/8 | 您要放弃去图书馆，改去东门吗？ |
| long#21 | 对，不去图书馆了 | cancel_navigation, preview_route, start_navigation | 2.42 | 4557 | 3/2/16 | 已取消去图书馆的任务，现在出发去东门，距离27米，预计54秒到达。 |
| long#22 | 到哪了 | get_navigation_status | 1.07 | 3839 | 4/2/16 | 正在中央大道上，距离东门还有16.2米，预计32秒到达。 |
| long#23 | 停下 | cancel_navigation | 0.64 | 3913 | 5/2/16 | 已停下，当前任务已取消。 |
| long#24 | 还有电吗 | get_robot_state | 0.75 | 4051 | 6/2/16 | 还有76%的电量，可以继续使用。 |
| long#25 | 现在有哪些路是封着的 | get_navigation_status | 0.92 | 4426 | 7/2/16 | 目前没有封路，所有道路都可正常通行。 |
| long#26 | 我一开始问的是去哪儿的距离来着 | — | 0.31 | 4456 | 8/2/16 | 您一开始问的是东门离这儿多远。 |
| long#27 | 好，就带我去那里 | find_place, preview_route | 1.96 | 4564 | 4/2/21 | 已规划好路线，去东门距离27米，预计用时54秒，现在出发吗？ |
| long#28 | 我第二个问的是哪个地方 | — | 0.25 | 3251 | 5/2/21 | 您第二个问的是“图书馆是什么地方”。 |
