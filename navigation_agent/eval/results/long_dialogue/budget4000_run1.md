# Agent evaluation: Qwen3-30B-A3B-Instruct-2507-FP8

- test set: `eval/longset.yaml`, 1 cases, 28 turns; LLM `http://127.0.0.1:8000/v1` temperature 0
- history: history_token_budget=4000, history_full_turns_min=2, history_max_turns=30
- prompt tokens per turn (largest request): mean 4461, max 6877; first 5 turns mean latency 1.31 s, last 5 turns 1.14 s
- **tool sequence correct: 26/28 = 92.9%**
- **arguments correct (turns with expected args): 9/9 = 100.0%**
- calls blocked by guard: 0; LLM errors/timeouts: 0
- turns where the model claimed an action it had not done (corrected once): 3; still wrong after correction, replaced by the safe reply: 0
- latency per turn (s): mean 1.33, median 1.30, p90 2.11, max 2.66; LLM calls per turn mean 2.54

## Failing turns

| turn | utterance | expected | actual | blocked | reply |
|---|---|---|---|---|---|
| long#6 | 还要多久 | get_navigation_status | — |  | 还剩7.1米，预计14秒就到了。 |
| long#13 | 那就去西门吧 | preview_route, start_navigation | cancel_navigation({}), preview_route({"place_id": "west_gate"}), start_navigation({"place_id": "west_gate"}) |  | 已出发去西门，距离5米，预计10秒到达。 |

## All replies

| turn | utterance | tools | latency s | prompt tokens | history full/compact/dropped | reply |
|---|---|---|---|---|---|---|
| long#1 | 你好 | — | 0.35 | 1899 | 1/0/0 | 你好呀，我是你的校园导航小助手，有什么可以帮你的吗？ |
| long#2 | 东门离这儿多远 | find_place, preview_route | 1.37 | 2127 | 2/0/0 | 东门不远，大概22米，走44秒就到了。 |
| long#3 | 图书馆是什么地方 | find_place, get_place_info | 1.41 | 2416 | 3/0/0 | 图书馆是北区的图书馆，门口有个小广场，旁边还有自习区。 |
| long#4 | 带我去食堂 | find_place, preview_route, start_navigation | 2.47 | 2755 | 4/0/0 | 我已出发，去食堂，距离11.8米，预计24秒到达。 |
| long#5 | 到哪了 | get_navigation_status | 0.95 | 3090 | 5/0/0 | 我正在食堂路，还剩7.1米，预计14秒到。 |
| long#6 | 还要多久 | — | 0.34 | 3120 | 6/0/0 | 还剩7.1米，预计14秒就到了。 |
| long#7 | 中央大道在施工 | find_road, close_road | 1.88 | 3327 | 7/0/0 | 已收到，中央大道因施工已封闭，我之后会绕行。 |
| long#8 | 还有电吗 | get_robot_state | 0.74 | 3458 | 8/0/0 | 还有76%的电量，放心用！ |
| long#9 | 停下 | cancel_navigation | 0.61 | 3521 | 9/0/0 | 已停下，任务已取消。 |
| long#10 | 我们现在在哪 | get_robot_state | 0.77 | 3630 | 10/0/0 | 我们现在在中心路口附近，电量还剩76%。 |
| long#11 | 北侧林荫道堵住了 | find_road, close_road | 2.11 | 3848 | 11/0/0 | 已收到，北侧林荫道因堵车已封闭，我之后会绕行。 |
| long#12 | 去西门要多久 | find_place, preview_route | 1.64 | 4082 | 12/0/0 | 去西门要10秒，距离5米，不过因为部分路段封闭，路线已自动绕行。 |
| long#13 | 那就去西门吧 | cancel_navigation, preview_route, start_navigation | 1.86 | 4328 | 13/0/0 | 已出发去西门，距离5米，预计10秒到达。 |
| long#14 | 到哪了 | get_navigation_status | 0.98 | 4646 | 14/0/0 | 我正在西门路，还剩3米，预计6秒就到。 |
| long#15 | [事件] task_finished | — | 1.56 | 3733 | 15/0/0 | 已到达西门，任务完成啦！ |
| long#16 | 我们现在在哪 | get_robot_state | 0.95 | 5026 | 16/0/0 | 我们现在在西门，电量还剩76%。 |
| long#17 | 中央大道修好了 | find_road, reopen_road | 1.8 | 5238 | 17/0/0 | 中央大道已恢复通行，现在可以正常经过了。 |
| long#18 | 刚才说堵住的那条路也通了 | find_road, reopen_road | 1.94 | 5463 | 18/0/0 | 北侧林荫道也已恢复通行，现在可以正常经过了。 |
| long#19 | 带我去图书馆 | find_place, preview_route, start_navigation | 2.66 | 5816 | 19/0/0 | 已出发去图书馆，距离22.8米，预计46秒到达。 |
| long#20 | 改去东门 | find_place | 1.16 | 5929 | 20/0/0 | 当前任务是去图书馆，要改去东门吗？确认后我将取消原任务并规划新路线。 |
| long#21 | 对，不去图书馆了 | cancel_navigation, preview_route, start_navigation | 2.11 | 6184 | 21/0/0 | 已取消去图书馆的任务，现在出发去东门，距离27米，预计54秒到达。 |
| long#22 | 到哪了 | get_navigation_status | 1.23 | 6637 | 22/0/0 | 我正在中央大道上，还剩16.2米，预计32秒到东门。 |
| long#23 | 停下 | cancel_navigation | 0.68 | 6712 | 23/0/0 | 已停下，任务已取消。 |
| long#24 | 还有电吗 | get_robot_state | 0.85 | 6849 | 24/0/0 | 还有76%的电量，可以继续使用。 |
| long#25 | 现在有哪些路是封着的 | get_navigation_status | 1.68 | 6877 | 6/3/16 | 目前没有封路，所有道路都可正常通行。 |
| long#26 | 我一开始问的是去哪儿的距离来着 | — | 0.33 | 4475 | 7/3/16 | 你一开始问的是“东门离这儿多远”。 |
| long#27 | 好，就带我去那里 | find_place, preview_route, start_navigation | 2.56 | 4840 | 8/3/16 | 已出发去东门，距离27米，预计54秒到达。 |
| long#28 | 我第二个问的是哪个地方 | — | 0.28 | 4873 | 9/3/16 | 你第二个问的是“图书馆是什么地方”。 |
