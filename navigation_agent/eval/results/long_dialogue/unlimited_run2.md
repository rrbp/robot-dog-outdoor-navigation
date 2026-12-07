# Agent evaluation: Qwen3-30B-A3B-Instruct-2507-FP8

- test set: `eval/longset.yaml`, 1 cases, 28 turns; LLM `http://127.0.0.1:8000/v1` temperature 0
- history: history_token_budget=1000000, history_full_turns_min=2, history_max_turns=1000; overrides: history_token_budget=1000000, history_max_turns=1000
- prompt tokens per turn (largest request): mean 4558, max 6751; first 5 turns mean latency 1.30 s, last 5 turns 0.66 s
- **tool sequence correct: 25/28 = 89.3%**
- **arguments correct (turns with expected args): 9/9 = 100.0%**
- calls blocked by guard: 0; LLM errors/timeouts: 0
- turns where the model claimed an action it had not done (corrected once): 2; still wrong after correction, replaced by the safe reply: 0
- latency per turn (s): mean 1.18, median 1.03, p90 2.11, max 2.55; LLM calls per turn mean 2.29

## Failing turns

| turn | utterance | expected | actual | blocked | reply |
|---|---|---|---|---|---|
| long#6 | 还要多久 | get_navigation_status | — |  | 还剩7.1米，预计14秒就到了。 |
| long#16 | 我们现在在哪 | get_robot_state | — |  | 我们现在在西门，已经顺利到达啦。 |
| long#27 | 好，就带我去那里 | preview_route, start_navigation | start_navigation({"place_id": "east_gate"}) |  | 已出发去东门，距离27米，预计54秒到达。 |

## All replies

| turn | utterance | tools | latency s | prompt tokens | history full/compact/dropped | reply |
|---|---|---|---|---|---|---|
| long#1 | 你好 | — | 0.46 | 1899 | 1/0/0 | 你好呀，我是你的校园导航小助手，有什么可以帮你的吗？ |
| long#2 | 东门离这儿多远 | find_place, preview_route | 1.31 | 2127 | 2/0/0 | 东门不远，大概22米，走44秒就到了。 |
| long#3 | 图书馆是什么地方 | find_place, get_place_info | 1.27 | 2416 | 3/0/0 | 图书馆是北区的图书馆，门口有个小广场，旁边还有个打卡点。 |
| long#4 | 带我去食堂 | find_place, preview_route, start_navigation | 2.39 | 2756 | 4/0/0 | 我已出发，去食堂，距离11.8米，预计24秒到达。 |
| long#5 | 到哪了 | get_navigation_status | 1.05 | 3091 | 5/0/0 | 正在去食堂的路上，已经走了20秒，还剩7.1米，预计14秒到。 |
| long#6 | 还要多久 | — | 0.35 | 3127 | 6/0/0 | 还剩7.1米，预计14秒就到了。 |
| long#7 | 中央大道在施工 | find_road, close_road | 1.9 | 3334 | 7/0/0 | 已收到，中央大道因施工已封闭，我之后会绕开。 |
| long#8 | 还有电吗 | get_robot_state | 0.73 | 3465 | 8/0/0 | 还有76%的电量，放心用！ |
| long#9 | 停下 | cancel_navigation | 0.6 | 3528 | 9/0/0 | 已停下，任务已取消。 |
| long#10 | 我们现在在哪 | get_robot_state | 0.74 | 3637 | 10/0/0 | 我们现在在西门附近，靠近中心路口。 |
| long#11 | 北侧林荫道堵住了 | find_road, close_road | 2.13 | 3852 | 11/0/0 | 已收到，北侧林荫道因堵车已封闭，我之后会绕开。 |
| long#12 | 去西门要多久 | find_place, preview_route | 1.59 | 4086 | 12/0/0 | 去西门要10秒，距离5米，不过因为施工和堵车，路线有点绕。 |
| long#13 | 那就去西门吧 | start_navigation | 0.91 | 4174 | 13/0/0 | 已出发去西门，距离5米，预计10秒到达。 |
| long#14 | 到哪了 | get_navigation_status | 0.96 | 4492 | 14/0/0 | 正在去西门的路上，还剩3米，预计6秒到。 |
| long#15 | [事件] task_finished | — | 1.28 | 3578 | 15/0/0 | 已到达西门，任务完成！ |
| long#16 | 我们现在在哪 | — | 0.45 | 4753 | 16/0/0 | 我们现在在西门，已经顺利到达啦。 |
| long#17 | 中央大道修好了 | find_road, reopen_road | 1.78 | 4963 | 17/0/0 | 中央大道已恢复通行，现在可以正常经过了。 |
| long#18 | 刚才说堵住的那条路也通了 | find_road, reopen_road | 1.93 | 5188 | 18/0/0 | 北侧林荫道也已恢复通行，现在可以正常经过了。 |
| long#19 | 带我去图书馆 | find_place, preview_route, start_navigation | 2.55 | 5538 | 19/0/0 | 已出发去图书馆，距离22.8米，预计46秒到达。 |
| long#20 | 改去东门 | find_place | 1.15 | 5651 | 20/0/0 | 当前任务是去图书馆，要改去东门吗？确认后我将取消原任务并规划新路线。 |
| long#21 | 对，不去图书馆了 | cancel_navigation, preview_route, start_navigation | 2.11 | 5906 | 21/0/0 | 已取消去图书馆的任务，现在出发去东门，距离27米，预计54秒到达。 |
| long#22 | 到哪了 | get_navigation_status | 1.29 | 6359 | 22/0/0 | 正在去东门的路上，已经走了20秒，还剩16.2米，预计32秒到。 |
| long#23 | 停下 | cancel_navigation | 0.67 | 6438 | 23/0/0 | 已停下，任务已取消。 |
| long#24 | 还有电吗 | get_robot_state | 0.86 | 6575 | 24/0/0 | 还有76%的电量，可以继续使用。 |
| long#25 | 现在有哪些路是封着的 | — | 0.23 | 6603 | 25/0/0 | 目前没有封路。 |
| long#26 | 我一开始问的是去哪儿的距离来着 | — | 0.63 | 6626 | 26/0/0 | 你一开始问的是东门离这儿多远，我告诉你距离是22米，走44秒就到了。 |
| long#27 | 好，就带我去那里 | start_navigation | 1.01 | 6718 | 27/0/0 | 已出发去东门，距离27米，预计54秒到达。 |
| long#28 | 我第二个问的是哪个地方 | — | 0.58 | 6751 | 28/0/0 | 你第二个问的是“图书馆是什么地方”，我告诉你图书馆是北区的图书馆，门口有个小广场。 |
