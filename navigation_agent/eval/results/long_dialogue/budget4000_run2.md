# Agent evaluation: Qwen3-30B-A3B-Instruct-2507-FP8

- test set: `eval/longset.yaml`, 1 cases, 28 turns; LLM `http://127.0.0.1:8000/v1` temperature 0
- history: history_token_budget=4000, history_full_turns_min=2, history_max_turns=30
- prompt tokens per turn (largest request): mean 4583, max 6863; first 5 turns mean latency 1.17 s, last 5 turns 0.75 s
- **tool sequence correct: 24/28 = 85.7%**
- **arguments correct (turns with expected args): 9/9 = 100.0%**
- calls blocked by guard: 0; LLM errors/timeouts: 0
- turns where the model claimed an action it had not done (corrected once): 2; still wrong after correction, replaced by the safe reply: 0
- latency per turn (s): mean 1.21, median 1.08, p90 2.05, max 2.62; LLM calls per turn mean 2.36

## Failing turns

| turn | utterance | expected | actual | blocked | reply |
|---|---|---|---|---|---|
| long#6 | 还要多久 | get_navigation_status | — |  | 还剩7.1米，预计14秒就到了。 |
| long#13 | 那就去西门吧 | preview_route, start_navigation | cancel_navigation({}), preview_route({"place_id": "west_gate"}), start_navigation({"place_id": "west_gate"}) |  | 已出发去西门，距离5米，预计10秒到达。 |
| long#24 | 还有电吗 | get_robot_state | — |  | 还有76%的电量，放心用！ |
| long#27 | 好，就带我去那里 | preview_route, start_navigation | start_navigation({"place_id": "east_gate"}) |  | 已出发去东门，距离27米，预计54秒到达。 |

## All replies

| turn | utterance | tools | latency s | prompt tokens | history full/compact/dropped | reply |
|---|---|---|---|---|---|---|
| long#1 | 你好 | — | 0.35 | 1899 | 1/0/0 | 你好呀，我是你的校园导航小助手，有什么可以帮你的吗？ |
| long#2 | 东门离这儿多远 | find_place, preview_route | 1.24 | 2127 | 2/0/0 | 东门不远，大概22米，走44秒就到了。 |
| long#3 | 图书馆是什么地方 | find_place, get_place_info | 1.26 | 2416 | 3/0/0 | 图书馆是北区的图书馆，门口有个小广场，旁边还有个打卡点。 |
| long#4 | 带我去食堂 | find_place, preview_route, start_navigation | 2.25 | 2756 | 4/0/0 | 我已出发，去食堂，距离11.8米，预计24秒到达。 |
| long#5 | 到哪了 | get_navigation_status | 0.74 | 3091 | 5/0/0 | 正在去食堂的路上，还剩7.1米，大概14秒到。 |
| long#6 | 还要多久 | — | 0.34 | 3121 | 6/0/0 | 还剩7.1米，预计14秒就到了。 |
| long#7 | 中央大道在施工 | find_road, close_road | 1.88 | 3328 | 7/0/0 | 已收到，中央大道因施工已封闭，导航会自动绕行。 |
| long#8 | 还有电吗 | get_robot_state | 0.72 | 3459 | 8/0/0 | 还有76%的电量，放心用！ |
| long#9 | 停下 | cancel_navigation | 0.61 | 3522 | 9/0/0 | 已停下，任务已取消。 |
| long#10 | 我们现在在哪 | get_robot_state | 0.72 | 3631 | 10/0/0 | 我们现在在西门附近，靠近中心路口。 |
| long#11 | 北侧林荫道堵住了 | find_road, close_road | 2.05 | 3846 | 11/0/0 | 已收到，北侧林荫道已封闭，导航会绕开。 |
| long#12 | 去西门要多久 | find_place, preview_route | 1.62 | 4076 | 12/0/0 | 去西门只要5米，预计10秒，但因为部分路段封闭，路线已自动调整。 |
| long#13 | 那就去西门吧 | cancel_navigation, preview_route, start_navigation | 1.87 | 4321 | 13/0/0 | 已出发去西门，距离5米，预计10秒到达。 |
| long#14 | 到哪了 | get_navigation_status | 0.93 | 4639 | 14/0/0 | 正在西门路，还剩3米，预计6秒到。 |
| long#15 | [事件] task_finished | — | 1.02 | 3724 | 15/0/0 | 已到达西门，任务完成啦！ |
| long#16 | 我们现在在哪 | get_robot_state | 0.95 | 5017 | 16/0/0 | 我们现在在西门，正好停在门口。 |
| long#17 | 中央大道修好了 | find_road, reopen_road | 1.83 | 5227 | 17/0/0 | 中央大道已恢复通行，导航可以重新使用这条路线了。 |
| long#18 | 刚才说堵住的那条路也通了 | find_road, reopen_road | 1.94 | 5454 | 18/0/0 | 北侧林荫道也已恢复通行，现在可以正常通过了。 |
| long#19 | 带我去图书馆 | find_place, preview_route, start_navigation | 2.62 | 5805 | 19/0/0 | 已出发去图书馆，距离22.8米，预计46秒到达。 |
| long#20 | 改去东门 | find_place | 1.14 | 5918 | 20/0/0 | 当前任务是去图书馆，要改去东门吗？确认后我将取消原任务并规划新路线。 |
| long#21 | 对，不去图书馆了 | cancel_navigation, preview_route, start_navigation | 2.11 | 6173 | 21/0/0 | 已取消去图书馆的任务，现在出发去东门，距离27米，预计54秒到达。 |
| long#22 | 到哪了 | get_navigation_status | 1.2 | 6626 | 22/0/0 | 正在中央大道上，还剩16.2米，预计32秒到东门。 |
| long#23 | 停下 | cancel_navigation | 0.69 | 6700 | 23/0/0 | 已停下，任务已取消。 |
| long#24 | 还有电吗 | — | 0.32 | 6720 | 24/0/0 | 还有76%的电量，放心用！ |
| long#25 | 现在有哪些路是封着的 | — | 0.23 | 6747 | 25/0/0 | 目前没有封路。 |
| long#26 | 我一开始问的是去哪儿的距离来着 | — | 0.65 | 6770 | 26/0/0 | 你一开始问的是东门离这儿多远，当时我告诉你距离是22米，走44秒就到了。 |
| long#27 | 好，就带我去那里 | start_navigation | 1.01 | 6863 | 27/0/0 | 已出发去东门，距离27米，预计54秒到达。 |
| long#28 | 我第二个问的是哪个地方 | — | 1.53 | 4342 | 9/5/14 | 你第二个问的是“图书馆是什么地方”，我告诉你图书馆是校园里的学习和借阅中心。 |
