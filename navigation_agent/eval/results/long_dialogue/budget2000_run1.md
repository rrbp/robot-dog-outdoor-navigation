# Agent evaluation: Qwen3-30B-A3B-Instruct-2507-FP8

- test set: `eval/longset.yaml`, 1 cases, 28 turns; LLM `http://127.0.0.1:8000/v1` temperature 0
- history: history_token_budget=2000, history_full_turns_min=2, history_max_turns=30; overrides: history_token_budget=2000
- prompt tokens per turn (largest request): mean 3658, max 4609; first 5 turns mean latency 1.25 s, last 5 turns 1.04 s
- **tool sequence correct: 26/28 = 92.9%**
- **arguments correct (turns with expected args): 9/9 = 100.0%**
- calls blocked by guard: 0; LLM errors/timeouts: 0
- turns where the model claimed an action it had not done (corrected once): 3; still wrong after correction, replaced by the safe reply: 0
- latency per turn (s): mean 1.29, median 1.21, p90 2.11, max 2.98; LLM calls per turn mean 2.54

## Failing turns

| turn | utterance | expected | actual | blocked | reply |
|---|---|---|---|---|---|
| long#6 | 还要多久 | get_navigation_status | — |  | 还剩7.1米，预计14秒就到食堂啦！ |
| long#13 | 那就去西门吧 | preview_route, start_navigation | cancel_navigation({}), preview_route({"place_id": "west_gate"}), start_navigation({"place_id": "west_gate"}) |  | 已出发，去西门，5米，10秒就到！ |

## All replies

| turn | utterance | tools | latency s | prompt tokens | history full/compact/dropped | reply |
|---|---|---|---|---|---|---|
| long#1 | 你好 | — | 0.35 | 1899 | 1/0/0 | 你好呀，我是你的校园导航小助手，有什么可以帮你的吗？ |
| long#2 | 东门离这儿多远 | find_place, preview_route | 1.24 | 2127 | 2/0/0 | 东门不远，大概22米，走44秒就到了。 |
| long#3 | 图书馆是什么地方 | find_place, get_place_info | 1.27 | 2416 | 3/0/0 | 图书馆是北区的图书馆，门口有个小广场，旁边还有个打卡点。 |
| long#4 | 带我去食堂 | find_place, preview_route, start_navigation | 2.45 | 2757 | 4/0/0 | 已出发，11.8米，24秒就到食堂啦！ |
| long#5 | 到哪了 | get_navigation_status | 0.96 | 3089 | 5/0/0 | 正在食堂路，还剩7.1米，大概14秒就到啦！ |
| long#6 | 还要多久 | — | 0.37 | 3120 | 6/0/0 | 还剩7.1米，预计14秒就到食堂啦！ |
| long#7 | 中央大道在施工 | find_road, close_road | 1.87 | 3329 | 7/0/0 | 中央大道施工路段已封路，我之后会绕开走。 |
| long#8 | 还有电吗 | get_robot_state | 0.73 | 3459 | 8/0/0 | 还有76%的电，放心用！ |
| long#9 | 停下 | cancel_navigation | 0.6 | 3522 | 9/0/0 | 已停下，任务已取消。 |
| long#10 | 我们现在在哪 | get_robot_state | 0.77 | 3631 | 10/0/0 | 我们现在在中心路口附近，电量还剩76%。 |
| long#11 | 北侧林荫道堵住了 | find_road, close_road | 2.11 | 3849 | 11/0/0 | 北侧林荫道堵住的路段已封路，我之后会绕开走。 |
| long#12 | 去西门要多久 | find_place, preview_route | 1.61 | 4083 | 12/0/0 | 去西门只要5米，10秒就到，不过要绕开施工和堵路的路段。 |
| long#13 | 那就去西门吧 | cancel_navigation, preview_route, start_navigation | 1.87 | 4329 | 13/0/0 | 已出发，去西门，5米，10秒就到！ |
| long#14 | 到哪了 | get_navigation_status | 1.44 | 4358 | 3/3/8 | 正在西门路，还剩3米，6秒就到西门了。 |
| long#15 | [事件] task_finished | — | 0.91 | 2490 | 4/3/8 | 已到达西门，任务完成！ |
| long#16 | 我们现在在哪 | get_robot_state | 0.92 | 3782 | 5/3/8 | 我们现在在西门，电量还剩76%。 |
| long#17 | 中央大道修好了 | find_road, reopen_road | 1.74 | 3994 | 6/3/8 | 中央大道的路段已恢复通行，现在可以正常经过了。 |
| long#18 | 刚才说堵住的那条路也通了 | find_road, reopen_road | 1.89 | 4221 | 7/3/8 | 北侧林荫道的路段也已恢复通行，现在可以正常经过了。 |
| long#19 | 带我去图书馆 | find_place, preview_route, start_navigation | 2.52 | 4576 | 8/3/8 | 已出发，去图书馆，22.8米，约46秒就到！ |
| long#20 | 改去东门 | find_place | 1.54 | 4609 | 3/2/15 | 您要改去东门吗？当前任务是去图书馆，确认后我将取消并导航至东门。 |
| long#21 | 对，不去图书馆了 | cancel_navigation, preview_route, start_navigation | 1.91 | 3473 | 4/2/15 | 已取消去图书馆的任务，现在出发去东门，27米，约54秒到达。 |
| long#22 | 到哪了 | get_navigation_status | 1.17 | 3925 | 5/2/15 | 正在中央大道上，已走了一段，还剩16.2米，约32秒到东门。 |
| long#23 | 停下 | cancel_navigation | 0.64 | 4004 | 6/2/15 | 已停下，当前任务已取消。 |
| long#24 | 还有电吗 | get_robot_state | 0.74 | 4142 | 7/2/15 | 电量还剩76%，够用。 |
| long#25 | 现在有哪些路是封着的 | get_navigation_status | 0.9 | 4515 | 8/2/15 | 目前没有封路，所有路段都可通行。 |
| long#26 | 我一开始问的是去哪儿的距离来着 | — | 0.33 | 4544 | 9/2/15 | 您一开始问的是“东门离这儿多远”。 |
| long#27 | 好，就带我去那里 | find_place, preview_route, start_navigation | 2.98 | 4572 | 5/2/20 | 已出发，去东门，27米，约54秒到达。 |
| long#28 | 我第二个问的是哪个地方 | — | 0.27 | 3613 | 6/2/20 | 您第二个问的是“图书馆是什么地方”。 |
