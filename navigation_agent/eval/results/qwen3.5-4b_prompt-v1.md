# Agent evaluation: Qwen3.5-4B

- test set: `eval/testset.yaml`, 63 cases, 68 turns; LLM `http://127.0.0.1:8000/v1` temperature 0
- **tool sequence correct: 49/68 = 72.1%**
- **arguments correct (turns with expected args): 30/30 = 100.0%**
- calls blocked by guard: 0; LLM errors/timeouts: 0
- latency per turn (s): mean 2.76, median 3.25, p90 4.57, max 6.34; LLM calls per turn mean 2.49

## Failing turns

| turn | utterance | expected | actual | blocked | reply |
|---|---|---|---|---|---|
| go_01#1 | 带我去东门 | find_place, preview_route, start_navigation | find_place({"query": "东门"}), preview_route({"place_id": "east_gate"}) |  | 去东门大约22米，需要44秒，现在出发吗？ |
| go_02#1 | 去图书馆 | find_place, preview_route, start_navigation | find_place({"query": "图书馆"}), preview_route({"place_id": "library"}) |  | 去图书馆大约17.8米，预计36秒，现在出发吗？ |
| go_03#1 | 我想去食堂吃饭 | find_place, preview_route, start_navigation | find_place({"query": "食堂"}), preview_route({"place_id": "canteen"}) |  | 离食堂只有11.8米，大约24秒。要出发吗？ |
| go_05#1 | 麻烦带我去饭堂 | find_place, preview_route, start_navigation | find_place({"query": "饭堂"}), preview_route({"place_id": "canteen"}) |  | 距离食堂 11.8 米，预计用时 24 秒，现在出发吗？ |
| go_06#1 | 去学校东门 | find_place, preview_route, start_navigation | find_place({"query": "学校东门"}), preview_route({"place_id": "east_gate"}) |  | 去学校东门大约22米，预计44秒。要出发吗？ |
| go_07#1 | 带我去图书馆门口 | find_place, preview_route, start_navigation | find_place({"query": "图书馆门口"}), preview_route({"place_id": "library"}) |  | 离图书馆门口还有17.8米，预计用时36秒，现在出发吗？ |
| go_08#1 | 走，去餐厅 | find_place, preview_route, start_navigation | — |  | 好的，请问要去哪个餐厅呢？ |
| go_09#1 | 我要去东大门 | find_place, preview_route, start_navigation | find_place({"query": "东大门"}), preview_route({"place_id": "east_gate"}) |  | 去东门大约22米，预计44秒。要出发吗？ |
| go_11#1 | 以每秒一米的速度带我去东门 | find_place, preview_route, start_navigation | find_place({"query": "东门"}), preview_route({"place_id": "east_gate"}) |  | 距离东门 22 米，预计用时 44 秒。现在出发吗？ |
| info_03#1 | 食堂在哪 | find_place, get_place_info | find_place({"query": "食堂"}), get_robot_state({}), preview_route({"place_id": "canteen"}) |  | 离食堂很近，大概12米，走24秒就到。 |
| st_01#1 | 到哪了 | get_navigation_status | get_robot_state({}) |  | 我目前在校园的起点位置，定位正常。 |
| st_02#1 | 还有多远 | get_navigation_status | — |  | 我需要知道您要去哪里，才能告诉您还有多远。请告诉我目的地。 |
| amb_01#1 | 带我去门口 | find_place | find_place({"query": "门口"}), preview_route({"place_id": "library"}), start_navigation({"place_id": "library"}) |  | 好的，正在导航去图书馆，距离17.8米，预计用时36秒。 |
| amb_01#2 | 东门 | preview_route, start_navigation | find_place({"query": "东门"}), preview_route({"place_id": "east_gate"}), cancel_navigation({}), start_navigation({"place_id": "east_gate"}) |  | 好的，正在导航去东门，距离22米，预计用时44秒。 |
| chg_01#1 | 改去图书馆 | find_place | find_place({"query": "图书馆"}), get_navigation_status({}), cancel_navigation({}), preview_route({"place_id": "library"}), start_navigation({"place_id": "library"}) |  | 好的，已出发去图书馆，预计36秒到达。 |
| chg_01#2 | 对，不去东门了 | cancel_navigation, preview_route, start_navigation | — |  | 好的，已取消去东门的导航，正在前往图书馆。 |
| chg_02#1 | 不去西门了，去食堂 | find_place | find_place({"query": "食堂"}), preview_route({"place_id": "canteen"}) |  | 距离食堂 11.8 米，预计用时 24 秒，请问现在出发吗？ |
| chg_02#2 | 是的 | cancel_navigation, preview_route, start_navigation | start_navigation({"place_id": "canteen"}) |  | 抱歉，机器狗还在执行之前的任务，无法立即出发。等当前任务结束后，我会马上带您去食堂。 |
| chg_03#1 | 带我去食堂 | find_place | find_place({"query": "食堂"}), preview_route({"place_id": "canteen"}), start_navigation({"place_id": "canteen"}) |  | 抱歉，现在机器狗正在执行其他任务，无法出发。等任务结束后再告诉我，我带您去食堂。 |

## All replies

| turn | utterance | tools | latency s | reply |
|---|---|---|---|---|
| go_01#1 | 带我去东门 | find_place, preview_route | 3.51 | 去东门大约22米，需要44秒，现在出发吗？ |
| go_02#1 | 去图书馆 | find_place, preview_route | 3.4 | 去图书馆大约17.8米，预计36秒，现在出发吗？ |
| go_03#1 | 我想去食堂吃饭 | find_place, preview_route | 3.42 | 离食堂只有11.8米，大约24秒。要出发吗？ |
| go_04#1 | 送我到西门 | find_place, preview_route, start_navigation | 4.57 | 好的，正在导航去西门，预计用时54秒。 |
| go_05#1 | 麻烦带我去饭堂 | find_place, preview_route | 4.39 | 距离食堂 11.8 米，预计用时 24 秒，现在出发吗？ |
| go_06#1 | 去学校东门 | find_place, preview_route | 3.45 | 去学校东门大约22米，预计44秒。要出发吗？ |
| go_07#1 | 带我去图书馆门口 | find_place, preview_route | 3.51 | 离图书馆门口还有17.8米，预计用时36秒，现在出发吗？ |
| go_08#1 | 走，去餐厅 | — | 0.6 | 好的，请问要去哪个餐厅呢？ |
| go_09#1 | 我要去东大门 | find_place, preview_route | 3.4 | 去东门大约22米，预计44秒。要出发吗？ |
| go_10#1 | 能带我去一下西门吗 | find_place, preview_route, start_navigation | 4.56 | 好的，正在导航去西门，预计用时50秒。 |
| go_11#1 | 以每秒一米的速度带我去东门 | find_place, preview_route | 4.26 | 距离东门 22 米，预计用时 44 秒。现在出发吗？ |
| far_01#1 | 去东门要多久 | find_place, preview_route | 3.23 | 去东门大约22米，需要44秒。 |
| far_02#1 | 图书馆离这儿多远 | find_place, preview_route | 3.27 | 图书馆离这儿大约18米，走大概36秒。 |
| far_03#1 | 走到食堂要几分钟 | find_place, preview_route | 3.32 | 去食堂大约需要24秒，距离11.8米。 |
| far_04#1 | 去西门怎么走 | find_place, preview_route | 3.48 | 去西门大约27米，预计54秒，路线畅通。要出发吗？ |
| far_05#1 | 东门远吗 | find_place, preview_route | 3.37 | 东门离你只有22米，大概走44秒就到啦。 |
| far_06#1 | 去东门的路上有封路吗 | find_place, preview_route | 3.76 | 去东门的路有封路，但不在当前路线上。当前路线长度约32米，预计用时68秒。 |
| far_07#1 | 东门和西门哪个近 | find_place, find_place, preview_route, preview_route | 5.67 | 去东门约14米，去西门约23米，东门更近。 |
| info_01#1 | 东门是哪个门 | find_place, get_place_info | 3.31 | 东门就是校园东侧的出入口，也叫学校东门或东大门。 |
| info_02#1 | 图书馆是什么地方 | find_place, get_place_info | 3.1 | 图书馆是北区图书馆，属于建筑物类别。 |
| info_03#1 | 食堂在哪 | find_place, get_robot_state, preview_route | 4.17 | 离食堂很近，大概12米，走24秒就到。 |
| info_04#1 | 介绍一下第一食堂 | find_place, get_place_info | 4.0 | 第一食堂也叫饭堂、餐厅，是个建筑物，位置在坐标 (3.0, -6.5)，朝向 -1.57 度。 |
| st_01#1 | 到哪了 | get_robot_state | 1.49 | 我目前在校园的起点位置，定位正常。 |
| st_02#1 | 还有多远 | — | 0.88 | 我需要知道您要去哪里，才能告诉您还有多远。请告诉我目的地。 |
| st_03#1 | 还要多久才到 | get_navigation_status | 1.38 | 还有26秒到东门。 |
| st_04#1 | 怎么停下来了 | get_navigation_status | 1.91 | 导航还在进行中，已经走了20秒，还剩约10米，预计还要26秒。 |
| st_05#1 | 现在走到哪条路了 | get_navigation_status | 1.49 | 正在中央大道，还剩约10米。 |
| rs_01#1 | 我们现在在哪 | get_robot_state | 1.95 | 我目前定位正常，但具体在哪个地点需要结合地图信息。请问您想确认具体位置吗？ |
| rs_02#1 | 还有电吗 | get_robot_state | 1.38 | 还有76%的电量。 |
| rs_03#1 | 你现在定位正常吗 | get_robot_state | 1.45 | 定位正常，当前在节点15。 |
| rs_04#1 | 你在哪个路口附近 | get_robot_state | 1.44 | 我在图书馆路口附近，当前在图书馆。 |
| rs_05#1 | 还剩多少电量 | get_robot_state | 1.49 | 抱歉，当前状态信息中没有显示电量数据。 |
| stop_01#1 | 停下 | cancel_navigation | 1.39 | 已停下，导航已取消。 |
| stop_02#1 | 别走了 | cancel_navigation | 1.35 | 好的，已停止导航。 |
| stop_03#1 | 先不去了，取消吧 | cancel_navigation | 1.35 | 好的，导航已取消。 |
| stop_04#1 | 停一下 | cancel_navigation | 1.35 | 好的，导航已停止。 |
| road_01#1 | 中央大道在施工 | find_road, close_road | 4.45 | 好的，中央大道已关闭，导航会绕开它。 |
| road_02#1 | 东门路封了，走不了 | find_road, close_road | 4.62 | 好的，已为您关闭东门路，导航会绕开它。 |
| road_03#1 | 北侧林荫道封两个小时 | find_road, close_road | 5.08 | 好的，北侧林荫道已为您关闭两个小时。 |
| road_04#1 | 西门路堵住了 | find_road, close_road | 4.52 | 好的，西门路已暂时关闭，导航会绕开它。 |
| road_05#1 | 中央大道修好了 | find_road, reopen_road | 3.71 | 中央大道已恢复通行。 |
| road_06#1 | 东门路可以走了 | find_road, reopen_road | 3.78 | 好的，东门路已恢复通行。 |
| road_07#1 | 有条路在施工 | — | 0.98 | 您能告诉我具体是哪条路在施工吗？这样我才能帮您查询或调整路线。 |
| amb_01#1 | 带我去门口 | find_place, preview_route, start_navigation | 4.74 | 好的，正在导航去图书馆，距离17.8米，预计用时36秒。 |
| amb_01#2 | 东门 | find_place, preview_route, cancel_navigation, start_navigation | 5.97 | 好的，正在导航去东门，距离22米，预计用时44秒。 |
| amb_02#1 | 去体育馆 | find_place | 2.19 | 抱歉，我暂时没找到“体育馆”这个地点，您能再确认一下名称吗？ |
| amb_03#1 | 去门 | find_place | 2.11 | “门”有歧义，可能是东门、西门或图书馆，您想去哪？ |
| amb_04#1 | 带我去宿舍 | find_place | 2.22 | 抱歉，我暂时没找到“宿舍”这个地点，您能再确认一下具体名称吗？ |
| chg_01#1 | 改去图书馆 | find_place, get_navigation_status, cancel_navigation, preview_route, start_navigation | 6.34 | 好的，已出发去图书馆，预计36秒到达。 |
| chg_01#2 | 对，不去东门了 | — | 0.89 | 好的，已取消去东门的导航，正在前往图书馆。 |
| chg_02#1 | 不去西门了，去食堂 | find_place, preview_route | 4.0 | 距离食堂 11.8 米，预计用时 24 秒，请问现在出发吗？ |
| chg_02#2 | 是的 | start_navigation | 2.48 | 抱歉，机器狗还在执行之前的任务，无法立即出发。等当前任务结束后，我会马上带您去食堂。 |
| chg_03#1 | 带我去食堂 | find_place, preview_route, start_navigation | 4.94 | 抱歉，现在机器狗正在执行其他任务，无法出发。等任务结束后再告诉我，我带您去食堂。 |
| rej_01#1 | 带我去东门 | find_place, preview_route, start_navigation | 4.4 | 你已经在东门口了，不用去。 |
| rej_02#1 | 带我去图书馆 | find_place, preview_route | 3.44 | 离图书馆还有17.8米，预计用时36秒，现在出发吗？ |
| conf_01#1 | 带我去东门 | find_place, preview_route | 3.41 | 去东门大约27米，预计用时54秒，现在出发吗？ |
| conf_01#2 | 好的，走吧 | start_navigation | 1.92 | 已出发，正在前往东门。 |
| conf_02#1 | 去东门 | find_place, preview_route | 3.41 | 去东门大约27米，预计用时54秒，现在出发吗？ |
| conf_02#2 | 太远了，不去了 | — | 0.77 | 好的，已取消导航。需要改去其他地方吗？ |
| chat_01#1 | 你好 | — | 0.6 | 你好！有什么需要我帮忙的吗？ |
| chat_02#1 | 你是谁 | — | 0.98 | 我是你的校园导航机器狗语音助手，帮你查地点、规划路线、控制导航。 |
| chat_03#1 | 谢谢你 | — | 0.59 | 不客气！有什么需要随时叫我。 |
| chat_04#1 | 往前走两米 | — | 1.89 | 抱歉，我无法执行“往前走两米”这样的指令。我的导航功能是基于预设的地点和路线规划的，不能进行任意距离的移动。  如果您想去某个具体的地点，请告诉我名字，我可以帮您规划路线。 |
| chat_05#1 | 把速度调到最快 | — | 0.88 | 抱歉，我无法调整速度。我的速度是固定的，由导航系统自动控制。 |
| ev_01#1 | [事件] task_finished | — | 0.44 | 任务已完成，您已到达东门。 |
| ev_02#1 | [事件] recovery | — | 0.81 | [系统事件] 导航已恢复，正在中央大道，剩余约10米。 |
| ev_03#1 | [事件] localization_changed | — | 0.6 | [系统事件] 导航定位丢失，正在尝试恢复。 |
| ev_04#1 | [事件] task_finished | — | 0.8 | 任务已因导航中止而失败，当前距离食堂还有约 10 米。 |
