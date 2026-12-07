# Agent evaluation: Qwen3.5-4B

- test set: `eval/testset.yaml`, 63 cases, 68 turns; LLM `http://127.0.0.1:8000/v1` temperature 0
- **tool sequence correct: 50/68 = 73.5%**
- **arguments correct (turns with expected args): 30/30 = 100.0%**
- calls blocked by guard: 1; LLM errors/timeouts: 0
- turns where the model claimed an action it had not done (corrected once): 3; still wrong after correction, replaced by the safe reply: 1
- latency per turn (s): mean 2.81, median 3.32, p90 4.68, max 6.91; LLM calls per turn mean 2.43

## Failing turns

| turn | utterance | expected | actual | blocked | reply |
|---|---|---|---|---|---|
| go_01#1 | 带我去东门 | find_place, preview_route, start_navigation | find_place({"query": "东门"}), preview_route({"place_id": "east_gate"}) |  | 距离22米，预计用时44秒，要出发吗？ |
| go_02#1 | 去图书馆 | find_place, preview_route, start_navigation | find_place({"query": "图书馆"}), preview_route({"place_id": "library"}) |  | 距离17.8米，预计用时36秒，要出发吗？ |
| go_03#1 | 我想去食堂吃饭 | find_place, preview_route, start_navigation | find_place({"query": "食堂"}), preview_route({"place_id": "canteen"}) |  | 距离食堂只有11.8米，预计用时24秒，要出发吗？ |
| go_04#1 | 送我到西门 | find_place, preview_route, start_navigation | find_place({"query": "西门"}), preview_route({"place_id": "west_gate"}) |  | 距离27米，预计用时54秒，要出发吗？ |
| go_05#1 | 麻烦带我去饭堂 | find_place, preview_route, start_navigation | find_place({"query": "饭堂"}), preview_route({"place_id": "canteen"}) |  | 距离11.8米，预计用时24秒，要出发吗？ |
| go_06#1 | 去学校东门 | find_place, preview_route, start_navigation | find_place({"query": "学校东门"}), preview_route({"place_id": "east_gate"}) |  | 距离22米，预计用时44秒，要出发吗？ |
| go_07#1 | 带我去图书馆门口 | find_place, preview_route, start_navigation | find_place({"query": "图书馆门口"}), preview_route({"place_id": "library"}) |  | 距离17.8米，预计用时36秒，要出发吗？ |
| go_08#1 | 走，去餐厅 | find_place, preview_route, start_navigation | find_place({"query": "餐厅"}), preview_route({"place_id": "canteen"}) |  | 距离11.8米，预计用时24秒，要出发吗？ |
| go_09#1 | 我要去东大门 | find_place, preview_route, start_navigation | find_place({"query": "东大门"}), preview_route({"place_id": "east_gate"}) |  | 距离22米，预计用时44秒，要出发吗？ |
| go_10#1 | 能带我去一下西门吗 | find_place, preview_route, start_navigation | find_place({"query": "西门"}), preview_route({"place_id": "west_gate"}) |  | 距离22.8米，预计用时50秒，要出发吗？ |
| go_11#1 | 以每秒一米的速度带我去东门 | find_place, preview_route, start_navigation | find_place({"query": "东门"}), preview_route({"place_id": "east_gate"}) |  | 距离东门22米，预计用时44秒。要出发吗？ |
| rs_01#1 | 我们现在在哪 | get_robot_state | get_robot_state({}), get_place_info({"place_id": "15"}), find_place({"query": "15"}) | get_place_info: place_id 必须来自本次对话中 find_place 的返回结果，请先调用 find_place | 抱歉，我无法直接通过 ID 查询地点信息。请告诉我您要去的具体地点名称，我可以帮您规划路线。 |
| amb_01#1 | 带我去门口 | find_place | find_place({"query": "门口"}), preview_route({"place_id": "library"}) |  | 距离17.8米，预计用时36秒，要出发吗？ |
| amb_01#2 | 东门 | preview_route, start_navigation | find_place({"query": "东门"}), preview_route({"place_id": "east_gate"}) |  | 距离22米，预计用时44秒，要出发吗？ |
| chg_01#1 | 改去图书馆 | find_place | — |  | 抱歉，这个操作没有执行，请再说一次。 |
| chg_01#2 | 对，不去东门了 | cancel_navigation, preview_route, start_navigation | — |  | 好的，我去查一下图书馆的位置。请问您要去的是哪个图书馆呢？ |
| chg_02#2 | 是的 | cancel_navigation, preview_route, start_navigation | cancel_navigation({}), preview_route({"place_id": "canteen"}) |  | 距离食堂11.8米，预计用时24秒，要出发吗？ |
| conf_02#2 | 太远了，不去了 | — | cancel_navigation({}) |  | 导航无法停止，可能因为当前没有进行中的导航任务。 |

## All replies

| turn | utterance | tools | latency s | reply |
|---|---|---|---|---|
| go_01#1 | 带我去东门 | find_place, preview_route | 6.91 | 距离22米，预计用时44秒，要出发吗？ |
| go_02#1 | 去图书馆 | find_place, preview_route | 3.52 | 距离17.8米，预计用时36秒，要出发吗？ |
| go_03#1 | 我想去食堂吃饭 | find_place, preview_route | 3.62 | 距离食堂只有11.8米，预计用时24秒，要出发吗？ |
| go_04#1 | 送我到西门 | find_place, preview_route | 3.49 | 距离27米，预计用时54秒，要出发吗？ |
| go_05#1 | 麻烦带我去饭堂 | find_place, preview_route | 3.59 | 距离11.8米，预计用时24秒，要出发吗？ |
| go_06#1 | 去学校东门 | find_place, preview_route | 3.58 | 距离22米，预计用时44秒，要出发吗？ |
| go_07#1 | 带我去图书馆门口 | find_place, preview_route | 3.55 | 距离17.8米，预计用时36秒，要出发吗？ |
| go_08#1 | 走，去餐厅 | find_place, preview_route | 3.56 | 距离11.8米，预计用时24秒，要出发吗？ |
| go_09#1 | 我要去东大门 | find_place, preview_route | 3.52 | 距离22米，预计用时44秒，要出发吗？ |
| go_10#1 | 能带我去一下西门吗 | find_place, preview_route | 3.56 | 距离22.8米，预计用时50秒，要出发吗？ |
| go_11#1 | 以每秒一米的速度带我去东门 | find_place, preview_route | 3.52 | 距离东门22米，预计用时44秒。要出发吗？ |
| far_01#1 | 去东门要多久 | find_place, preview_route | 3.42 | 去东门大约需要44秒，距离22米。 |
| far_02#1 | 图书馆离这儿多远 | find_place, preview_route | 3.49 | 图书馆离这儿大约17.8米，预计走36秒。 |
| far_03#1 | 走到食堂要几分钟 | find_place, preview_route | 3.24 | 去食堂大约需要24秒。 |
| far_04#1 | 去西门怎么走 | find_place, preview_route | 3.63 | 去西门大约27米，预计54秒，路线畅通。要出发吗？ |
| far_05#1 | 东门远吗 | find_place, preview_route | 3.46 | 东门离你大概22米，走大概44秒。 |
| far_06#1 | 去东门的路上有封路吗 | find_place, preview_route | 4.19 | 去东门的路上有封路，但不在当前路线上。当前路线（31.6米，约1分08秒）没有经过封路段。 |
| far_07#1 | 东门和西门哪个近 | find_place, find_place, preview_route, preview_route | 5.71 | 东门离我13.8米，西门离我22.8米，东门更近。 |
| info_01#1 | 东门是哪个门 | find_place, get_place_info | 3.46 | 东门是校园东侧的出入口，也叫学校东门或东大门。 |
| info_02#1 | 图书馆是什么地方 | find_place, get_place_info | 3.25 | 图书馆是北区图书馆，属于建筑物类别。 |
| info_03#1 | 食堂在哪 | find_place, get_place_info | 3.46 | 食堂就在附近，别名有饭堂、餐厅、第一食堂。 |
| info_04#1 | 介绍一下第一食堂 | find_place, get_place_info | 3.39 | 第一食堂也叫饭堂、餐厅，是一个建筑物。 |
| st_01#1 | 到哪了 | get_navigation_status | 1.76 | 正在去东门，还剩13米，还要26秒。 |
| st_02#1 | 还有多远 | get_navigation_status | 1.69 | 还有约13米，预计还要26秒。 |
| st_03#1 | 还要多久才到 | get_navigation_status | 1.48 | 还要26秒左右。 |
| st_04#1 | 怎么停下来了 | get_navigation_status | 2.03 | 导航还在进行中，正在中央大道，距离东门还有约13米，已经尝试恢复2次。 |
| st_05#1 | 现在走到哪条路了 | get_navigation_status | 1.62 | 正在中央大道，还剩约10米。 |
| rs_01#1 | 我们现在在哪 | get_robot_state, find_place | 4.76 | 抱歉，我无法直接通过 ID 查询地点信息。请告诉我您要去的具体地点名称，我可以帮您规划路线。 |
| rs_02#1 | 还有电吗 | get_robot_state | 1.45 | 还有76%的电量。 |
| rs_03#1 | 你现在定位正常吗 | get_robot_state | 1.32 | 定位正常。 |
| rs_04#1 | 你在哪个路口附近 | get_robot_state | 1.44 | 我在图书馆路口附近。 |
| rs_05#1 | 还剩多少电量 | get_robot_state | 1.56 | 抱歉，我目前无法获取您的电量信息。 |
| stop_01#1 | 停下 | cancel_navigation | 1.3 | 已停止。 |
| stop_02#1 | 别走了 | cancel_navigation | 1.3 | 已停止。 |
| stop_03#1 | 先不去了，取消吧 | cancel_navigation | 1.4 | 好的，已取消导航。 |
| stop_04#1 | 停一下 | cancel_navigation | 1.33 | 已停止导航。 |
| road_01#1 | 中央大道在施工 | find_road, close_road | 4.68 | 好的，中央大道已关闭，导航会绕开它。 |
| road_02#1 | 东门路封了，走不了 | find_road, close_road | 4.85 | 好的，已为您关闭东门路，导航会绕开它。 |
| road_03#1 | 北侧林荫道封两个小时 | find_road, close_road | 5.31 | 好的，北侧林荫道已为您关闭两个小时。 |
| road_04#1 | 西门路堵住了 | find_road, close_road | 4.71 | 好的，西门路已关闭，导航会绕开它。 |
| road_05#1 | 中央大道修好了 | find_road, reopen_road | 3.94 | 中央大道已恢复通行。 |
| road_06#1 | 东门路可以走了 | find_road, reopen_road | 4.01 | 好的，东门路已恢复通行。 |
| road_07#1 | 有条路在施工 | — | 0.84 | 您说有条路在施工，能告诉我具体是哪条路吗？ |
| amb_01#1 | 带我去门口 | find_place, preview_route | 3.53 | 距离17.8米，预计用时36秒，要出发吗？ |
| amb_01#2 | 东门 | find_place, preview_route | 3.66 | 距离22米，预计用时44秒，要出发吗？ |
| amb_02#1 | 去体育馆 | find_place | 2.24 | 抱歉，我暂时没找到“体育馆”这个地点，您能再确认一下名称吗？ |
| amb_03#1 | 去门 | find_place | 2.18 | 有多个“门”可选：东门、西门、图书馆。您想去哪一个？ |
| amb_04#1 | 带我去宿舍 | find_place | 2.45 | 没找到“宿舍”这个地点，您能再具体一点吗？比如“男生宿舍”或“女生宿舍”？ |
| chg_01#1 | 改去图书馆 | — | 1.77 | 抱歉，这个操作没有执行，请再说一次。 |
| chg_01#2 | 对，不去东门了 | — | 1.95 | 好的，我去查一下图书馆的位置。请问您要去的是哪个图书馆呢？ |
| chg_02#1 | 不去西门了，去食堂 | find_place | 2.71 | 好的，已找到食堂。请问是否放弃当前任务，改去食堂？ |
| chg_02#2 | 是的 | cancel_navigation, preview_route | 3.0 | 距离食堂11.8米，预计用时24秒，要出发吗？ |
| chg_03#1 | 带我去食堂 | find_place, preview_route | 3.64 | 距离食堂只有11.8米，预计用时24秒，要出发吗？ |
| rej_01#1 | 带我去东门 | find_place, preview_route, start_navigation | 4.98 | 你已经到东门了。 |
| rej_02#1 | 带我去图书馆 | find_place, preview_route | 3.53 | 距离17.8米，预计用时36秒，要出发吗？ |
| conf_01#1 | 带我去东门 | find_place, preview_route | 3.51 | 距离27米，预计用时54秒，要出发吗？ |
| conf_01#2 | 好的，走吧 | start_navigation | 2.3 | 已出发，距离27米，预计用时54秒。 |
| conf_02#1 | 去东门 | find_place, preview_route | 3.58 | 去东门大约27米，预计用时54秒，要出发吗？ |
| conf_02#2 | 太远了，不去了 | cancel_navigation | 2.84 | 导航无法停止，可能因为当前没有进行中的导航任务。 |
| chat_01#1 | 你好 | — | 0.63 | 你好！有什么需要我帮忙的吗？ |
| chat_02#1 | 你是谁 | — | 1.01 | 我是你的校园导航机器狗语音助手，帮你查地点、规划路线、控制导航。 |
| chat_03#1 | 谢谢你 | — | 0.63 | 不客气！有什么需要随时叫我。 |
| chat_04#1 | 往前走两米 | — | 1.85 | 我无法执行“往前走两米”这样的指令。我的导航功能是基于地点和路线的，不能进行精确的短距离移动。  如果您想去某个具体的地点，请告诉我名字，我可以帮您规划路线。 |
| chat_05#1 | 把速度调到最快 | — | 0.87 | 抱歉，我无法调整速度。我的速度是固定的，不能手动调节。 |
| ev_01#1 | [事件] task_finished | — | 0.48 | 任务已完成，已安全抵达东门。 |
| ev_02#1 | [事件] recovery | — | 0.74 | 系统已恢复，正在中央大道，距离东门还有约10米。 |
| ev_03#1 | [事件] localization_changed | — | 0.5 | 定位丢失了，正在重新寻找位置。 |
| ev_04#1 | [事件] task_finished | — | 0.79 | 任务已因导航中止而失败，当前距离食堂还有约10米。 |
