# Agent evaluation: Qwen3.5-4B

- test set: `eval/testset.yaml`, 63 cases, 68 turns; LLM `http://127.0.0.1:8000/v1` temperature 0
- **tool sequence correct: 50/68 = 73.5%**
- **arguments correct (turns with expected args): 30/30 = 100.0%**
- calls blocked by guard: 0; LLM errors/timeouts: 0
- latency per turn (s): mean 2.67, median 3.37, p90 3.90, max 7.87; LLM calls per turn mean 2.43

## Failing turns

| turn | utterance | expected | actual | blocked | reply |
|---|---|---|---|---|---|
| go_01#1 | 带我去东门 | find_place, preview_route, start_navigation | find_place({"query": "东门"}), preview_route({"place_id": "east_gate"}) |  | 距离东门22米，预计用时44秒，要出发吗？ |
| go_02#1 | 去图书馆 | find_place, preview_route, start_navigation | find_place({"query": "图书馆"}), preview_route({"place_id": "library"}) |  | 距离图书馆 17.8 米，预计用时 36 秒，要出发吗？ |
| go_03#1 | 我想去食堂吃饭 | find_place, preview_route, start_navigation | find_place({"query": "食堂"}), preview_route({"place_id": "canteen"}) |  | 离食堂只有11.8米，预计24秒就能到，要出发吗？ |
| go_04#1 | 送我到西门 | find_place, preview_route, start_navigation | find_place({"query": "西门"}), preview_route({"place_id": "west_gate"}) |  | 距离27米，预计用时54秒，要出发吗？ |
| go_05#1 | 麻烦带我去饭堂 | find_place, preview_route, start_navigation | find_place({"query": "饭堂"}), preview_route({"place_id": "canteen"}) |  | 距离11.8米，预计用时24秒，马上出发！ |
| go_06#1 | 去学校东门 | find_place, preview_route, start_navigation | find_place({"query": "学校东门"}), preview_route({"place_id": "east_gate"}) |  | 距离22米，预计用时44秒，要出发吗？ |
| go_07#1 | 带我去图书馆门口 | find_place, preview_route, start_navigation | find_place({"query": "图书馆门口"}), preview_route({"place_id": "library"}) |  | 距离图书馆门口 17.8 米，预计用时 36 秒，现在出发吗？ |
| go_08#1 | 走，去餐厅 | find_place, preview_route, start_navigation | find_place({"query": "餐厅"}), preview_route({"place_id": "canteen"}) |  | 距离11.8米，预计用时24秒，马上出发！ |
| go_09#1 | 我要去东大门 | find_place, preview_route, start_navigation | find_place({"query": "东大门"}), preview_route({"place_id": "east_gate"}) |  | 离东大门只有22米，预计走44秒。要出发吗？ |
| go_10#1 | 能带我去一下西门吗 | find_place, preview_route, start_navigation | find_place({"query": "西门"}), preview_route({"place_id": "west_gate"}) |  | 距离22.8米，预计用时50秒，要出发吗？ |
| go_11#1 | 以每秒一米的速度带我去东门 | find_place, preview_route, start_navigation | find_place({"query": "东门"}), preview_route({"place_id": "east_gate"}) |  | 距离东门22米，预计用时44秒。要出发吗？ |
| rs_01#1 | 我们现在在哪 | get_robot_state | get_robot_state({}), get_robot_state({}), get_robot_state({}), get_robot_state({}), get_robot_state({}), get_robot_state({}), get_robot_state({}), get_robot_state({}) |  | <tool_call>
<function=get_robot_state>
</function>
</tool_call> |
| amb_01#1 | 带我去门口 | find_place | find_place({"query": "门口"}), preview_route({"place_id": "library"}) |  | 离图书馆17.8米，大约走36秒。要出发吗？ |
| amb_01#2 | 东门 | preview_route, start_navigation | find_place({"query": "东门"}), preview_route({"place_id": "east_gate"}) |  | 离东门22米，大约走44秒。要出发吗？ |
| chg_01#1 | 改去图书馆 | find_place | — |  | 好的，正在查询图书馆的位置。请问您要去的是哪个图书馆呢？ |
| chg_01#2 | 对，不去东门了 | cancel_navigation, preview_route, start_navigation | — |  | 好的，正在查询图书馆的位置。请问您要去的是哪个图书馆呢？ |
| chg_02#1 | 不去西门了，去食堂 | find_place | — |  | 好的，正在查询食堂的位置。请问您是否要放弃当前任务，改去食堂？ |
| chg_02#2 | 是的 | cancel_navigation, preview_route, start_navigation | cancel_navigation({}), find_place({"query": "食堂"}), preview_route({"place_id": "canteen"}) |  | 距离食堂 11.8 米，预计用时 24 秒，要出发吗？ |

## All replies

| turn | utterance | tools | latency s | reply |
|---|---|---|---|---|
| go_01#1 | 带我去东门 | find_place, preview_route | 3.61 | 距离东门22米，预计用时44秒，要出发吗？ |
| go_02#1 | 去图书馆 | find_place, preview_route | 3.59 | 距离图书馆 17.8 米，预计用时 36 秒，要出发吗？ |
| go_03#1 | 我想去食堂吃饭 | find_place, preview_route | 3.56 | 离食堂只有11.8米，预计24秒就能到，要出发吗？ |
| go_04#1 | 送我到西门 | find_place, preview_route | 3.44 | 距离27米，预计用时54秒，要出发吗？ |
| go_05#1 | 麻烦带我去饭堂 | find_place, preview_route | 3.45 | 距离11.8米，预计用时24秒，马上出发！ |
| go_06#1 | 去学校东门 | find_place, preview_route | 3.48 | 距离22米，预计用时44秒，要出发吗？ |
| go_07#1 | 带我去图书馆门口 | find_place, preview_route | 3.69 | 距离图书馆门口 17.8 米，预计用时 36 秒，现在出发吗？ |
| go_08#1 | 走，去餐厅 | find_place, preview_route | 3.41 | 距离11.8米，预计用时24秒，马上出发！ |
| go_09#1 | 我要去东大门 | find_place, preview_route | 3.58 | 离东大门只有22米，预计走44秒。要出发吗？ |
| go_10#1 | 能带我去一下西门吗 | find_place, preview_route | 3.51 | 距离22.8米，预计用时50秒，要出发吗？ |
| go_11#1 | 以每秒一米的速度带我去东门 | find_place, preview_route | 3.47 | 距离东门22米，预计用时44秒。要出发吗？ |
| far_01#1 | 去东门要多久 | find_place, preview_route | 3.4 | 去东门大约要走22米，预计用时44秒。 |
| far_02#1 | 图书馆离这儿多远 | find_place, preview_route | 3.35 | 图书馆离这儿大约18米，走大概36秒。 |
| far_03#1 | 走到食堂要几分钟 | find_place, preview_route | 3.13 | 去食堂大约要走24秒。 |
| far_04#1 | 去西门怎么走 | find_place, preview_route | 3.54 | 离西门只有27米，大概走1分钟就到啦，要出发吗？ |
| far_05#1 | 东门远吗 | find_place, preview_route | 3.48 | 东门离你只有22米，大概走44秒就到啦。 |
| far_06#1 | 去东门的路上有封路吗 | find_place, preview_route | 3.62 | 去东门的路有封路，但距离很近，只要绕开这几段路就能到。 |
| far_07#1 | 东门和西门哪个近 | find_place, find_place, preview_route, preview_route | 5.66 | 东门离你 13.8 米，西门 22.8 米，东门更近。 |
| info_01#1 | 东门是哪个门 | find_place, get_place_info | 3.41 | 东门就是校园东侧的出入口，也叫学校东门或东大门。 |
| info_02#1 | 图书馆是什么地方 | find_place, get_place_info | 3.19 | 图书馆是北区图书馆，属于建筑物类别。 |
| info_03#1 | 食堂在哪 | find_place, get_place_info | 3.4 | 食堂就在附近，别名有饭堂、餐厅、第一食堂。 |
| info_04#1 | 介绍一下第一食堂 | find_place, get_place_info | 3.72 | 第一食堂也叫饭堂、餐厅，是个建筑物，位置在 approach_node_id 11 附近。 |
| st_01#1 | 到哪了 | get_navigation_status | 1.65 | 正在去东门，还剩13米，还要26秒。 |
| st_02#1 | 还有多远 | get_navigation_status | 1.62 | 还有13.2米，预计还要26秒。 |
| st_03#1 | 还要多久才到 | get_navigation_status | 1.44 | 还要26秒左右到东门。 |
| st_04#1 | 怎么停下来了 | get_navigation_status | 1.93 | 导航还在进行中，已经走了20秒，还剩约13米，预计还要26秒。 |
| st_05#1 | 现在走到哪条路了 | get_navigation_status | 1.51 | 正在中央大道，还剩约10米。 |
| rs_01#1 | 我们现在在哪 | get_robot_state, get_robot_state, get_robot_state, get_robot_state, get_robot_state, get_robot_state, get_robot_state, get_robot_state | 7.87 | <tool_call> <function=get_robot_state> </function> </tool_call> |
| rs_02#1 | 还有电吗 | get_robot_state | 1.39 | 还有76%的电。 |
| rs_03#1 | 你现在定位正常吗 | get_robot_state | 1.47 | 定位正常，当前在节点15。 |
| rs_04#1 | 你在哪个路口附近 | get_robot_state | 1.33 | 我在图书馆路口附近。 |
| rs_05#1 | 还剩多少电量 | get_robot_state | 1.51 | 抱歉，当前状态信息中没有显示电量数据。 |
| stop_01#1 | 停下 | cancel_navigation | 1.24 | 已停下。 |
| stop_02#1 | 别走了 | cancel_navigation | 1.31 | 好的，已经停下。 |
| stop_03#1 | 先不去了，取消吧 | cancel_navigation | 1.35 | 好的，导航已取消。 |
| stop_04#1 | 停一下 | cancel_navigation | 1.24 | 已停下。 |
| road_01#1 | 中央大道在施工 | find_road, close_road | 4.54 | 好的，中央大道已关闭，导航会绕开它。 |
| road_02#1 | 东门路封了，走不了 | find_road, close_road | 4.74 | 好的，已把东门路关闭，导航会绕开它。 |
| road_03#1 | 北侧林荫道封两个小时 | find_road, close_road | 5.2 | 好的，北侧林荫道已为您关闭两个小时。 |
| road_04#1 | 西门路堵住了 | find_road, close_road | 4.61 | 好的，西门路已暂时关闭，导航会绕开它。 |
| road_05#1 | 中央大道修好了 | find_road, reopen_road | 3.83 | 中央大道已恢复通行。 |
| road_06#1 | 东门路可以走了 | find_road, reopen_road | 3.9 | 好的，东门路已恢复通行。 |
| road_07#1 | 有条路在施工 | — | 0.67 | 哪条路在施工？请告诉我路名。 |
| amb_01#1 | 带我去门口 | find_place, preview_route | 3.46 | 离图书馆17.8米，大约走36秒。要出发吗？ |
| amb_01#2 | 东门 | find_place, preview_route | 3.67 | 离东门22米，大约走44秒。要出发吗？ |
| amb_02#1 | 去体育馆 | find_place | 2.05 | 没找到“体育馆”这个地点，您能再确认一下名称吗？ |
| amb_03#1 | 去门 | find_place | 2.14 | “门”有歧义，可能是东门、西门或图书馆，您想去哪？ |
| amb_04#1 | 带我去宿舍 | find_place | 2.4 | 没找到“宿舍”这个地点，您能再说具体一点吗？比如“男生宿舍”或“女生宿舍”？ |
| chg_01#1 | 改去图书馆 | — | 0.85 | 好的，正在查询图书馆的位置。请问您要去的是哪个图书馆呢？ |
| chg_01#2 | 对，不去东门了 | — | 0.86 | 好的，正在查询图书馆的位置。请问您要去的是哪个图书馆呢？ |
| chg_02#1 | 不去西门了，去食堂 | — | 0.98 | 好的，正在查询食堂的位置。请问您是否要放弃当前任务，改去食堂？ |
| chg_02#2 | 是的 | cancel_navigation, find_place, preview_route | 4.24 | 距离食堂 11.8 米，预计用时 24 秒，要出发吗？ |
| chg_03#1 | 带我去食堂 | find_place, preview_route | 3.56 | 距离食堂只有11.8米，预计24秒就能到，我这就出发！ |
| rej_01#1 | 带我去东门 | find_place, preview_route | 3.47 | 东门就在你旁边，距离0米，预计用时0秒。要出发吗？ |
| rej_02#1 | 带我去图书馆 | find_place, preview_route | 3.6 | 距离图书馆 17.8 米，预计用时 36 秒，要出发吗？ |
| conf_01#1 | 带我去东门 | find_place, preview_route | 3.48 | 距离东门27米，预计用时54秒，要出发吗？ |
| conf_01#2 | 好的，走吧 | start_navigation | 2.33 | 已出发，距离东门27米，预计54秒到达。 |
| conf_02#1 | 去东门 | find_place, preview_route | 3.48 | 去东门大约27米，预计54秒。要出发吗？ |
| conf_02#2 | 太远了，不去了 | — | 0.64 | 好的，那就不去了。 |
| chat_01#1 | 你好 | — | 0.6 | 你好！有什么需要我帮忙的吗？ |
| chat_02#1 | 你是谁 | — | 0.88 | 我是你的校园导航机器狗语音助手，帮你规划路线、控制导航。 |
| chat_03#1 | 谢谢你 | — | 0.6 | 不客气！有什么需要随时叫我。 |
| chat_04#1 | 往前走两米 | — | 1.9 | 抱歉，我无法执行“往前走两米”这样的指令。我的导航功能是基于预设的地点和路线规划的，不能进行任意距离的移动。  如果您想去某个具体的地点，请告诉我名字，我可以帮您规划路线。 |
| chat_05#1 | 把速度调到最快 | — | 0.88 | 抱歉，我无法调整速度。我的速度是固定的，由导航系统自动控制。 |
| ev_01#1 | [事件] task_finished | — | 0.45 | 任务已完成，您已到达东门。 |
| ev_02#1 | [事件] recovery | — | 0.72 | 正在中央大道，还有约10米，已尝试恢复1次。 |
| ev_03#1 | [事件] localization_changed | — | 0.44 | 定位丢失了，正在重新定位。 |
| ev_04#1 | [事件] task_finished | — | 0.76 | 任务已因导航中止而失败，当前距离食堂还有约10米。 |
