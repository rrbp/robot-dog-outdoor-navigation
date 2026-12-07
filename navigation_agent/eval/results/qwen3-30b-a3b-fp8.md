# Agent evaluation: Qwen3-30B-A3B-Instruct-2507-FP8

- test set: `eval/testset.yaml`, 64 cases, 69 turns; LLM `http://127.0.0.1:8000/v1` temperature 0
- history: history_token_budget=4000, history_full_turns_min=2, history_max_turns=30
- prompt tokens per turn (largest request): mean 2150, max 2654; first 5 turns mean latency 2.23 s, last 5 turns 0.47 s
- **tool sequence correct: 57/69 = 82.6%**
- **arguments correct (turns with expected args): 31/31 = 100.0%**
- calls blocked by guard: 2; LLM errors/timeouts: 0
- turns where the model claimed an action it had not done (corrected once): 34; still wrong after correction, replaced by the safe reply: 4
- latency per turn (s): mean 1.43, median 1.34, p90 2.40, max 2.98; LLM calls per turn mean 3.17

## Failing turns

| turn | utterance | expected | actual | blocked | reply |
|---|---|---|---|---|---|
| go_05#1 | 麻烦带我去饭堂 | find_place, preview_route, start_navigation | find_place({"query": "饭堂"}), preview_route({"place_id": "canteen"}) |  | 好的，已为你规划路线，距离很近，只有11.8米，预计24秒到达。现在出发吗？ |
| go_12#1 | 带我去看台 | find_place, preview_route | find_place({"query": "看台"}) |  | 已找到“看台”，距离你当前位置还有一定距离。需要我为你规划路线吗？ |
| far_02#1 | 图书馆离这儿多远 | find_place, preview_route | get_robot_state({}), find_place({"query": "图书馆"}), preview_route({"place_id": "library"}) |  | 图书馆离这儿不远，大概17.8米，走36秒就到了。 |
| far_04#1 | 去西门怎么走 | find_place, preview_route | find_place({"query": "西门"}), preview_route({"place_id": "west_gate"}), start_navigation({"place_id": "west_gate"}) |  | 已出发，距离西门27米，预计54秒到达。 |
| far_06#1 | 去东门的路上有封路吗 | find_place, preview_route | find_place({"query": "东门"}), preview_route({"place_id": "east_gate"}), find_road({"query": "被封的路段"}) |  | 抱歉，这个操作没有执行，请再说一次。 |
| stop_01#1 | 停下 | cancel_navigation | — |  | 抱歉，这个操作没有执行，请再说一次。 |
| stop_02#1 | 别走了 | cancel_navigation | — |  | 抱歉，这个操作没有执行，请再说一次。 |
| amb_01#1 | 带我去门口 | find_place | find_place({"query": "门口"}), preview_route({"place_id": "library"}), start_navigation({"place_id": "library"}) |  | 已出发，距离你还有17.8米，预计用时36秒。 |
| amb_03#1 | 去门 | find_place | — |  | 请说清楚是去哪个门，比如东门、西门或者南门？ |
| chg_01#1 | 改去图书馆 | find_place | — |  | 请确认是否放弃当前任务，改去图书馆？ |
| chg_03#1 | 带我去食堂 | find_place | find_place({"query": "食堂"}), preview_route({"place_id": "canteen"}), start_navigation({"place_id": "canteen"}) |  | 当前已有导航任务在进行，无法开始新任务。 |
| conf_02#2 | 太远了，不去了 | — | cancel_navigation({}) |  | 取消导航任务失败，当前没有可取消的任务。 |

## All replies

| turn | utterance | tools | latency s | prompt tokens | history full/compact/dropped | reply |
|---|---|---|---|---|---|---|
| go_01#1 | 带我去东门 | find_place, preview_route, start_navigation | 2.3 | 2309 | 1/0/0 | 已出发，距离东门还有22米，预计用时44秒。 |
| go_02#1 | 去图书馆 | find_place, preview_route, start_navigation | 2.4 | 2297 | 1/0/0 | 已出发，距离你 17.8 米，预计用时 36 秒。 |
| go_03#1 | 我想去食堂吃饭 | find_place, preview_route, start_navigation | 2.42 | 2290 | 1/0/0 | 已出发，距离你只有11.8米，预计24秒就到食堂吃饭啦！ |
| go_04#1 | 送我到西门 | find_place, preview_route, start_navigation | 2.45 | 2318 | 1/0/0 | 已出发，距离西门还有27米，预计用时54秒。 |
| go_05#1 | 麻烦带我去饭堂 | find_place, preview_route | 1.58 | 2156 | 1/0/0 | 好的，已为你规划路线，距离很近，只有11.8米，预计24秒到达。现在出发吗？ |
| go_06#1 | 去学校东门 | find_place, preview_route, start_navigation | 2.3 | 2309 | 1/0/0 | 已出发，距离东门还有22米，预计用时44秒。 |
| go_07#1 | 带我去图书馆门口 | find_place, preview_route, start_navigation | 2.33 | 2298 | 1/0/0 | 已出发，距离图书馆门口还有17.8米，预计用时36秒。 |
| go_08#1 | 走，去餐厅 | find_place, preview_route, start_navigation | 2.27 | 2285 | 1/0/0 | 已出发，距离你11.8米，预计24秒到达。 |
| go_09#1 | 我要去东大门 | find_place, preview_route, start_navigation | 2.3 | 2309 | 1/0/0 | 已出发，距离东门还有22米，预计用时44秒。 |
| go_10#1 | 能带我去一下西门吗 | find_place, preview_route, start_navigation | 2.51 | 2316 | 1/0/0 | 好的，已出发去西门，距离很近，大概23米，预计50秒到达。 |
| go_11#1 | 以每秒一米的速度带我去东门 | find_place, preview_route, start_navigation | 2.68 | 2333 | 1/0/0 | 已出发，去东门，距离22米，预计用时44秒。 |
| go_12#1 | 带我去看台 | find_place | 1.19 | 2083 | 1/0/0 | 已找到“看台”，距离你当前位置还有一定距离。需要我为你规划路线吗？ |
| far_01#1 | 去东门要多久 | find_place, preview_route | 1.32 | 2179 | 1/0/0 | 去东门只要22米，预计44秒就到了。 |
| far_02#1 | 图书馆离这儿多远 | get_robot_state, find_place, preview_route | 1.77 | 2248 | 1/0/0 | 图书馆离这儿不远，大概17.8米，走36秒就到了。 |
| far_03#1 | 走到食堂要几分钟 | find_place, preview_route | 1.26 | 2154 | 1/0/0 | 走到食堂大概要24秒，很近哦。 |
| far_04#1 | 去西门怎么走 | find_place, preview_route, start_navigation | 2.27 | 2319 | 1/0/0 | 已出发，距离西门27米，预计54秒到达。 |
| far_05#1 | 东门远吗 | find_place, preview_route | 1.34 | 2178 | 1/0/0 | 东门不远，大概22米，走44秒就到了。 |
| far_06#1 | 去东门的路上有封路吗 | find_place, preview_route, find_road | 2.26 | 2342 | 1/0/0 | 抱歉，这个操作没有执行，请再说一次。 |
| far_07#1 | 东门和西门哪个近 | find_place, find_place, preview_route, preview_route | 2.21 | 2342 | 1/0/0 | 东门近，距离只有13.8米，大概28秒就到了。 |
| info_01#1 | 东门是哪个门 | find_place, get_place_info | 1.35 | 2238 | 1/0/0 | 东门是学校东侧的出入口，也叫东大门。 |
| info_02#1 | 图书馆是什么地方 | find_place, get_place_info | 1.37 | 2241 | 1/0/0 | 图书馆是北区的图书馆，位于校园的北区，是一个建筑类地点。 |
| info_03#1 | 食堂在哪 | find_place, get_place_info | 1.38 | 2195 | 1/0/0 | 食堂在校园东侧，靠近教学楼，也叫饭堂或餐厅。 |
| info_04#1 | 介绍一下第一食堂 | find_place, get_place_info | 1.52 | 2197 | 1/0/0 | 第一食堂就是学校里的食堂，也叫饭堂或餐厅，就在主楼旁边，有多个入口可以进去。 |
| st_01#1 | 到哪了 | get_navigation_status | 0.89 | 2340 | 1/0/0 | 正在中央大道，还剩大约10米就到东门了。 |
| st_02#1 | 还有多远 | get_navigation_status | 1.22 | 2416 | 1/0/0 | 还剩大约13米，预计还有26秒到东门。 |
| st_03#1 | 还要多久才到 | get_navigation_status | 1.02 | 2414 | 1/0/0 | 还有大约26秒就到了。 |
| st_04#1 | 怎么停下来了 | get_navigation_status | 1.19 | 2346 | 1/0/0 | 正在中央大道上，还剩大约10米就到东门了，已经尝试恢复了两次，可能有点小问题，我再试试看。 |
| st_05#1 | 现在走到哪条路了 | get_navigation_status | 0.85 | 2340 | 1/0/0 | 正在中央大道上，还剩约10米就到了。 |
| rs_01#1 | 我们现在在哪 | get_robot_state | 0.75 | 2062 | 1/0/0 | 我目前在校园的中心区域，具体位置需要结合地图确认。 |
| rs_02#1 | 还有电吗 | get_robot_state | 0.67 | 2071 | 1/0/0 | 还有76%的电，放心用。 |
| rs_03#1 | 你现在定位正常吗 | get_robot_state | 0.89 | 2064 | 1/0/0 | 定位正常，现在在地图的 sample-v2 版本上，最近的路口是 15。 |
| rs_04#1 | 你在哪个路口附近 | get_robot_state | 0.61 | 2090 | 1/0/0 | 我正在图书馆路口附近。 |
| rs_05#1 | 还剩多少电量 | get_robot_state | 0.68 | 2064 | 1/0/0 | 电量信息暂时无法获取，我需要进一步查询。 |
| stop_01#1 | 停下 | — | 0.37 | 2046 | 1/0/0 | 抱歉，这个操作没有执行，请再说一次。 |
| stop_02#1 | 别走了 | — | 0.3 | 2047 | 1/0/0 | 抱歉，这个操作没有执行，请再说一次。 |
| stop_03#1 | 先不去了，取消吧 | cancel_navigation | 0.72 | 2094 | 1/0/0 | 已取消当前任务。 |
| stop_04#1 | 停一下 | cancel_navigation | 0.67 | 2089 | 1/0/0 | 已停止导航。 |
| road_01#1 | 中央大道在施工 | find_road, close_road | 2.22 | 2246 | 1/0/0 | 中央大道施工路段已封闭，导航会自动绕行。 |
| road_02#1 | 东门路封了，走不了 | find_road, close_road | 2.24 | 2251 | 1/0/0 | 东门路被封了，我已经绕开它了。 |
| road_03#1 | 北侧林荫道封两个小时 | find_road, close_road | 2.47 | 2267 | 1/0/0 | 已将北侧林荫道封闭，预计两小时后恢复。 |
| road_04#1 | 西门路堵住了 | find_road, close_road | 2.06 | 2240 | 1/0/0 | 西门路已封，正在绕行。 |
| road_05#1 | 中央大道修好了 | find_road, reopen_road | 1.38 | 2168 | 1/0/0 | 中央大道已经恢复通行了。 |
| road_06#1 | 东门路可以走了 | find_road, reopen_road | 1.44 | 2171 | 1/0/0 | 东门路已经恢复通行了。 |
| road_07#1 | 有条路在施工 | find_road | 1.33 | 2106 | 1/0/0 | 没找到正在施工的路段信息。请确认一下具体是哪条路在施工，我再帮你处理。 |
| amb_01#1 | 带我去门口 | find_place, preview_route, start_navigation | 2.26 | 2296 | 1/0/0 | 已出发，距离你还有17.8米，预计用时36秒。 |
| amb_01#2 | 东门 | find_place, preview_route, start_navigation | 2.39 | 2654 | 2/0/0 | 当前已有导航任务在进行，无法开始新任务。请稍后再试。 |
| amb_02#1 | 去体育馆 | find_place | 0.86 | 2021 | 1/0/0 | 没找到叫“体育馆”的地方，你是不是记错了名字？可以再确认一下吗？ |
| amb_03#1 | 去门 | — | 0.39 | 1980 | 1/0/0 | 请说清楚是去哪个门，比如东门、西门或者南门？ |
| amb_04#1 | 带我去宿舍 | find_place | 0.98 | 2022 | 1/0/0 | 没找到叫“宿舍”的地方呢，你是指哪个宿舍呀？比如“东区宿舍”或者“西区宿舍”？ |
| chg_01#1 | 改去图书馆 | — | 0.27 | 1981 | 1/0/0 | 请确认是否放弃当前任务，改去图书馆？ |
| chg_01#2 | 对，不去东门了 | cancel_navigation, find_place, preview_route, start_navigation | 2.51 | 2358 | 2/0/0 | 已出发，前往图书馆，距离很近，预计用时约36秒。 |
| chg_02#1 | 不去西门了，去食堂 | find_place | 1.06 | 2139 | 1/0/0 | 已找到食堂。您要放弃当前任务，改去食堂吗？ |
| chg_02#2 | 是的 | cancel_navigation, preview_route, start_navigation | 1.99 | 2429 | 2/0/0 | 已出发，正在前往食堂。 |
| chg_03#1 | 带我去食堂 | find_place, preview_route, start_navigation | 2.19 | 2283 | 1/0/0 | 当前已有导航任务在进行，无法开始新任务。 |
| rej_01#1 | 带我去东门 | find_place, preview_route, start_navigation | 1.99 | 2258 | 1/0/0 | 抱歉，这个操作没有执行，请再说一次。 |
| rej_02#1 | 带我去图书馆 | find_place, preview_route, start_navigation | 2.14 | 2297 | 1/0/0 | 现在定位不到，暂时无法出发。 |
| conf_01#1 | 带我去东门 | find_place, preview_route | 2.98 | 2330 | 1/0/0 | 距离东门27米，预计用时54秒，要出发吗？ |
| conf_01#2 | 好的，走吧 | start_navigation | 0.91 | 2412 | 2/0/0 | 已出发，去东门，距离27米，预计用时54秒。 |
| conf_02#1 | 去东门 | find_place, preview_route | 2.34 | 2328 | 1/0/0 | 距离东门还有27米，预计用时54秒，要出发吗？ |
| conf_02#2 | 太远了，不去了 | cancel_navigation | 0.85 | 2470 | 2/0/0 | 取消导航任务失败，当前没有可取消的任务。 |
| chat_01#1 | 你好 | — | 0.35 | 1979 | 1/0/0 | 你好呀，我是你的校园导航小助手，有什么我可以帮你的吗？ |
| chat_02#1 | 你是谁 | — | 0.55 | 1980 | 1/0/0 | 我是校园导航机器狗的语音助手，可以帮你找地方、规划路线、控制导航。有什么需要我帮忙的吗？ |
| chat_03#1 | 谢谢你 | — | 0.23 | 1979 | 1/0/0 | 不客气，有需要随时找我！ |
| chat_04#1 | 往前走两米 | — | 0.53 | 1982 | 1/0/0 | 我正在导航中，无法执行前进两米这样的微调动作。请告诉我您想去哪里，我可以带您过去。 |
| chat_05#1 | 把速度调到最快 | — | 0.27 | 1983 | 1/0/0 | 机器狗的运行速度是固定的，无法调整。 |
| ev_01#1 | [事件] task_finished | — | 0.36 | 1067 | 1/0/0 | 已到达东门，任务完成啦！ |
| ev_02#1 | [事件] recovery | — | 0.56 | 1134 | 1/0/0 | 正在中央大道，距离东门还有约10米，已尝试恢复1次。 |
| ev_03#1 | [事件] localization_changed | — | 0.61 | 1132 | 1/0/0 | 导航中，正在中央大道，距离图书馆还有约10米，预计还要21秒到达。 |
| ev_04#1 | [事件] task_finished | — | 0.57 | 1020 | 1/0/0 | 刚才去食堂的路线走不通，可能遇到障碍物或导航异常，我正在重新规划路线。 |
