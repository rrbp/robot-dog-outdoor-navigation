"""The 11 agent tools (manual 4.3) as OpenAI-compatible function schemas.

No tool takes coordinates, speeds or topic names (manual 2.2 decision 2): targets are place_id only.
Adding or removing a tool needs the user's approval (decision 6).
"""


def _fn(name, description, properties=None, required=()):
    return {"type": "function", "function": {
        "name": name, "description": description,
        "parameters": {"type": "object", "properties": properties or {}, "required": list(required)}}}


TOOLS = [
    _fn("pause_navigation", "用户要求遥控接管、暂停导航时调用：解除自动控制，保留目标，仍能交互。"),
    _fn("resume_navigation", "仅用户本轮明确说继续导航或恢复导航时调用：恢复暂停目标，并从当前真实位置重新规划。不会在普通查询时自动恢复。"),
    _fn("list_places",
        "列出当前地图全部真实地点名称及停靠目标配置状态，无需参数。每次用户询问或表示不知道当前地图有哪些目标、"
        "不知道去哪或无法指定目的地时，本轮都必须重新调用；即使历史已有名单也不能直接复用。"
        "名称及配置状态按本轮返回逐项说明；全部已配置时不能说部分已配置。"
        "navigation_ready 只表示已配置到达位置和朝向，不代表路线可达；列名单不执行导航。"),
    _fn("find_place",
        "按名称查找具体地点。用户提到具体地点时先调用它，用它返回的 place_id 去调用其他工具。"
        "candidates 为空表示没找到；ambiguous 为 true 表示有多个相近的地点，要列出候选让用户选。",
        {"query": {"type": "string", "description": "用户说的地点名称，例如“东门”"}}, ["query"]),
    _fn("get_place_info",
        "查询某个地点本身的信息（名称、别名、类别、说明）。用户问某地点是什么、在哪时用。",
        {"place_id": {"type": "string", "description": "find_place 返回的 place_id"}}, ["place_id"]),
    _fn("find_road",
        "按名称查找路段。UNSUPPORTED_IN_GRID_MODE 表示当前栅格模式不支持道路管理，应直接说明功能暂不可用。用户说某条路不能走或恢复可走时先调用它。multiple_segments 为 true 时要追问是哪一段。",
        {"query": {"type": "string", "description": "用户说的路名，例如“中央大道”"}}, ["query"]),
    _fn("get_robot_state",
        "查询机器狗当前状态：位置、所在地点、最近的路口、定位状态、电量（有才返回）、当前任务、地图版本。"
        "用户问“在哪”“还有电吗”时用。"),
    _fn("preview_route",
        "预览去某地点的路线：长度（米）、预计用时（秒）、生效中的封路。用户只问距离/时间/走法时用；"
        "每次 start_navigation 之前也必须先调用。PATH_FAILED_205 表示起点轮廓被占用，系统按本轮目的处理恢复；其他 error 不为空时不能出发。TARGET_NOT_READY 表示地点尚未指定到达位置和朝向。error 为 ROUTE_ONLY_VIA_FORBIDDEN_EDGES："
        "目的地只能经过台阶等机器狗不能走的路到达；ROUTE_NO_VALID_ROUTE：现在规划不出路线，原因未知。",
        {"place_id": {"type": "string", "description": "find_place 返回的 place_id"}}, ["place_id"]),
    _fn("start_navigation",
        "用户明确要去且目标唯一时，成功预览后必须在同一轮调用本工具，路线长短都不需要再确认。开始导航去某地点。仅当用户明确要去、目标已确定、已经成功 preview_route、无需再次询问是否出发、"
        "且没有进行中的任务时调用。accepted 为 false 时按 reject_reason 告诉用户原因"
        "（BASE_NOT_READY：机器狗底盘还没准备好或没被授权自动行走，需要现场人员处理）。",
        {"place_id": {"type": "string", "description": "find_place 返回的 place_id"}}, ["place_id"]),
    _fn("get_navigation_status",
        "查询导航进度和状态（剩余距离、预计时间、当前路段、恢复次数、失败原因等）。用户问进度、"
        "为什么停了时用；不要轮询。failure_reason 为 BASE_FAULT 表示机器狗底盘出现异常或被停止。",
        {"task_id": {"type": "string", "description": "任务 id；不填表示当前任务"}}),
    _fn("cancel_navigation",
        "停止当前导航。用户要求停下，或确认放弃当前任务改去别处时用。",
        {"task_id": {"type": "string", "description": "任务 id；不填表示当前任务"}}),
    _fn("close_road",
        "关闭路段，导航会绕开它。只有用户明确说某路段不能走、且已用 find_road 确定路段后才调用。",
        {"edge_ids": {"type": "array", "items": {"type": "integer"},
                      "description": "find_road 返回的某一段的 edge_ids（整段都要传）"},
         "reason": {"type": "string", "description": "用户的原话"},
         "ttl_min": {"type": "number", "description": "关闭多少分钟；用户没说就不填"}},
        ["edge_ids", "reason"]),
    _fn("reopen_road",
        "重新开放之前关闭的路段。用户说某路段恢复可走时，先 find_road，再调用它。",
        {"edge_ids": {"type": "array", "items": {"type": "integer"}, "description": "find_road 返回的 edge_ids"}},
        ["edge_ids"]),
    _fn("set_navigation_speed",
        "调整机器狗导航行走速度并自动切换低/中/高速挡位（范围 0.2～1.5 m/s）。"
        "当用户明确要求快一点、慢一点、加速、减速、设置具体速度数值或切换低速/中速/高速挡位时调用；"
        "导航进行中也可直接调用，不会暂停或取消当前导航。",
        {"action": {"type": "string", "enum": ["faster", "slower", "set"],
                    "description": "faster=加快一档，slower=减慢一档，set=设为指定速度或指定挡位"},
         "target_m_s": {"type": "number",
                        "description": "目标速度上限（米/秒，0.2～1.5），仅当用户给出具体数值时填写"},
         "gear": {"type": "string", "enum": ["low", "medium", "high"],
                  "description": "目标挡位（low=低速档，medium=中速档，high=高速档），仅当用户明确指定挡位时填写"}},
        ["action"]),
    _fn("auto_relocalize",
        "在已加载导航地图后执行 BTC 自动双锁重定位：复用正常导航的局部感知与 Nav2 控制器自主移动直到锁定当前位置，锁定后自动停车并激活全局导航栈。"
        "当用户说“找到自己位置”“找一下自己的位置”“定位”“帮我重定位”“自动重定位”“重新定位”“定位一下”时调用；"
        "说“停止重定位”时传 action=cancel。",
        {"action": {"type": "string", "enum": ["start", "cancel"],
                    "description": "start=开始自动重定位，cancel=停止当前重定位"},
         "force_reset": {"type": "boolean",
                         "description": "仅当用户明确要求清除已有定位并重新定位时填 true，否则不填或填 false"}},
        ["action"]),
]

TOOL_NAMES = [t["function"]["name"] for t in TOOLS]


def request_tools(*, pause=False, resume=False, status_only=False):
    """Tool menu shared by real requests and their silent system-prefix prefill."""
    return [tool for tool in TOOLS
            if (tool["function"]["name"] != "resume_navigation" or resume)
            and (tool["function"]["name"] != "pause_navigation" or pause)
            and (not status_only or tool["function"]["name"] == "get_navigation_status")]
