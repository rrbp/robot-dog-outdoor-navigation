"""Explicit immediate requests that can interrupt an active Agent turn."""
import re

_DIRECT = re.compile(
    r"(?:小浙)?(?:请|麻烦)?(?:你|帮我|给我)?(?:先|现在|马上|立即|立刻|赶快|快点|快|赶紧|直接)*"
    r"(?:停(?:下来?|一下|一停|车|住)?|急停|紧急停车|别动|不要动|刹车|停止(?:行进|行走|前进|导航|移动)?|"
    r"暂停(?:一下)?(?:自动)?(?:导航|任务|行走)?|"
    r"(?:切换(?:到|成)?|换成|转成|改用|交给)(?:人工|手动|遥控器?)(?:操作|控制|接管)?|"
    r"(?:我来|我要|让我|我想)(?:用)?(?:接管(?:控制|导航)?|遥控(?:器)?(?:操作|控制|接管)?|手动(?:操作|控制|接管))|"
    r"(?:人工|手动|遥控)(?:操作|控制|接管)|接管(?:控制|导航)?|解除(?:底盘)?(?:自动控制|控制授权|授权))"
    r"(?:一下|吧|啊|呀|哦)*")
_CONTEXT = re.compile(r"(?:小浙|前面(?:有|有人|有车|有障碍物|有台阶|有人挡着)|有危险|危险|注意|紧急情况|我来调整(?:位置)?)")


def urgent_pause(text):
    text = re.sub(r"\s+", "", text)
    clauses = [c for c in re.split(r"[，,。！!；;、]+", text) if c]
    # ASR sometimes omits punctuation after an obstacle observation.
    if len(clauses) == 1:
        clauses = re.split(r"(?<=前面有人)(?=你?快|请|先|停)|(?<=前面有车)(?=你?快|请|先|停)", clauses[0])
    # Native ASR may join a stop and takeover into a single clause.
    clauses = [part for clause in clauses for part in re.split(
        r"(?<=停下)(?=我来|我要|让我)|(?<=停一下)(?=我来|我要|让我)|(?<=停车)(?=我来|我要|让我)", clause)]
    if re.search(r"翻译|复述|朗读|解释|如果|假如|等到|等我|不要停|别停|不用停|不能停|没让停|停了吗|意思", text):
        return False
    return any(_DIRECT.fullmatch(c) for c in clauses)
