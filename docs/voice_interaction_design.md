# Outdoor navigation 语音交互接入设计

日期：2026-11-13。硬件条件已确认：不带 ESP32 的 ReSpeaker XVF3800，有源喇叭的音频接 XVF3800，喇叭另有 USB 供电。

**已选定 Zipformer + CosyVoice3 0.5B 原生双流，复用现有 Qwen3 30B。** 当前实现为独立纯聊天入口：ASR 定稿 → Qwen SSE 文本增量 → CosyVoice 文本 generator → PCM 流，支持插话取消；未把语音接入导航工具执行。入口、安装与实际部署状态见 [语音实现](../application/voice/README.md)。

本文保留硬件依据和后续导航集成设计；以下工作台/工具播报方案并不等于当前已经实现。用户本轮要求“先实现部署，不运行推理”：Qwen 保持停止，未运行 ASR/TTS/LLM、录音、传感器或运动。实现保留原生参数，不加入质量准入、自动回退或重试。

## 实施前审查与接入位置

通过 SSH 核对的运行根目录为 `/home/zhaolab/outdoor_navigation`。

| 项目 | 实施前审查快照（非当前运行状态） |
|---|---|
| 系统 | aarch64，L4T 39.2.0，Python 3.12.3，12 个 CPU 核 |
| 文本模型 | `Qwen3-30B-A3B-Instruct-2507-FP8`；最初审查时容器 `dognav-vllm` 运行，随后按建图授权停止；语音部署未恢复它 |
| 服务 | `127.0.0.1:8000/v1`，vLLM `0.19.0+cu130`，Hermes 工具解析器 |
| 启动配置 | `--enable-auto-tool-choice --tool-call-parser hermes --max-model-len 16384 --gpu-memory-utilization 0.60` |
| 内存快照 | 系统总量约 59 GiB，available 约 18 GiB；这是当时整机状态，不是可保证分给语音的独立显存额度 |
| 音频硬件 | `/proc/asound/cards` 只有 Thor HDA/APE，USB 中未发现 XVF3800，符合尚未到货的情况 |
| 工作台 | 本次检查未见 8770 监听；没有为检查而启动它 |
| 语音实现 | 审查前没有；现新增 `application/voice`，既有 `llm.py` 新增 `chat_stream()`，同步导航接口不变 |

现有链路已经有可复用的文字入口：

```text
工作台 /api/v1/field/chat
  → FieldAgent.send(text)
  → /agent/user_text
  → AgentCore → Qwen 工具调用 → RosBackend → 地点服务 / 导航执行器
  → /agent/tool_trace 和 /agent/reply
  → 工作台显示
```

但它并非通用聊天接口。`FieldAgent.send()` 要求实机导航已启用、底盘获授权、定位和执行器就绪，且上一条请求已完成。因此普通语音聊天不能简单绑定到该接口，否则要先授权机器人运动才能聊天。

### 源码依据

以下行号对应本次读取的板端源码，路径均以 `/home/zhaolab/outdoor_navigation/` 为根。

| 文件与行 | 机制及改造意义 |
|---|---|
| `navigation_agent/src/dog_nav_agent/dog_nav_agent/llm.py:33–51` | `chat()` 不设置 `stream`，通过 `json.load(r)` 读完整响应后返回；当前 `max_tokens=512` |
| `navigation_agent/src/dog_nav_agent/dog_nav_agent/agent.py:163–181` | 用户轮次和系统事件共用会话锁；现有用户入口固定给出导航工具集 |
| `navigation_agent/src/dog_nav_agent/dog_nav_agent/agent.py:183–256` | 依次调用模型、解析工具、执行工具并继续下一轮；最终回答经过动作声明校验，部分只读回答由工具结果重写 |
| `navigation_agent/src/dog_nav_agent/dog_nav_agent/agent_node.py:45–57,77–109` | 输入进入串行 `queue.Queue`；整轮结束后才发布 trace/reply，事件也可能排在当前推理后面 |
| `navigation_agent/src/dog_nav_agent/dog_nav_agent/prompt.py:8–22` | 现有地点查询、预览、出发、改目的地、取消和简短口语回答约定 |
| `application/web_console/field_agent.py:408–445` | `send()` 有授权与 pending 检查；`stop()` 先撤销会话，再解除底盘控制并取消导航 |
| `application/web_console/server.py:241–310` | 地图/会话版本、页面所有者、8 秒控制租约；停止不等待模型回复 |

当前模型属于非思考版，不需要为了语音再切换“关闭思考”模式。没有必要先更换成语音端到端大模型；ASR/TTS 可以作为它的输入输出适配器。[Qwen 模型说明](https://huggingface.co/Qwen/Qwen3-30B-A3B-Instruct-2507)

## 硬件连接与回声消除

```text
Thor USB 主机口
    │ USB 数据 + XVF3800 供电
    ▼
XVF3800 XMOS USB-C
    ├─ 四麦采集 → 板内降噪 / 波束成形 / AEC → USB 上行 → Thor
    └─ USB 下行 TTS → 板内播放路径 → 3.5 mm AUX → 有源喇叭
                                                       ▲
                                                       │ USB 供电
                                                合适的 5 V 电源
```

喇叭的 USB 线承担供电，音频仍通过 XVF3800 的 3.5 mm 输出；不把喇叭电源线理解成第二条音频通路。XVF3800 的 XMOS USB-C 则承担音频数据与板供电，不需要 ESP32 或 I²S 中转。3.5 mm 是官方支持的有源音箱输出方式。[Seeed 接口说明](https://wiki.seeedstudio.com/respeaker_xvf3800_introduction/)

**为什么一定要从 XVF3800 播放？** 麦克风同时收到用户声音和扬声器声音。回声消除 AEC 利用“系统刚刚送给扬声器的信号”估计并消除后一部分，而不是简单把录音静音。XMOS USB 参考方案使用主机下行左声道作为单声道 AEC 参考；TTS 若提交双声道，就让左右声道包含相同的单声道语音，避免把语音只放在右侧。绕到 Thor HDMI、蓝牙或另一张声卡播放，不会自动为板内 AEC 建立参考。[XMOS 数据表第 3.4 节](https://www.xmos.com/documentation/XM-014888-PC/pdf/xvf3800_datasheet_v3.2.1.pdf)

USB 供电可来自满足喇叭规格的主机口或独立供电口；按实际额定电流选择。最终安装时检查音箱增益、削波、供电噪声及与麦克风的距离，不让音箱紧贴或遮挡麦克风阵列。硬件 AEC 有助于双讲，但不保证运动噪声中可靠识别和打断。[XMOS 用户指南第 4.2.11 节与第 6 节](https://www.xmos.com/documentation/XM-014888-PC/pdf/xvf3800_user_guide_v3.2.1.pdf)

### 音频格式

到货后先查当前固件暴露的真实采集与播放格式，不预先刷固件，也不硬编码声卡索引。官方既有 16 kHz 配置，也有专用 `v2.1.0_48k2ch` 固件；后者文档确认的是采集配置，不能据此推断全部播放格式和位宽。[Seeed 固件 FAQ](https://wiki.seeedstudio.com/respeaker_xvf3800_faq/)

接入时按实机结果执行以下接口转换：

- 输入选择已处理的 ASR 单声道，送模型前统一成 16 kHz mono；不要把所有采集通道平均，也不要默认第一个通道就是最佳 ASR 通道。具体通道路由随固件核对。[官方通道控制说明](https://github.com/respeaker/reSpeaker_XVF3800_USB_4MIC_ARRAY/blob/master/python_control/readme.md)
- 采集层以约 10–20 ms PCM 帧入队；这是传输帧长，不是模型推理块长。模型按其原生块长、缓存和前瞻解码。
- 播放层将 TTS 原生采样率重采样到设备支持的播放格式；不能仅修改 WAV 头。持续重采样器保留跨块状态，避免各块边界产生杂音。
- 设备固定用枚举出的稳定标识，采集与播放绑定同一 XVF3800。启动格式不匹配时明确报错，不默默换到其他声卡。

## 已选定的软件组合

| 模块 | 第一阶段 | 后续比较与原因 |
|---|---|---|
| 语音转文字 ASR | `sherpa-onnx` + 中英双语 streaming Zipformer small INT8，CPU | 同运行时的 streaming Paraformer 作为中文识别对照；用项目地名和实际噪声决定，不凭通用榜单判断 |
| 说话开始与结束 | 流式识别器原生 endpoint；需要双讲检测时接原生 VAD | VAD 判断“有没有人声”，endpoint 判断“这一轮是否说完”；不叠加多个完整的静音等待 |
| 文字理解与导航决策 | 现有 Qwen3-30B-A3B-Instruct-2507-FP8 | 复用模型服务和既有工具执行链 |
| 文字转语音 TTS | CosyVoice3 0.5B 原生双流，独立环境 | 增量文本输入与音频输出；不用 Melo，不做自动模型回退；首包、音质及共跑成本待授权实测 |

ASR 使用 CPU，TTS 采用原生 PyTorch 路径。LIO 也消耗 CPU，Qwen 与 TTS 共享板端 GPU/内存；当前保留原生参数，后续根据实际测量再优化线程与资源配置。

### ASR 的选择依据

`sherpa-onnx` 官方有 Linux aarch64 CPU wheel、双语 Zipformer 的 INT8 模型和麦克风流式示例。模型持续吃入音频，维护解码状态，输出可修正的 `partial` 和轮次结束后的 `final`。适用的 transducer 解码器可通过 `modified_beam_search` 加地图地名热词；热词只是识别偏置，最终地点仍由已有 `find_place` 和地图标注决定。[ARM 安装](https://k2-fsa.github.io/sherpa/onnx/python/install.html) · [流式模型](https://k2-fsa.github.io/sherpa/onnx/pretrained_models/online-transducer/zipformer-transducer-models.html) · [热词](https://k2-fsa.github.io/sherpa/onnx/hotwords/)

如果中文实录上的识别效果不足，可比较 sherpa-onnx streaming Paraformer 或 FunASR 的 `paraformer-zh-streaming`。FunASR 示例中的 600 ms 是推理分块设置，不是对话总延迟；SenseVoice 的文件/分段转写接口不应仅因外包了 WebSocket 就被称为原生增量识别。[Paraformer](https://k2-fsa.github.io/sherpa/onnx/pretrained_models/online-paraformer/paraformer-models.html) · [FunASR](https://github.com/modelscope/FunASR)

不设置自有“置信度不够就静默扔掉整句”的准入阈值。中间文字允许修订，定稿进入对话；地名歧义由原有查询和澄清机制处理。用户说“去东门……不，去西门”时，不应在前半句 partial 上执行导航。

### TTS 要区分句级流水和真正双流

早期讨论的 Melo 句级方案（未采用）的工作方式是：Qwen 先产出一句短语，TTS 合成这一句，播放时继续处理下一句。它不要求等整个回答，但不是随意喂一个文字 token 就立刻返回 PCM。官方 sherpa 模型的输出采样率为 44.1 kHz，需要按 XVF3800 实机播放格式转换。[Melo 模型](https://k2-fsa.github.io/sherpa/onnx/tts/pretrained_models/vits.html) · [句级回调实现](https://github.com/k2-fsa/sherpa-onnx/blob/master/sherpa-onnx/csrc/offline-tts-vits-impl.h)

CosyVoice2/3 的原生路径支持增量文本输入与音频输出。已选定 CV3 使用文本 generator 加 `stream=True`；当前源码明确不支持在其 vLLM 后端上使用 generator 文本输入。因此先验证原生 PyTorch 路径，不复用或改造现有 Qwen vLLM 容器。官方 FastAPI 示例虽然返回 `StreamingResponse`，但接收完整表单文本，不能直接当成双流实现。[CV3 模型](https://huggingface.co/FunAudioLLM/Fun-CosyVoice3-0.5B-2512) · [双流实现](https://github.com/QwenAudio/CosyVoice/blob/main/cosyvoice/cli/model.py) · [FastAPI 示例](https://github.com/QwenAudio/CosyVoice/blob/main/runtime/python/fastapi/server.py)

CosyVoice 的依赖需在 Thor 独立环境验证，不直接把上游固定版本的 Torch/CUDA/ONNX Runtime 安装进导航或 Qwen 环境。当前模型是显式配置选择，不做运行失败后的静默模型回退。[上游依赖](https://github.com/QwenAudio/CosyVoice/blob/main/requirements.txt)

## 后续导航集成的数据通路设计

```text
XVF3800 处理后录音
  │ PCM / frame_seq / sample_index
  ▼
采集与格式转换 → ASR 会话缓存 → partial（仅 UI）
                                │ final / turn_id
                                ▼
                       对话轮次协调器
                         │ messages / tools
                         ▼
                    Qwen HTTP SSE 流
                         │ content_delta / tool_delta
                         ▼
              Agent 工具循环与既有回答校验
                  ├─ 完整工具参数 → 原有 backend → tool_result
                  └─ 可播文本 committed_text / segment_seq
                                │
                                ▼
                      TTS → PCM chunks → 播放队列
                                              │
                                              ▼
                                      XVF3800 → 有源音箱

用户插话 → 轮次取消 → 停止旧生成 + 清空旧播放；采集始终继续
明确停止导航 → 独立停止入口 → 原有停止与撤权流程
```

### 传输边界

主要音频路径都在 Thor 本机，不必把声音绕到电脑、校园网或服务器再回来。同进程用队列，独立进程可用本地 socket；Qwen 继续走 loopback HTTP，使用 SSE 增量响应。机器人和网页之间只需要发送识别文本、对话状态和必要事件。第一阶段没有引入 WebRTC 的必要。

若硬件到货前借用电脑麦克风调试，可单独加浏览器到 Thor 的 WebSocket PCM 输入，或按实时节奏送入用户提供的 WAV。16 kHz、16 bit、单声道只有 `16000 × 2 = 32000 B/s`，20 ms 一帧为 640 字节；局域网内没有必要先做 Opus 编解码。浏览器通常提供另一采样率，必须真正重采样。浏览器采集还需满足 secure context 条件，走 localhost SSH 隧道比直接访问明文校园网 IP 合适。[浏览器采集要求](https://developer.mozilla.org/en-US/docs/Web/API/MediaDevices/getUserMedia#privacy_and_security)

遥控输入/播放只是测试适配器，正式机器人不依赖浏览器传音频。现有工作台是 `ThreadingHTTPServer`，不要假设它已经支持 WebSocket；音频调试端点可放在独立本地服务，工作台状态先用 SSE 或现有状态接口。

### 模型流式不是直接朗读所有 token

在 `LLM` 中新增 `chat_stream()`，保留 `chat()` 作为现有评测和非流式调用的兼容接口。前者解析 SSE，将普通内容片段与工具参数片段分开。按工具索引累计名称、调用 ID 和参数，确认调用完整结束后再交给原有 `Guard` 和 `RosBackend`；不能用一个尚在增长的 JSON 调用工具。传输中断显式报告该轮失败，不执行残缺调用，不自动重试有副作用的操作。[vLLM 工具调用](https://docs.vllm.ai/en/latest/features/tool_calling/)

现有 Agent 在整段回答生成后才运行 `unbacked_claims()` 和 `grounded_readonly_reply()`。如果直接让 TTS 消费原始 content，后续代码即使改正“已出发”，错误的话也已经被听见。建议按模式采用不同的播报策略：

| 模式或内容 | 什么时候允许出声 |
|---|---|
| 普通聊天，无导航执行工具 | 当前入口直接把 Qwen content delta 送原生 CV3 generator，由模型自身的文本/语音 token 调度；不做句级拼接；实时机器人状态仍不能由模型猜测 |
| 导航工具请求 | 工具名、参数 JSON 和原始决策文字不播报；保留原有执行顺序 |
| 工具结果与关键状态 | 由真实结果生成简短事件播报，例如“路线已算好”或“导航任务已接受”；不等第二次 LLM 美化 |
| 导航自由文字最终回复 | 第一版保留整轮既有校验后再播报；后续若做句级提交，必须覆盖当前完整校验语义 |
| 到达、失败、定位变化 | 根据执行器实际事件先给简短状态播报；需要解释时再交模型，避免关键状态排在长对话后 |

`accepted=true` 表示导航任务被接受，不等于机器人已经产生位移；语音措辞应体现这个区别。数字、目标名、到达和停止结果均从现有后端取，不用模型补全。

若未来加入非双流 TTS，可考虑短语分段。当前 CV3 保持一个文本 generator 和一个合成会话，不按字或按句重复调用 TTS；Qwen 增量各自按原生前端分词，数字、英文与跨片段上下文的韵律需要实测。

## 后续工作台模式与打断语义设计

### 普通聊天不需要运动授权

在同一个协调器里显式区分 `chat`、`preview`、`field`，由当前工作台模式和操作员选择决定工具权限，不额外增加一次 LLM 意图分类请求：

- `chat`：可以在未开传感器、未开导航时与 Qwen 对话；不配置运动后端。需要机器人实时信息时明确不可用，而不是猜测。
- `preview`：复用现有地图预览能力，只规划不移动。
- `field`：复用当前地图、定位、控制所有者、显式 arm 和执行器；语音和网页文字走同一个受控入口。

第一阶段由网页操作员启用“接收语音”，可用按住说话简化轮次划分，再加入免按键 VAD 和唤醒词。唤醒词只打开收听窗口，不授权底盘。原始音频默认不保存、不上传；调试录音由操作员明确开启。

**不能让 ASR 进程直接向 `/agent/user_text` 长期发布来绕过工作台。** 该 topic 本身不携带页面租约和地图版本。第一版将本机语音会话绑定到已授权的工作台会话，语音定稿在工作台内复用同一权限检查；浏览器断连仍按现有 8 秒规则退出。不要让音频守护进程伪造页面心跳以维持授权。以后若需要脱离电脑独立工作，单独设计本机监督者的控制权生命周期，不偷偷取消现有租约。

### 插话与停止机器人不是同一个动作

| 用户行为 | 设计语义 |
|---|---|
| 播报中开始说话 | 近端人声检测触发当前播报打断，继续采集新句子；不自动取消已经执行的导航 |
| “别说了” | 停止语音输出和该次回答生成，不把它解释成机器人停止运动 |
| 明确“停止导航” | 独立高优先级停止路径，第一版复用现有停止并退出实机流程；结果以实际反馈播报，之后需重新进入并授权 |
| “不去东门，改去西门” | 等完整识别定稿，再由原有改目的地与确认逻辑处理，不根据前半句话启动或取消任务 |

打断至少要同时处理以下四层：

1. 标记当前生成轮次已取消，并请求关闭该轮模型流；验证实际服务端是否随断连终止生成，不能把关闭 UI 当作释放推理。
2. 取消旧 TTS 任务，清空应用播放队列。当前使用持续低延迟 PortAudio 流，已交给声卡的缓冲不可撤回，可能有短尾音；不宣称瞬时声学停止。
3. 音频块和事件带 `turn_id/generation_id`；旧轮次迟到的结果不进入新轮次。取消是明确状态转换，不是丢弃质量差的输入。
4. 历史记录区分生成内容与实际播放进度。当前未实现逐字播放对齐：完整播放后提交回复，打断则写明“未完整播放”，不假定生成文字全部被听见。后续接工具时须保留已经发生的工具事实。

当前 `AgentCore` 的长轮次锁和 `AgentNode` 的串行队列不会自动支持这些行为。普通对话可以继续串行保持历史一致，但取消信号不能排在同一个工作队列最后；执行任何尚未派发的有副作用工具前也要核对该轮是否已撤销。已派发工具无法靠关闭文本流撤回，必须对账真实结果。

尤其不能把“停止”仅作为下一条用户消息排进模型队列。复用原有停止入口的撤权、任务取消和会话退出，可以防止先前未结束的 Agent 请求在停止后又发出旧目标。语音识别会受噪声影响，语音停止不替代实体急停。首次实现不要做泛化关键词包含匹配，例如把“不用停止导航”误当停止；明确口令规则和独立停止通道需专门验收。

## 延迟优化与测量

用户感受到的首声延迟，应从最后一个字说完开始计时，而不是从发 HTTP 请求开始：

```text
D_first_audio = D_endpoint + D_asr_tail + D_first_speakable + D_tts_first + D_playback
```

- `D_endpoint`：等待判断用户已说完的时间。太长显得迟钝，太短会切断自然停顿。
- `D_asr_tail`：剩余推理块、模型前瞻及 final 整理；已在说话期间完成的识别不重复计入。
- `D_first_speakable`：从 ASR 定稿到第一个可播完整短语，包括模型排队、首 token、分句等待或真实工具执行；不等于 TTFT。
- `D_tts_first`：首个可播语块到第一块 PCM；RTF 小于 1 只说明总体生成快于播放，不保证首包快。
- `D_playback`：输出缓存、设备调度和转换；写入声卡不等于扬声器已经出声。

**普通短问答可先把末字到首声 1–2 秒作为工程目标，不能视为本机已验证性能。** 导航需要多次模型/工具调用，分别报告“首个真实状态播报”和“最终结果播报”，不要用一个立即播放的提示音假装实际答案已经完成。

已有文字评测提供了量级参考：`/home/zhaolab/outdoor_navigation/navigation_agent/eval/results/long_dialogue/budget4000_run1.md` 的 28 轮长对话均值 1.33 s、P90 2.11 s，平均每轮 2.54 次模型调用。对应 `evaluate.py` 测的是 `MockBackend` 下整个 Agent 轮次墙钟时间，并且该报告仍有失败用例；不是实时语音、真实 Nav2 或当前并跑负载的验收。

优化顺序建议如下：

1. 先消除整段音频、整段 LLM 文本、整段 TTS 都完成后才进入下一阶段的串行等待。
2. 模型与音频流在语音会话期间保持常驻；正常运行不要每句加载模型、开关设备或落盘 WAV 再读回。
3. 先用原生 endpoint，观察真实停顿；需要优化时再对比候选静音时长，避免 VAD 与 ASR 各等一轮。不要用较小的音频包长掩盖模型固定块长。
4. 工具结果可直接生成状态短句；同一状态不要再排队读一次 LLM 复述。固定状态音频可预合成，但成功类内容必须等成功事件才播放。
5. 保留现有历史压缩；稳定提示词有助于缓存，是否命中以服务指标为准。不为了“聊天更快”改掉导航查询顺序和确认规则。
6. 播放缓存保持较短，初始可从约 60–120 ms 水位试验；生产过快时暂停继续入队而非无限积压，欠载明确记录。不丢弃正常语音块来假装实时。

每轮记录同一单调时钟下的 `speech_end`、`endpoint`、`asr_final`、`llm_request`、`llm_first_token`、`first_committed_text`、`tts_first_pcm`、`playback_start`、`barge_in`、`playback_stopped`，并保留 `turn_id`。声卡播放时间先作软件估计，硬件到货后再用实际回录测端到端声学时延。

统计 P50/P95 与错误样例，至少分开普通问答、地名查询、路线预览、导航派发、取消、长对话、播放中插话；同时测地名准确率、仅播报时的误触发、双讲漏识别、音频欠载与队列积压。

资源验收必须比较语音单独运行和 Qwen、LIO、保存图定位、Nav2 共跑。整机内存、CPU 线程和 GPU 带宽都共享；保留当前模型与建图互斥，不能由语音服务绕过工作台自动加载 Qwen。普通语音故障不应顺带重启导航或传感器。

## 当前实现与剩余集成

实际文件与命令以 [application/voice/README.md](../application/voice/README.md) 为准。已有 `text`、`wav`、`mic`、`devices` 入口；新增的 Qwen 流式方法复用现有模型地址和模型名。CosyVoice 只补取消、后台错误传播和线程收尾，不改变原生生成算法。源码版本及完整差异位于 `patches/`。

本轮不运行推理。后续经授权先验证文本→流式 WAV、文件 ASR→Qwen→TTS、取消和异常传播；再测首 PCM、端点等待及共跑资源。当前未接网页语音、地图工具、语音导航或事件播报，不能用纯聊天入口控制机器人。

硬件到货后先核对 `lsusb`、`arecord -l`、`aplay -l`、`/proc/asound/cardN/stream0`，把真实双向格式和处理后通道写入 `application/voice/config.py`。随后依次验收仅说话、仅播报、双讲和环境噪声。移动/导航共跑仍需单独授权；USB 供电、3.5 mm 播放通路、安装位置与音量应与最终安装一致。
