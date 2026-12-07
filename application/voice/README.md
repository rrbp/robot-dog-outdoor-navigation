# Thor 语音聊天

## 当前配置说明（2026-11-17，Paraformer 集成）

本次集成选择 sherpa-onnx 流式 **Paraformer INT8**，CPU provider、`num_threads=2`。ASR 与 Silero VAD 均读取 XVF3800 **左通道 0**；板内保留 16 kHz 双声道、20 ms PCM 块，右通道 1 仅用于离线诊断比较，不作为当前 ASR 输入。右路与扬声器回声、现场 AEC 和插话效果仍待实际硬件验证，不能由录音离线结果宣称通过。

导航网页在有效导航会话及控制权下使用 **ASR → 实际导航 Agent → Agent 实际回复 → TTS**；语音进程等待外部 `reply`，不会以独立聊天回复代替导航执行结果。空回复直接完成，不合成音频。独立聊天入口仍走原有聊天链路，不具备导航执行能力。

`tests/voice_web/run.sh` 不自动设置 MPS，不启动、停止或更改 Qwen 容器及参数；Qwen 的加载与导航工作台既有模型管理保持原样。下文带日期的 Zipformer、MPS55、右通道 ASR 与既往音量设置属于历史实验记录，不是当前配置要求。此处记录获准集成的目标配置；部署后真实 ASR WebSocket、协议检查及现场导航/AEC 验证结果另行记录，未运行的检查不视为通过。


独立前台程序，复用导航工作台已有的 Qwen 服务，但**不传入导航工具，不读取机器人状态，也不调用运动接口**。程序不启动或停止 Qwen，不安装后台服务。后续获准运行时，仍通过[导航工作台](../web_console/README.md)加载 Qwen；遵守模型与建图互斥，不从终端绕过工作台另起模型。使用同一个 `127.0.0.1:8000/v1` 端点。

## 数据流与插话

1. **听**：麦克风持续读取配置指定的一个通道，转换为 16 kHz 单声道。每块音频都送给 sherpa-onnx 流式 Paraformer INT8；其原生端点检测确定一轮话的结束。Silero VAD 用同一份音频独立检测开口，仅用于插话，不过滤 ASR 输入。
2. **答**：非空识别结果进入已有导航客户端的 [`LLM.chat_stream()`](../../navigation_agent/src/dog_nav_agent/dog_nav_agent/llm.py)。OpenAI SDK 读取 Qwen 的 SSE 增量，仅将普通 `content` 放进文本队列；不执行工具调用。关闭 thinking、HTTP 自动重试和环境代理；原有非流式 `chat()` 不变。
3. **说**：同步生成器从队列把增量文本交给 CosyVoice3 原生双流推理，逐块输出单声道 PCM。麦克风模式将 PCM 转到播放采样率；文本和文件模式直接以模型采样率写 WAV。官方参考语音在每次进程启动时预处理一次并缓存在模型内存中，不随每轮重新处理。

播放期间若 VAD 检测到新一轮开口，应用取消旧 Qwen 任务、关闭 SSE，通知 CosyVoice3 停止生成并回收其工作线程，同时清空待播 PCM。每轮使用独立播放令牌，旧轮迟到的 PCM 不会重新入队；新一轮仍等待 Paraformer 的识别端点后才请求 Qwen。取消是协作式的：已提交给 PortAudio/硬件的帧不能撤回，已经执行中的 GPU 算子不能立即抢占。服务端收到 SSE 断连后是否及时释放 Qwen 生成计算也待运行验证。程序未另做回声消除或说话人识别，扬声器回声是否误触发插话需在实际硬件上核对。

麦克风会话历史只在内存中：正常完成时，在播放队列清空并等待输出延迟后写入回复全文；中断只记录在界面/日志，用户输入保留，未完整播完的助手回复不提交历史。不再把内部中断标记伪装成 assistant 发言。该等待是基于设备报告的延迟估算，不是实际扬声器播放完成的确认。程序不保存麦克风原始音频；ASR 和生成文本会输出到终端。

**历史延迟观察（Zipformer 阶段）：** 当时保留 Zipformer 原生端点参数（接口默认尾部静音 2.4/1.2 s、最长话段规则 20 s），没有新增一层 VAD 结束等待。Qwen 的增量直接进入同一个 TTS 会话，没有自行分句再逐句启动模型。CosyVoice 仍需满足原生语音 token 分块和前瞻条件，短回答可能在 Qwen 结束后才有第一块 PCM；每轮分块独立从 25 token 开始，并在本轮内按 25 → 50 → 100 增长；前瞻、参考音频对齐与训练分块不变。已修复上游增长状态泄漏至下一轮的问题，见[分块补丁](../../patches/cosyvoice_voice_latency.patch)（在取消补丁之后应用）。首轮分块修复的 FP32 用户日志：预热后首文字→音频 2.63–2.68 s，后续 2 s 音频需 2.48–2.69 s，仍有供音不足。用户 FP16 日志已成功合成，预热后首音频仍为 2.29–3.05 s（服务端回复开始计时）；多数轮次约 2.3 s 在首块声学解码前，首块 Flow 0.47–0.55 s、HiFT 0.07–0.09 s。增长分块仍有供音缺口。现已部署下述语音 token 路径优化，保持 `fp16=True`、`load_trt=False`、`load_vllm=False`、分块/前瞻/对齐及 ASR/Qwen 配置不变；优化后的首声与连续播放待用户网页复测，尚未证明达到 1 s 以内。

## 语音 token 路径优化（2026-11-14）

`Qwen2Encoder.forward_one_step()` 直接调用内部 `Qwen2Model`，读取 `last_hidden_state` 和原有 KV cache；不再计算未使用的文本词表 `lm_head`，也不收集所有层的 hidden states。保留 `Qwen2ForCausalLM` 模块结构和权重键，训练 `forward()` 不变；真正产生语音 token 的 `llm_decoder` 与采样逻辑不变。

原先 3 处推理调用构造 `(1,L,L)` 下三角掩码，但编码器实际只取最后一行。现在直接构造 `(1,1,L)` 全真布尔掩码，送入 backbone 的 `(1,L)` 内容完全相同，因果注意力仍由 Transformers 原生实现。双流两处的 `L=本次输入长度+KV cache 长度` 保持不变；非双流路径也保留它原先的掩码长度语义。没有删掉有效的因果约束，也没有改用整句 TTS。

[补丁](../../patches/cosyvoice_voice_token.patch) 在既有取消、分块、计时补丁后应用。[模拟检查](../../tests/voice_web/check_tts_tokens.py) 执行实际单步方法和 3 处掩码表达式，覆盖 prefill、带缓存解码、掩码内容及设备/形状；不导入模型，不能代替真实 FP16 数值、音质或延迟验证。[部署记录](../../logs/voice_token_20261114/deployment.json)。

## HiFT 增量处理与声源相位（2026-11-14）

`CosyVoice3Model.token2wav()` 保留原生 Flow 前缀解码并裁出新增 mel。`CausalHiFTGenerator.inference_stream()` 复用原生 F0、因果卷积和 STFT/ISTFT；神经计算只处理新增块＋派生的 47 帧上下文，含原生 8 帧待输出尾部的缓存 mel 最多 55 帧。

每轮保存有界 mel、绝对帧/采样偏移，以及低维 F0 和谐波相位增量前缀。相位扫描使用原生 FP32 的布局与完整稳定前缀长度，再生成当前解码窗口的声源；这替代了已证实不等价的 FP64 scalar carry。声源固定噪声按绝对采样位置索引，F0 保留原生 FP64，神经网络保持原生 FP16 autocast，原生 lookahead/finalize 和取消清理不变。低维前缀随时长增长，约 40 字节/mel 帧；不会重算整段高采样率声源或整段神经声码器。

验证覆盖 28 项无模型/CPU 回归，以及固定《将进酒》的六组真实 FP16 mel、69 块音频。修复后的 F0、谐波/合并声源与原生逐点一致；PCM 与原生声源的同窗口 decode 逐点一致，对原生整前缀 decode 仍有窗口形状导致的 FP16 数值残差。B17 的 PCM RMS 差从 0.01774 降为 0.000456；样本数不变。

该修复已部署，**不是漏读或 <1 s 首声问题已解决的声明**。独立空白规范化 A/B 同时出现改善与回归，正式文字链路未改动。Flow 仍重算前缀；双流、插话、ASR/Qwen、分块与播放器保持原样。详见[受控实验](../../tests/voice_ab/README.md)和[部署记录](../../tests/voice_ab/results/hift_phase_fix/deployment.json)。

## 依赖与源码

- 当前采样器按原 dtype 逐项计算 top-p 边界，只一次搬运最多 25 个概率；RAS 使用 CPU 整数历史计数。保留原生排序、概率、重抽与 RNG 语义；Thor CUDA／FP16 差分验证通过。此优化不修改文本分片或模型条件，不是漏读修复。固定档案的 EOF 候选对照出现回归，未部署；生产保留既有 EOS 编号修复。[研究与采样基准](../../tests/voice_ab/README.md)。
- [`install.sh`](install.sh) 在 Thor 上用 `downloads/voice/` 中的离线包安装到独立 `.venv_voice`，包括解包到环境内的 ARM64 PortAudio；[依赖清单](requirements.txt)记录安装输入，安装脚本生成本地锁定清单。
- `.venv_voice` 通过 `.pth` **只读复用**现有 `.venv_gpu` 的 Python 3.12 site-packages，不向 GPU 环境安装包；[`run.sh`](run.sh) 载入项目既有 GPU 环境变量。
- CosyVoice 和 Matcha-TTS 的官方仓库与固定提交见[源码清单](../../patches/cosyvoice_voice_source.json)。部署使用 `third_party/CosyVoice` 与其 Matcha-TTS 子目录，CosyVoice 的项目补丁依次为[取消与线程回收](../../patches/cosyvoice_voice_cancel.patch)、[每轮分块](../../patches/cosyvoice_voice_latency.patch)、[阶段计时](../../patches/cosyvoice_voice_timing.patch)、[语音 token 路径](../../patches/cosyvoice_voice_token.patch)、[HiFT 有限上下文增量处理与相位](../../patches/cosyvoice_voice_hift.patch)、[EOS 编号](../../patches/cosyvoice_voice_eos.patch)、[等价采样同步优化](../../patches/cosyvoice_voice_sampling.patch)；模型文件位置由 [`config.py`](config.py) 定义。
- [模型清单](../../patches/voice_models.json)记录官方模型来源、固定版本和下载文件；[Qwen 客户端差异](../../patches/qwen_voice_stream.patch)记录新增的流式方法。取消时回收线程、错误跨线程传播、拒收旧轮 PCM 属于轮次生命周期，不是音频质量门控。项目层不做静默回退、自动重试或置信度筛选；上游原有行为保留。

## 运行命令（后续获准后）

在 Thor 上执行：

`text`、`wav`、`mic` 会加载 TTS，需在没有建图任务、并已通过既有工作台加载 Qwen 后手动启用。此入口尚未纳入工作台语音会话 UI，也不是建图并跑入口。

```bash
cd /home/zhaolab/outdoor_navigation
bash application/voice/run.sh devices
bash application/voice/run.sh text '你好，介绍一下你自己'
bash application/voice/run.sh wav /path/to/input.wav
bash application/voice/run.sh mic
```

- `devices` 只列出 PortAudio 设备，不加载模型。先用其核对 [`config.py`](config.py) 中的设备名、采样率、输入通道数和选用的通道索引、输出通道数。目前配置是待实际 XVF3800 固件与音频布线核对的 16 kHz 双通道档，不做自动探测。
- `text` 跳过 ASR；`wav` 按块读取输入文件的第一通道，通过同一个流式 Paraformer INT8 识别后提交一次聊天请求。两者默认写入 `runs/voice/<UTC 时间戳（含微秒）>.wav`，也可在命令末尾提供输出路径；显式指定路径会覆盖同名文件。
- `mic` 使用配置指定的设备连续听、答、播，按 Ctrl+C 退出；不生成录音文件。

采集和播放均绑定同一 XVF3800：Thor USB 连接麦克风，XVF3800 的 3.5 mm 输出接有源喇叭，喇叭另一条 USB 线仅供电。播放单声道复制到左右声道，保留板内 AEC 的参考音频路径。接线与固件依据见[硬件设计说明](../../docs/voice_interaction_design.md#硬件连接与回声消除)。

## 验证范围

初次部署只做静态/导入检查。用户随后通过独立网页验证了文字与播报，并报告首声慢及内部中断标记被 Qwen 复述。2026-11-14 修复跨轮分块和会话历史；原生控制流 fake-token、HTTP/WebSocket fake-model 和浏览器 fake-audio 检查不加载真实模型。修复后的延迟、设备档位和插话效果仍待用户实测。

2026-11-14：代码、固定版本模型权重与独立环境已部署到 Thor，离线安装及依赖导入通过；Torch 从既有 `.venv_gpu` 读取。导入时发现的 PortAudio 库名缺失和 Matcha-TTS 的 `gdown`/`wget` 依赖已在本环境修复。[导入记录](../../logs/voice_setup_20261113/import.log)保留实际版本和接口签名；[`inspect_voice_dependencies.py`](../../tools/inspect_voice_dependencies.py)只导入模块，不构建模型。

[部署清单](../../logs/voice_setup_20261113/deployment.json)记录实际模型文件、检查范围和服务状态；Qwen 在部署完成检查时未运行，8000 端口未监听。

## TTS 阶段计时（原生 FP16，2026-11-14）

`VOICE_TTS fp16=True load_trt=False load_vllm=False` 在用户加载模型后记录实际开关。原生 FP16 指使用上游 autocast，不手动全模型 `.half()`，也不修改量化、解码步数或音色。`TTS_STAGE uuid=...` 关联同一次原生合成：

| 字段 | 含义 |
|---|---|
| `first_speech_token_ms` | 语音 token worker 开始至第一个可用语音 token，包含输入等待 |
| `llm_wall_ms` | 整个语音 token worker 的墙钟耗时，完成/取消/异常均记录 |
| `text_pull_ms` | 拉取上游文本 token 的总时间，包括队列等待、原生文本分词及转换，不是纯 GPU 计算 |
| `llm_excluding_text_pull_ms` | 上述两者之差，包括语音 LM 解码、CPU 提交与竞争等待，不是孤立 GPU kernel 时间 |
| `flow_cuda_ms` / `hift_cuda_ms` | 每块 Flow 声学解码 / HiFT 波形生成在各自 CUDA event 边界内的流时间跨度 |
| `acoustic_wall_ms` | 本次 token→波形调用直至 GPU 输出就绪的墙钟时间，不含后续 CPU 音频拷贝和网络 |
| `token_offset` / `input_tokens` / `samples` | 当前输出偏移、累计输入 token 数、输出采样点数；标明 `finalize` 与 `fp16` |

CUDA event 只在该音频块末端等待一次；不在 Flow/HiFT 之间或每个语音 token 后同步，也不调用全设备同步。原生输出随后本就需要 `.cpu()` 等待该音频流。事件跨度可能包含 CPU 提交空档与 GPU 资源竞争，不能当作隔离的纯计算时间。语音 LM 与声学阶段可重叠，**不可将所有阶段时间简单相加当作首声延迟**。时钟和日志有少量观测开销。

网页服务额外记录每块 `VOICE turn=... audio_chunk=... elapsed_ms=... audio_ms=... samples=...`；以相邻块到达间隔与可播放时长定位供音空档。网页已有首文字/首音频/排程显示不变。计时不丢数据、不重试、不回退；异常仍原样传播。

TensorRT 本轮未开启。固定版本的原生入口仅替换 Flow 的 `decoder.estimator`（DiT），不是整个 TTS 链路；该版本还明确警告 DiT TensorRT FP16 引擎存在性能问题，需要在目标设备上实测后选择。
