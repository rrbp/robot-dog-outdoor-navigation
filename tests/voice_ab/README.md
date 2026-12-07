# 固定《将进酒》的独立语音 A/B

> **最新 MPS 对照（2026-11-15）**：[完整报告](results/qwen_mps_20261115/REPORT.md)。无 MPS、100%、55% 各完成四个正式样本；55% 显著缩短开头断粮，但未达到 <1 s 首声。85%/70% 原生预热失败，未产生性能样本。原 Qwen 与 8781 按用户要求保持停止，未部署任何配额。


## 当前结论与部署状态

2026-11-15：无损分段已改善长回复覆盖；真实 Qwen 并发对照进一步定位开头供给瓶颈。早期的整联缺失已在语音 token 序列中形成，单换声学解码不能补回；四组受控分段输出均识别到目标联与全文轮廓，但仍不宣称通用逐字无误。

当前独立网页只在每轮首个原生上下文用 `25→25→50→75→100`，后续保留原生 `25→50→100`。最终全文并发对照最大/总模拟断粮 2.407/3.511→1.567/2.860 s，2→3 次；第一块仍相同，首声约 3 s，<1 s 未达成。更密的 C 未显示一致优势，不采用。既有 EOF 负例与空白规范化反例均保留；无门控、回退或重试。

42 项板上无模型检查和 5 项假浏览器检查通过，8781 已部署为 PID10349；Qwen 未重启或重配。[网页当前实现](../voice_web/README.md#首段平滑音频分块2026-11-15) · [部署审计](../../logs/voice_smooth_web_20261115/deployment.json) · [并发实验报告](results/qwen_concurrency_hops_20261115/REPORT.md)。运行实验获授权使用 TTS 与限定 Qwen 请求；没有麦克风、导航或运动。以下实验数字来自固定输入原生 PCM 与零传输播放模拟，实际网页听感仍待复测。

## 真实 Qwen 并发 × 早期 hop 对照（2026-11-15）

[实验报告与逐臂证据](results/qwen_concurrency_hops_20261115/REPORT.md)。同一 CosyVoice FP16 原生实例重放固定归档文本时序、音色、RNG，把 Qwen 空载与一条约 9.4–9.6 s 的真实 SSE 解码请求交叉对比，**新 Qwen 输出没有喂给 TTS**。并发使前 41 个语音 token 晚约 0.57–0.69 s 到齐，首个 Flow / HiFT 再增约 0.31–0.33 / 0.11–0.13 s，首 PCM 晚约 0.92–1.16 s。两组各四臂的语音 IDs、首块 PCM bits 和总样本数不变。

更平滑的 **25→25→50→75→100** 不改变首块门槛，空载时消除两组约 0.30 s 的模拟断粮；并发时最长缺口下降 0.79–0.98 s，总缺口下降 0.52–0.73 s，但从 2 次停顿变为 3 次，仍有 1.49–1.62 s 最长缺口。继续细分的 C 只在一组 busy 更少总断粮，最长缺口和声学工作反增，不采用。这里比较的是原生 PCM 供给／零传输模拟，不能当成实时网页或实机声学验收。

全文 busy 补测只对首个文本上下文启用该平滑 hop，后续保持 A：最大／总断粮 2.407／3.511→1.567／2.860 s，停顿 2→3 次，声学块 18→19，结束 40.088→40.103 s；3 段语音 IDs、首 PCM bits、总样本数均一致，两接缝仍无断粮。[完整对照](results/qwen_concurrency_hops_first_20261115/run/summary.json)。

## 无损分段重建上下文：四组受控 A/B（2026-11-15）

### 实验控制

- A：全文一次原生 `tts(stream=True)`；B：三个独立原生上下文，分别使用原档案 IDs `[0:73]`、`[73:138]`、`[138:213]`。正文 236 字符、202 个分片、213 IDs 全部保留，包含段首空格／换行及最后空分片；不重分词、不清理空白。
- 切点借用原生中文标点规则：超过 60 个 Unicode 字符后遇完整分片末尾句界；下一条含 ID 的分片到达才确认切段。三段各 79／74／83 字符。第一段随到随喂，**不先等整段或整篇生成**；最后一段等真实上游 EOF。
- 以会话 `085d1ae7399f49668a168485e9c516ae` 的第 3／4／6／8 轮分别作配对。每对恢复同一档案 CPU/CUDA RNG 一次，B 段间自然推进随机流；四对按 AB／BA／AB／BA 运行。全部使用同一 `speaker.pt` 和同一模型实例的声学噪声表。
- 使用 `events.jsonl` 的 Qwen 分片真实到达期限，而不是受背压影响的 native 消费时间。Qwen 容器仍运行但不推理，故是**文本到达时序重放，不含 Qwen 同卡计算竞争**。两臂共用已部署采样器、原生 FP16／25→50→100 hop／EOS／HiFT，不启用此前失败的 EOF 候选。
- 单独运行第一段预热并归档，正式八臂不含预热；预热首次 PCM 为 3.224 s，但它也不含模型加载耗时。5 项本地及板上无模型检查通过；hook 不新增逐 token GPU 同步。所有原生终止、异常传播和上下文清理保留。

### 覆盖与时延结果

| 档案 RNG | 目标联：A → B | 首 PCM A／B (s) | 原生 PCM 时长 A／B (s) | 合成墙钟 A／B (s) | 最大模拟断粮 A／B (s) |
|---|---|---:|---:|---:|---:|
| 3 | 有 → 有 | 1.887／1.886 | 44.52／51.08 | 42.378／34.491 | 0.257／0.279 |
| 4 | 缺 → 有 | 1.988／1.898 | 47.48／56.20 | 44.181／39.411 | 0.365／0.310 |
| 6 | 缺 → 有 | 1.983／1.971 | 50.16／56.92 | 49.314／40.093 | 0.247／0.306 |
| 8 | 缺 → 有 | 1.983／1.975 | 43.80／51.96 | 42.081／36.324 | 0.276／0.285 |

“有／缺”来自同一 Zipformer 对完整拼接 PCM 的离线转写及原文顺序核对，目标是“古来圣贤皆寂寞，惟有饮者留其名”。A 四组全部 raw／accepted speech IDs 精确复现历史档案；B 四组没有相同的整联缺口，12 句及诗末轮廓可辨。

这不等于逐字无误：B3/B6 的“会须一饮三百杯”附近仍各有一个 ASR 字符删除；B3 “留其名”附近有“刘其米其名”的重复迹象。A4/6/8 全文对齐均有连续 14 字删除，B 最长连续删除为 0／1 字；平局对齐会把邻句“秦／陈王”的一个字错分配到目标联，所以不把自动对齐边界作为声学真值。所有原转写、字符对齐及时间估计均保留，不以 ASR 分数挑选输出或重试。四个固定随机状态及一首诗也不能代表通用成功率。

**同一内容范围的试听切片（原生 PCM，仅裁出第 8–10 句附近，不插入／删除内部样本）：** [第 8 组 A 连续上下文](results/context_segments_20261114/listening/turn_0008_A_continuous_lines8to10.wav) · [第 8 组 B 分段](results/context_segments_20261114/listening/turn_0008_B_segmented_lines8to10.wav)。切片边界取自 ASR 时间估计，两份长度不同；完整音频位于各臂 `emitted.wav`。

### 为什么长回复合成更快，首声却没变？

四对的首个声学块都是相同 41 个 accepted IDs，产生的 32,640 个 PCM 样本**逐位相同**；进入首块 Flow 前都只消耗 30 个文本 IDs，尚未走到 73-ID 分段边界。首声时间差 0.6–89.6 ms，最大差值主要来自同输入 Flow 耗时波动，不是分段提前开口。

```text
replay t0 → 首语音 ID 0.416–0.453 s
          → 攒到 41 IDs 并启动首块：再 0.886–0.965 s
          → 首块 Flow + HiFT／输出：再 0.496–0.583 s
          → 首 PCM 约 1.89–1.99 s
```

其中首块 Flow 0.430–0.511 s、HiFT 0.064–0.080 s。“攒 ID”包含 LM、采样、GPU 排队和原生 polling，不能全当成单一 kernel 时间；时间图是观测边界，不是可加总的并行 GPU profile。首声应继续针对前 41 个语音 ID 及首块 Flow，单改 HiFT 无法补足差距。

长回复的主要不同是 **Flow 每块重算当前上下文前缀**。分段限制前缀长度，虽然输出更多音频、块数由 13–14 增至 17–19，累计 Flow 前缀 token 工作量仍下降约 35–49%；总 Flow CUDA 时间从 23.43–28.42 s 降至 13.14–16.62 s。HiFT 因音频和块数增加，反而从 1.28–1.51 s 升至 1.67–1.97 s。LM 排除文本拉取后的墙钟也下降，但与声学并行并含排队，不可把各项节省相加，也不能单独归因为 KV 缩短。

### 接缝与开头停顿分别看

模拟采用相同零传输延迟、首块即播策略：`start_i=max(ready_i,end_(i-1))`，`gap_i=max(0,ready_i-end_(i-1))`。八个 B 接缝均无断粮；原因是下一段首块生成时仍排队约 6.2–11.7 s 音频可播。下一段本身仍需 1.30–1.69 s 才交出首块，**不是重建上下文没有开销**。

八臂都在早期第三块前出现一次 0.247–0.365 s 模拟断粮，分段没有解决它。`ideal_playback.wav` 只补入这些模拟欠载静音，并从第一块开始，不包含起播等待；它不是浏览器实录。

PCM 自身也有停顿：在确切分段采样接缝两侧，以 10 ms RMS 窗口、-40/-50 dBFS 两个明确分析阈值观察，连续低能量区约 0.42–0.58 s。第一处相同句界（“千金散尽还复来。烹羊……”）的 ASR 起音时间括定窗口内，最长 -40 dBFS 低能量段 A 为 0.22–0.45 s，B 为 0.44–0.54 s，配对增加约 0.05–0.23 s。第二处 A 在三个异常状态下根本未读目标联，不能当作相同文本接缝比较。RMS 是离线描述，不是人耳停顿判定，更没有用于裁静音或播放门控。

### 决策与文件

本轮支持保留 CosyVoice 并把分段作为**覆盖改善候选**：不能再把整联缺失归因于浏览器或 HiFT，也不宜仅凭此前长上下文失败立即认定必须换模型。尚未证明全局可靠，也未满足 <1 s 首声／无开头间断。下一步可先人工听辨这些固定 WAV，再在独立网页接入同样的无损分段，验证真实 Qwen 竞争、短回复、插话与接缝；若这些硬指标仍不满足，再以同一输入时序和指标比较替代模型。当前没有安装新模型或把实验切入生产。

- [replay_saved_segments.py](replay_saved_segments.py)：原始 ID／上游到达重放、原生上下文、PCM／token／阶段时序及模拟播放。
- [check_saved_segments.py](check_saved_segments.py)：5 项无模型检查；默认本地档案路径，板上核验时显式指定原运行档案。
- [analyze_poem_coverage.py](analyze_poem_coverage.py)：标准库逐句顺序字符对齐，保留同音替字、删除、重复及原转写。
- [summarize_segments.py](summarize_segments.py)：保存结果聚合、接缝能量观测与试听裁片，不运行模型。
- [预注册条件](results/context_segments_20261114/plan.json)、[运行汇总](results/context_segments_20261114/run/summary.json)、[完整分析](results/context_segments_20261114/analysis.json)。同目录保存 `source_snapshot/`、`synthesis.log`、`asr.log` 和服务前后状态；八臂及预热的 52 份原始结果已下载，共约 84 MB。
- 8781 于获准暂停后恢复（13186 → 13923），板上及本机转发健康正常。生产源码逐项保持不变，Qwen 容器 ID／启动时间未变；没有麦克风、Qwen 生成、导航或运动。

复现须先获得运行与服务暂停授权；以下会实际运行 TTS 和离线 ASR，不是无模型检查：

```bash
bash tests/voice_ab/run.sh replay_saved_segments.py \
  tests/voice_web/diagnostics/085d1ae7399f49668a168485e9c516ae \
  tests/voice_ab/results/new_context_segments/run --warmup
bash tests/voice_ab/run.sh transcribe_ab.py tests/voice_ab/results/new_context_segments/run --emitted-only
python3 tests/voice_ab/analyze_poem_coverage.py tests/voice_ab/results/new_context_segments/run/turn_*/*/transcription.json
bash tests/voice_ab/run.sh summarize_segments.py tests/voice_ab/results/new_context_segments/run
```

## 最新档案：固定 token 声学对照

输入来自会话 `085d1ae7399f49668a168485e9c516ae`。第 3 和 8 轮有完全相同的 236 字符、202 个文本分片、213 个 tokenizer ID 和同一参考音色；第 3 轮可识别出目标联，第 8 轮没有。固定每轮 **accepted speech IDs**，不再运行语音 LM：

| 声学路径 | 第 3 轮：1113 token／44.52 s | 第 8 轮：1095 token／43.80 s |
|---|---|---|
| A：原流式 Flow + 当前增量 HiFT | 保留目标联；与历史 PCM 逐样本完全一致 | 缺目标联；与历史 PCM 逐样本完全一致 |
| B：原生整段 Flow + 原生整段 HiFT | 保留目标联 | 仍缺目标联 |
| C：A 的相同 mel + 原生整段 HiFT | 保留目标联 | 仍缺目标联 |

三臂共用同一模型实例的固定声学噪声表。虽未归档当时的噪声表，当前原生初始化在两轮实测中足以精确复现旧 PCM；这不保证其他环境也能复现。C 相比 A 的 PCM 差 RMS 分别为 0.000491／0.000524，样本数相同。B 确实重新计算整段 Flow，不是仅换 HiFT 或重复使用 A 的 mel。

因此，这两轮的覆盖差异已经编码在语音 token 序列中，不能用浏览器丢块或当前增量 HiFT 来解释。第 8 轮原生静音过滤只移除 8 个 token（0.32 s）；目标跳跃窗口约 30–35 s 内没有过滤，不能解释整联消失。保留静音过滤原规则，没有新增筛选。

脚本：[replay_saved_acoustics.py](replay_saved_acoustics.py)、[check_saved_acoustics.py](check_saved_acoustics.py)。[汇总](../../logs/voice_fix_20261114/acoustic_summary.json)、[转写](../../logs/voice_fix_20261114/acoustic_asr.log)；三臂 WAV、mel、token 和逐块记录位于 `logs/voice_fix_20261114/saved_acoustic_replay/turn_000{3,8}/`，本地及板上均保留。

## 固定文本 ID、参考条件和 RNG：EOF 候选的负结果

原生 FILL 分支在一次 forward 已将 `lm_input` 写入 KV 后退出，但变量仍保留。下一组完整文本会覆盖它；若紧接文本 EOF，尾部拼接则再次包含这份已缓存输入。候选仅在 FILL 分支清空它。4 个 CPU mock 确认了结构差异，但结构差异本身不能证明音质改善。

真实对照保持旧采样器、FP16、参考条件、完整文本 ID 顺序及每轮 CPU/CUDA RNG 不变；每个 ID 逐次交给原生 generator。两臂均用相同整段 Flow／HiFT 合成，避免声学路径混杂。不请求 Qwen，不重新分词，不改变空白或终止规则。

- 两轮 baseline 的 **全部 raw／accepted IDs 与历史档案精确一致**。
- 两轮候选前 588 个 raw speech IDs 与 baseline 一致；forward 索引 628 的尾部入口从 5 个位置缩为 4（3 个剩余文本 + task，移除重复语音位置）。第一次语音 ID 分叉在 raw 索引 589。
- 两轮均有 40 次 forced FILL、零次 sampled FILL；不是提前 sampled FILL 或丢文本的随机事件。

| 轮次 | baseline accepted／时长 | 候选 accepted／时长 | 离线覆盖观察 |
|---|---:|---:|---|
| 3 | 1113／44.52 s | 1114／44.56 s | 候选保留目标联，但没有识别出末句“与尔同销万古愁” |
| 8 | 1095／43.80 s | 719／28.76 s | 候选只读到“与君歌一曲，请君为我倾耳听”附近，后半整体缺失 |

两臂均在 `ignore_eos=False` 时合法生成 EOS6562。结论是 **拒绝部署该候选**，不是把输出验收做成运行时门控。当前没有证据支持它能修复漏读，也没有把强制最短长度、屏蔽终止或 ASR 重试当成补救。

候选只保存在 [llm_eof_candidate.py](../../logs/voice_fix_20261114/llm_eof_candidate.py)，不在生产补丁链中。[replay_saved_lm_eof.py](replay_saved_lm_eof.py) 仅替换双流方法体，其他 LM 与采样代码共用运行时版本；本轮执行时是部署采样优化前的旧版本，源码见 `logs/voice_fix_20261114/before/`。未来复现要明确该版本边界，不能只替换方法体就宣称其他代码也被固定。

[比较汇总](../../logs/voice_fix_20261114/lm_eof_summary.json) · [转写](../../logs/voice_fix_20261114/lm_eof_asr.log)；两臂 WAV、完整 IDs、forward 输入长度／KV 长度、终止采样位于 `logs/voice_fix_20261114/saved_lm_eof_replay/turn_000{3,8}/`。[check_lm_eof.py](check_lm_eof.py) 明确比较隔离候选与 before 快照，不要求生产启用它。

## 已部署：保持采样语义的同步开销优化

`utils/common.py` 原先逐个读取 GPU 累积概率，并用 GPU 标量列表重新构造 tensor；RAS 又把短历史搬到 GPU 做整数计数。现在最多一次搬运 25 个候选概率到 CPU，按原 dtype **逐项累加**，然后从原 GPU 数组切片并按原 dtype 调用 multinomial；历史重复计数直接使用 Python 整数列表。保留 stable sort、越过 top-p 的边界项、top-p=0.8、top-k=25、RAS window=10／threshold=0.1 和原生一次重抽行为。

Thor CUDA 通过 273 项候选精确比较、136 项 FP16 autocast 比较、6 项 RAS 与 3 项原生失败行为测试；两种上下文各 96 次固定种子抽样，ID 零差异，最终 RNG 状态一致。FP16 autocast 下生产 log_softmax 输出为 FP32，dtype 转换也在测试中覆盖。

最初测试夹具误把 CPU `cumsum` 的 FP16 边界结果假定为 CUDA 也相同，实际报错后用探针定位；只移除了该跨设备假设，仍逐项对照真实原生输出。没有用 `cumsum` 替换原生逐项加法，也没有吞掉失败。[探针](../../logs/voice_fix_20261114/fp16_boundary_probe.json)。

| 隔离微基准 | 原实现 ms／次 | 新实现 ms／次 |
|---|---:|---:|
| 宽分布 | 4.454 | 0.813 |
| 尖峰分布 | 0.473 | 0.270 |
| 触发原生 RAS 重抽 | 0.618 | 0.414 |

每项为 7 轮 × 200 次调用，每轮取平均，再报告轮间中位数；不是逐 token P95。Qwen 容器运行但没有生成请求。真实 sampling 墙钟还包含等待已排队 GPU 工作，因此不能把此前首块前约 1.7–1.9 s 的 sampling 时间全部当成可删除开销，也不能由此承诺 <1 s。

[CUDA 结果](../../logs/voice_fix_20261114/sampler_cuda.json) · [差分检查](../voice_web/check_tts_sampling.py) · [生产补丁](../../patches/cosyvoice_voice_sampling.patch)。另有 26 项板上无模型回归通过。仅变更采样实现并恢复网页；实际首声、间断和采样路径在 Qwen 活跃时的表现留给用户复测。

### 下一步，不作未经验证的生产切换

优先对照**无损分段、每段重新建立原生 TTS 上下文**：按原生中文断句规则选边界，保持拼回后的文本 IDs 完全一致，每段内部仍为双流，不等整首、不中途检查或重试输出。测试多个固定随机状态下的全文覆盖、段间韵律与续播间隙。当前 generator 跳过原生字符串前处理，因此仅打开 `text_frontend=True` 不会自动获得分段；此前 C_string 的乱码反例也表明不能直接切换整串入口。

这会改变跨段模型上下文，并有等待段边界和韵律断点的代价，尚未实施。若该对照仍达不到覆盖要求，再用相同文本／到达时间表比较其他 speech LM 或项目，而不是继续替换声码器。首声方面仍需独立评估 LM prefill／逐 token forward、首块对齐和 Qwen 并发；本次未更改 chunk、缓冲或 TensorRT。

## 中文空白的受控对照

只调用原生 `replace_blank` 处理固定诗全文：225→203 个字符，仅删除 22 个 U+0020 空格，字和标点不变。规范结果投影回**同一套 120 个原 delta 槽**，包括 7 个空槽；不按规范后的长度重新切片。A 为细分片 generator，B 为一次 yield 全文的 generator。两种种子各跑 A/B × raw/normalized，仍使用旧 HiFT，避免与相位修复混杂。

这是固定文本实验，不是通用在线 normalizer；没有启用整套文本前处理、原生分句或质量筛选。原生 helper 需要外围正确处理末尾空格，并不适合直接独立应用于任意 SSE delta。

| seed | 入口 | raw 时长 | normalized 时长 | 离线识别末尾观察 |
|---:|---|---:|---:|---|
| 17 | A 细分片 | 40.28 s | 51.40 s | 两路均识别到末句，存在局部替字 |
| 17 | B 全文 generator | 41.20 s | 51.72 s | 两路均识别到末句 |
| 103 | A 细分片 | 46.88 s | **35.56 s** | raw 到末句；normalized 在第 9 句开头结束 |
| 103 | B 全文 generator | 43.08 s | 48.64 s | 两路均识别到末句 |

反例 A103：两路都消费了完整输入并收到 EOS=6562、无取消。normalized 已将全部 203 字符/203 text IDs 读尽，但接受的 speech token 从 1172 降为 889，识别最后一个字在 35.32 s，音频在 35.56 s 结束。不能把这解释为网页漏收块或用户插话。

去空白后 A/B 的文本 ID 仍为 203/202，分词边界效应并未消失。raw→normalized 的最早 ID 差异为零基索引 19；两种种子的语音分叉均发生在读取到这项差异之后。时长只是描述，**不作为完整性验收门控**。

### 参考音频 conditioning 必须一并固定

本轮同一参考路径重新提取的 87 个 prompt speech IDs，与初始归档只有零基索引 75 不同：1910→1937；prompt text 的 22 个 ID 一致。它足以在生成第 3 个 speech token 时改变轨迹，远早于首块 Flow/HiFT。重提取差异的具体来源尚未定位；不能把跨批差异直接归因于随机种子或空白。

为复现旧 B17，新增**显式测试条件**：将 LM 和 Flow 的 prompt token 固定为旧归档值，保留当前提取的 mel/embedding，不动正式应用；保存覆盖前后完整 speaker tensor 快照。结果：

- raw 的文本/语音 ID、11 块 mel 和 **884,160 个 PCM 样本与旧 B17 逐元素相同**；36.84 s，仍缺第 9、11、12 句的识别内容。
- 只移除空白后：1254 个接受 token、50.16 s，识别到第 9–12 句和诗末。

这一正例与 A103 的负例同时保留：**空白会改变生成轨迹，不能保证完整朗读。** 没有根据识别结果重试、选取成功音频或自动回退。

## HiFT 声源相位修复

旧增量路径用 FP64 carry 累加、再转回 FP32；原生使用完整低频前缀的 FP32 `cumsum`。二者不是相同的 CUDA 舍入路径，随后乘以 `2π × 480` 会放大相位差。

修复保存每个 mel 帧的 F0 和 9 个谐波相位增量，使用与原生相同 dtype/布局/前缀长度执行扫描，重新生成当前解码窗口（包含左上下文）的声源。固定噪声仍按绝对采样位置索引，原生 finalize 和 lookahead 不变。

- 只扫描约 50 Hz 的低维前缀，不重算整段 24 kHz 波形或整段神经网络。
- F0 神经网络和波形解码仍为新增块＋47 帧上下文，含待输出尾部的最大窗口实测 255 帧。
- 低维状态随时长增长，最长 46.96 s 测例的 F0+rad 为 93,920 字节；不是宣称全部状态 O(1)。
- 原生 `inference()`、模型权重、Flow、语音 token、FP16、双流、分块、插话及播放排程不变。

六组固定 mel、69 个块，在同一模型实例上对比原生前缀、旧增量和修复后增量：

| 观测项 | 结果 |
|---|---|
| 修复后 F0 / harmonic source / merged source 对原生 | 六组最大绝对差均 **0** |
| 修复后 PCM 对“原生声源＋同窗口 decode” | 六组逐样本相同 |
| 所有音频块、偏移与最终样本数 | 全部相同 |
| B17 对原生前缀 PCM：峰值差 | 0.73041 → **0.02014** |
| B17 对原生前缀 PCM：RMS 差 | 0.01774 → **0.000456** |
| 六组剩余 PCM 峰值差 | 0.01026–0.04403，可由 decode 窗口形状单独复现 |

每组第一块 PCM 与原生精确一致。B17 的 ASR 仍缺相同段落，B103 仍覆盖诗末，说明修复相位不等于修复文本覆盖。

固定顺序探针中的候选 HiFT 中位耗时为 82.96–84.52 ms，旧增量为 83.84–85.43 ms；没有明显退回整段计算，但**这不是端到端首声或并发 Qwen 性能基准**。28 项回归通过：9 Linux 假协议、2 分块、4 计时/接线、3 token、4 浏览器、6 CPU 合成 HiFT。Windows 假 HTTP 尝试曾停在首项并手动中止，最终协议结果来自板上 Linux。

[候选与验证源码](replay_hift_phase.py) · [已部署累积补丁](../../patches/cosyvoice_voice_hift.patch) · [B17 修复后音频](results/hift_phase_fix/seed17/B_generator/phase_candidate.wav)

## 本轮新增复现入口

在板上项目根目录、获运行授权后执行；输出必须选新目录，GPU 测试串行。下列命令沿用当前代码；旧 HiFT 基线与已验证候选各有独立源码快照。

```bash
# 当前原生参考条件，raw/normalized × delta/whole × 两个种子。
bash tests/voice_ab/run.sh synthesize_ab.py --blank-ab --output tests/voice_ab/results/blank_recheck --seeds 17 103
bash tests/voice_ab/run.sh transcribe_ab.py tests/voice_ab/results/blank_recheck --emitted-only

# 固定旧 prompt IDs 的 B17 两臂；不改变正式 speaker 配置。
bash tests/voice_ab/run.sh synthesize_ab.py --blank-ab-archived-prompt tests/voice_ab/results/seed17/setup.json --output tests/voice_ab/results/prompt_recheck --seeds 17
bash tests/voice_ab/run.sh transcribe_ab.py tests/voice_ab/results/prompt_recheck --emitted-only

# 保存的 mel 上验证相位算法，不运行 LM/Flow。
bash tests/voice_ab/run.sh replay_hift_phase.py --fixtures tests/voice_ab/results --candidate third_party/CosyVoice/cosyvoice/hifigan/generator.py --output tests/voice_ab/results/phase_recheck
```

`input_map.json` 保存逐字符和 delta 槽投影；`setup.json` 保存实际 conditioning 和来源；固定旧参考实验另有 `speaker_extracted.pt` / `speaker_effective.pt`。`probe_b.py` 的旧相位探针显式加载初始归档方法，避免被新版内部接口悄悄改变语义。所有测试输入/trace/mel/WAV/失败证据仍集中于 `tests/voice_ab`，正式应用不导入这里。

## 初始入口与声学隔离基线

以下保留修复前的实验及其部署状态，数值与源码快照不覆盖。

2026-11-14（板上日志为 11-15 UTC）。两个独立 GPT-6.1 Sol agent 分别实现/运行与审阅实验。

**本次将“整段内容缺失”与“HiFT 波形不等价”分开了。** seed 17 的全文 generator 在保存音频的离线识别中缺少第 9、11、12 句；同一批语音 token 改走整段 Flow 和原生 HiFT，仍有相同缺段。seed 103 的相同入口又覆盖了这些段落，因此不是固定丢块。增量 HiFT 另有真实 GPU 数值偏差，主要来自振荡声源路径，而非 F0 或窗口拼接。

正文和音频是完整保留的测试证据。Zipformer 的中文同音替字不能直接当成漏字；本次没有人工逐字听辨验收，也没有历史外放 PCM，不能声称精确重现了用户那次“陈王昔时宴平乐”的漏读。

### 设置与隔离

- 输入 [poem.txt](poem.txt)：固定 12 行正文，以两个空格连接，共 225 个字符；去除原回复末尾的额外闲话。
- 复用活动 `application.voice.tts`、官方 zero-shot 参考音频/提示文字、Fun-CosyVoice3-0.5B-2512；原生 FP16，25→50→100 hop，TensorRT/vLLM 关闭。
- 保留原生采样、fill/EOS、静音 token 过滤、Flow/HiFT finalize 规则。只在测试进程内安装观测 hook，不修改模型权重或正式源码。
- 两个种子 17、103。每批三个入口共享同一模型及其固定声源/Flow 噪声表，各入口开始前重置随机种子。
- 不调用 Qwen，不运行浏览器/麦克风/扬声器、导航、传感器或运动。Qwen 容器常驻但本测试不向它发生成请求。
- 8781 经用户批准临时停止以释放模型内存，测试后按原配置恢复。板上与本机转发健康检查、页面均成功；Qwen 容器 ID 和启动时间未变。见 [停止前](service_before.json)、[恢复后](service_after.json)。

| 入口 | 传入原生模型的对象 | 文本 token 数 | 对照意义 |
|---|---|---:|---|
| A_delta | 按固定 1/2/1/3/2/1/4/1 字符宽度切分的 generator | 224 | 模拟细粒度文本增量；不是历史 SSE 重放 |
| B_generator | 仅 yield 一次完整正文的 generator | 227 | 同一原生双流路径，改变分片边界 |
| C_string | 完整字符串 | 227 | 原生整串入口；也改变 LM 条件组织及停止路径 |

三个入口均为 `stream=True, text_frontend=False`。所有文本从开始就可用，没有人为到达延迟。观测 hook 的 CPU 拷贝、日志会扰动时序，**这些运行不用于首声/实时率性能验收**。

### 结果

以下内容观察来自保存 WAV 的同一个离线 Zipformer，保留原模型与默认解码，不调用 VAD 或 endpoint reset。表中“覆盖”指各段轮廓及结尾可识别，不是逐字正确率通过。

| seed | 入口 | 接受的语音 token | 音频长度 | 离线内容观察 |
|---:|---|---:|---:|---|
| 17 | A | 1174 | 46.96 s | 覆盖各段及诗末，有音近替字/局部缺字 |
| 17 | B | 921 | 36.84 s | 未识别到第 9、11、12 句；第 10 句后音频结束 |
| 17 | C | 545 | 21.80 s | 零散中英输出，未形成正文 |
| 103 | A | 1110 | 44.40 s | 覆盖各段及诗末，有音近替字 |
| 103 | B | 1116 | 44.64 s | 覆盖各段及诗末，有音近替字 |
| 103 | C | 994 | 39.76 s | 零散中英输出，未形成正文 |

六组均正常到达 EOS=6562、无取消；最终 PCM 样本数均为接受 token 数 × 960（24 kHz 下每 token 40 ms）。六组增量 HiFT 离线重放均与当时保存的输出 **逐样本完全相同**。

#### 最早观察到的入口差异

A/B 两路 tokenizer decode 均精确还原完整正文，文本没有被应用丢弃，但 ID 序列从零基索引 59 开始不同，位置是 `莫使金樽空对月。  天生…` 的空白边界。A 把空格与“天”分别编码；B 出现带前导空格的汉字字节分词。

原生 `frontend._extract_text_token_generator` 独立编码每个 delta，即使 B 一次 yield 全文，内部仍逐个 text token 交付。`replace_blank` 在原生中文字符串前处理中会清理这类空格，但 generator 跳过该前处理。

- seed 17：两路前 167 个 raw speech token 相同；首次分叉时均已读取 70 个 text token。
- seed 103：两路前 127 个 raw speech token 相同；首次分叉时均已读取 60 个 text token。
- 两次分叉都发生在文本差异已被读取之后、EOF 之前。A/B 均完整读取全部文本。

这确认了**文本 delta 的边界可以改变语音生成轨迹**，不是只改变传输节奏。它尚不证明空格清理一定解决漏读，也不证明某一种分片恒定更好；seed 103 的 B 是重要反例。

#### 整段缺失不是增量 HiFT 或流式 Flow 的必要结果

seed 17 B 增量/原生 HiFT 两份 WAV 都跳过第 9 句，并在第 10 句后结束。再固定相同 921 个已接受语音 token，仅用原生整段 Flow（`streaming=False, finalize=True`）和原生整段 HiFT，仍得到同样缺段轮廓。

```text
固定 B 的 921 个已接受 speech token
 ├─ 流式 Flow → 保存的 mel 块 ─┬─ 增量 HiFT → 36.84 s PCM
 │                             └─ 原生前缀 HiFT → 36.84 s PCM
 └─ 原生整段 Flow → 整段 mel ───── 原生 HiFT → 36.84 s PCM
```

整段/流式 Flow 的 mel 并不相同（差值 RMS 0.53435），不是复用了同一段声学生成。三条路径都保留了同一缺段模式：识别估计“醒”在 32.56 s、“陈”在 33.32 s，间隔仅 0.76 s；原应夹在两者之间的第 9 句在 A 中约占 4.12 s。最后一个识别字在 36.72 s，音频在 36.84 s 结束，没有额外尾部音频容纳第 11、12 句。

因此调查重点应前移到**文本条件→语音 token 的覆盖与终止行为**。目前尚未独立对照原生静音过滤前后所有 raw token，也没有证明某个模型内部 token 就对应某个字；不能把“读取了全部文本”当成“已读出全部文字”。

#### HiFT 的独立数值差异

真实 GPU FP16 链路推翻了“随机权重 CPU 对照近似一致就足够”的外推。seed 17 B 同 mel 的原生/增量 PCM 长度一致，但 max absolute error=0.73041，差值 RMS=0.01774。差异第一块就存在，此时尚无上下文窗口裁剪或跨块相位 carry；大峰值主要在块内。

对 B 的保存 mel 做分层探针：

| 隔离项 | 最大绝对差 |
|---|---:|
| 原生全前缀 vs 有限窗的新稳定 F0（实际用于声源的 dtype） | **0**，UV 无差异 |
| 同 F0：原生 vs 增量 harmonic source | 0.05213 |
| 同 F0：两种声源经相同 merge | 0.002541 |
| 同原生全前缀 decode，仅换成增量声源 | **0.73033** |
| 同原生声源，仅改用有限窗口 decode | 0.02014 |

主要波形偏差已定位到振荡声源计算，而不是 F0。原生源码使用 FP32 `cumsum`，增量实现使用 FP64 累加再转回原 dtype；细小累加差异会在相位计算中放大。不能把 FP64“更精确”等同于复现原生 CUDA FP32 波形，也不能仅用波形差值直接判定听感或漏词。

后续可独立验证保留低维 F0/相位前缀、只重算必要声源窗口的方案，避免回退到整段神经声码器重算。此次未实施该修改。

### 后续优先级

1. 先对文本入口做受控对照：记录真实 SSE 分片，比较原生中文空白规范化与现状；同时保留连续双流模型状态。禁止把“等整篇文字再播”当成流式修复。
2. 独立修正/验证声源数值路径，继续以真实权重、目标 GPU、FP16、同 mel 作对照；不能再用随机权重 CPU 结果替代。
3. 若规范输入后，原生双流仍反复跳段，则把相同固定文本/到达时间表用于替代模型比较。两轮 C_string 均失败，当前整串入口不是可直接切换的兜底。
4. 再做同卡 Qwen 活跃时的首声/块连续性基准。此次 Qwen 没有生成请求且记录 hook 会影响时序，不能据此宣称达到 <1 s。

### 文件与复现

- [synthesize_ab.py](synthesize_ab.py)：三个入口、精确文本 ID/raw 与 accepted speech token/fill/EOF/EOS 观测、PCM/mel 保存及同 mel HiFT A/B。
- [probe_b.py](probe_b.py)：固定已接受 tokens 的整段声学对照与 HiFT 分层隔离，不再运行语音 LM。
- [transcribe_ab.py](transcribe_ab.py)：现有 Zipformer 的离线 WAV 识别、原生 token 时间估计；`--wave` 分析单文件。
- [summarize_ab.py](summarize_ab.py)：只读工件聚合，无模型推理。
- [results/summary.json](results/summary.json)：两种子汇总。
- `results/seed17/17/{A_delta,B_generator,C_string}/` 与 `results/seed103/103/...`：`trace.json`、`mel.pt`、`emitted.wav`、两路 HiFT WAV、数值对照和转写。
- [seed17/followup_B](results/seed17/followup_B/)：整段 Flow WAV、转写、分层探针和声学差异。
- 各批 `setup.json`、`source_snapshot/` 保存配置、版本 pin、生产源码快照；原始日志在 `results/` 中。

在板上项目根目录运行；先获运行授权、释放 8781 已加载的语音模型，勿与其他 GPU 任务并发。输出目录必须是新目录，失败保留原始证据，不自动重试：

```bash
bash tests/voice_ab/run.sh synthesize_ab.py --output tests/voice_ab/results/recheck --seeds 17 103
bash tests/voice_ab/run.sh transcribe_ab.py tests/voice_ab/results/recheck
bash tests/voice_ab/run.sh probe_b.py tests/voice_ab/results/recheck/17/B_generator tests/voice_ab/results/recheck/followup_B
bash tests/voice_ab/run.sh transcribe_ab.py tests/voice_ab/results/recheck/followup_B/full_flow_native_hift.wav --wave
```

测试只从正式模块导入；正式应用不依赖 `tests/voice_ab`。全部新增脚本与工件集中在本目录，便于以后整体移除。本次未部署实验性修复，网页恢复的是原有实现。
