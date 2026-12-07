"""Replot the saved XVF3800 chapter 4–8 measurements without opening audio devices."""

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter, ScalarFormatter
import numpy as np
from scipy.io import wavfile
from scipy.signal import correlate, correlation_lags, welch


LAB = Path(__file__).resolve().parent
RUNS = LAB / "runs"
OUT = RUNS / "ch04_08_visual_review"
IO = RUNS / "IO_zglimq86"
SILENCE = RUNS / "CH_silence_2kzt8tf3"
FILTERS = RUNS / "CH_filters_lme33tst"
AGC = RUNS / "CH_agc_tk81ptb0"
EMPHASIS = RUNS / "CH_emphasis_vq0o526n"
FS = 16_000
BLUE, ORANGE, GREEN, PURPLE, GREY = "#176ca3", "#c45228", "#20815d", "#7d4bae", "#687785"
COLORS = (BLUE, ORANGE, GREEN, PURPLE)
plt.rcParams.update({"font.family": ["Microsoft YaHei", "Noto Sans CJK SC", "DejaVu Sans"],
                      "font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                      "axes.axisbelow": True, "axes.grid": True, "grid.alpha": 0.2})


def pcm(path):
    fs, x = wavfile.read(path)
    assert fs == FS and x.dtype == np.int16
    return x


def report(directory):
    return json.loads((directory / "report.json").read_text(encoding="utf-8"))


def db(power, floor=1e-15):
    return 10 * np.log10(np.maximum(power, floor))


def envelope(ax, x, t0=0, color=BLUE, label=None):
    # Use minima/maxima, not decimation, so short peaks still reach the display.
    step = 80
    block = x[:len(x) // step * step].reshape(-1, step)
    t = t0 + (np.arange(len(block)) * step + step / 2) / FS
    ax.fill_between(t, block.min(axis=1), block.max(axis=1), color=color,
                    linewidth=0, alpha=0.8, label=label)


def save(fig, name):
    fig.savefig(OUT / name, dpi=165, facecolor="white")
    plt.close(fig)


def reference():
    fig, grid = plt.subplots(3, 2, figsize=(11.2, 7.6), layout="constrained")
    fig.suptitle("第 4 篇｜参考增益、四麦余量与数字静音", fontsize=16)
    ref = pcm(IO / "ref.wav").astype(float) / 32768
    for j, (label, color) in enumerate((("增益前参考 (4,0)", GREY), ("增益后参考 (12,0) · 1.5×", BLUE))):
        ax = grid[0, j]
        envelope(ax, ref[24_000:76_800, j], 1.5, color)
        ax.set(title=label + " · 同一弱宽带探针", ylim=(-0.085, 0.085), ylabel="归一化幅度", xlabel="录制时间 (s)")

    result = report(SILENCE)
    rails_by_gain = {}
    for j, label in enumerate(("original", "calibrated")):
        ax = grid[1, j]
        x0 = pcm(SILENCE / f"{label}.wav")[13*FS:round(27.5*FS), 0]
        x = x0.astype(float) / 32768
        envelope(ax, x, 13, [ORANGE, BLUE][j])
        rails = np.flatnonzero((x0 == 32767) | (x0 == -32768))
        near_rail = int(np.count_nonzero(np.abs(x) >= 0.99))
        ax.scatter(13+rails/FS, x[rails], c="#ae3429", s=17, zorder=4)
        ax.axhline(1, lw=0.8, color=GREY, ls="--")
        ax.axhline(-1, lw=0.8, color=GREY, ls="--")
        gain = result[label]['settings']['AUDIO_MGR_REF_GAIN']
        ax.set(title=f"正常播报 · REF {gain} · 触轨 {len(rails)} / 近满幅 {near_rail}",
               ylabel="归一化幅度", xlabel="录制时间 (s)", ylim=(-1.10, 1.10), xlim=(13, 27.5))
        rails_by_gain[gain] = dict(exact_rails=len(rails), abs_at_least_99pct=near_rail, sample_count=len(x))

    io = report(IO)['results']
    ceiling = io[0]['noise']['peak_dbfs'][1]
    levels = [ceiling, *[x['noise']['peak_dbfs'][0] for x in io[1:]]]
    ax = grid[2, 0]
    ax.scatter(range(5), levels, c=[BLUE]+[GREEN]*4, s=38, zorder=5)
    for j, y in enumerate(levels):
        ax.annotate(f"{y:.1f}", (j, y), xytext=(0, 8), textcoords="offset points", ha="center")
    ax.axhline(ceiling-6, color=ORANGE, ls="--", lw=1, label="增益后参考 − 6 dB")
    ax.set(title="同一弱宽带探针 · 四麦峰值余量", ylim=(-38, -19), ylabel="峰值 (dBFS)",
           xticks=range(5), xticklabels=["参考", "麦0", "麦1", "麦2", "麦3"])
    ax.legend(loc="lower left", fontsize=8)

    ax = grid[2, 1]
    s = pcm(SILENCE / "calibrated.wav")[2*FS:12*FS, 0]
    ax.plot(2 + np.arange(10), np.max(np.abs(s.astype(int).reshape(10, FS)), axis=1), "o-", color=BLUE)
    ax.set(title=f"数字静音区 · {np.count_nonzero(s):,} 个非零样点 / {s.size:,}",
           ylim=(-1, 2), yticks=[-1, 0, 1, 2], xlabel="1 s 窗起点 (s)", ylabel="窗口最大值 (PCM16 码)")
    save(fig, "04_reference.png")
    return rails_by_gain


def correlation():
    fig, ax = plt.subplots(3, 1, figsize=(9.8, 7.25), layout="constrained")
    fig.suptitle("第 5 篇｜在稳定激励段估计四麦的相对延迟", fontsize=16)
    window, hop = FS//2, FS//4
    starts = np.arange(round(1.5*FS), round(4.8*FS)-window+1, hop)
    t = (starts+window/2)/FS
    lags = correlation_lags(window, window)
    keep = np.abs(lags) <= 320
    lags = lags[keep]
    rows = []
    for mic, c in enumerate(COLORS):
        x = pcm(IO / f"mic{mic}.wav").astype(float)
        corr = []
        for begin in starts:
            a, b = (x[begin:begin+window] - x[begin:begin+window].mean(axis=0)).T
            corr.append(np.abs(correlate(a, b, method="fft")[keep]) / (np.linalg.norm(a)*np.linalg.norm(b)))
        corr = np.asarray(corr)
        delays = lags[corr.argmax(axis=1)]
        line = ["-", "--", "-", "--"][mic]
        ax[0].plot(t, delays, line, color=c, linewidth=2, label=f"麦{mic}")
        ax[1].plot(lags, corr.mean(axis=0), line, color=c, label=f"麦{mic}")
        ax[2].plot(t, corr.max(axis=1)/corr.mean(axis=1), line, color=c, label=f"麦{mic}")
        rows.append(dict(mic=mic, delay_samples=delays.tolist(), abs_peak=float(corr.mean(axis=0).max())))
    ax[0].axhspan(0, 40, color=GREEN, alpha=0.07)
    ax[0].axhline(40, color=GREY, ls="--", lw=0.9)
    ax[0].set(title="滑窗延迟（麦晚于参考为正）", ylim=(0, 45), ylabel="延迟 (samples)", xlabel="窗口中心 (s)")
    ax[0].legend(ncol=4, loc="lower right")
    ax[1].set(title="平均绝对归一化相关 · 横轴已换成真实滞后", xlim=(-80, 120),
              ylabel="|相关|", xlabel="真实滞后 (samples)")
    ax[1].axvline(0, color=GREY, lw=0.9)
    ax[2].set(title="峰值 / 窗内平均绝对相关（本图口径）", ylabel="峰均比", xlabel="窗口中心 (s)")
    save(fig, "05_correlation.png")
    return rows


def filters():
    fig, ax = plt.subplots(4, 2, figsize=(10.8, 8.1), layout="constrained", sharex="col", sharey="col")
    fig.suptitle("第 6 篇｜四麦 AEC 系数：早期主峰与频率响应", fontsize=16)
    for mic, c in enumerate(COLORS):
        h = np.fromfile(FILTERS / f"after.bin.f0.m{mic}", dtype="<f4")
        f = np.fft.rfftfreq(len(h), 1/FS)
        H = db(np.abs(np.fft.rfft(h)) ** 2)
        peak = np.argmax(np.abs(h))
        ax[mic, 0].plot(np.arange(201), h[:201], lw=1.2, c=c)
        ax[mic, 0].plot(peak, h[peak], "o", c=c, ms=4)
        ax[mic, 0].set(title=f"麦{mic} · 主峰 {peak} samples", ylabel="系数", xlim=(0, 200))
        ax[mic, 1].plot(f, H, lw=0.85, c=c)
        ax[mic, 1].axhline(0, color=GREY, lw=0.9, ls="--")
        ax[mic, 1].set(title=f"峰 {H.max():+.1f} dB @ {f[H.argmax()]:.0f} Hz", ylabel="幅频响应 (dB)",
                       xlim=(0, 8_000), ylim=(-55, 16))
    ax[-1, 0].set_xlabel("时间 (samples，16 kHz)")
    ax[-1, 1].set_xlabel("频率 (Hz)")
    save(fig, "06_filter.png")


def agc():
    fig, ax = plt.subplots(4, 1, figsize=(10.4, 9.4), layout="constrained",
                           height_ratios=(1.25, 0.8, 1, 1))
    fig.suptitle("第 7 篇｜增益仍在爬升，弱声没有碰到上限", fontsize=16)
    asr = json.loads((AGC / "asr_ch7.json").read_text(encoding="utf-8"))['cases']
    mapping = {"normal": ("正常声 / 上限 64", GREY), "weak_candidate": ("弱声 A / 上限 128", ORANGE),
               "weak": ("弱声 B / 上限 64", BLUE)}
    traces = report(AGC)
    for name, (label, c) in mapping.items():
        a = traces[name]
        start_s = asr[name]['alignment']['found_s']
        t, g = np.array([(r['s']-start_s, r['gain']) for r in a['gain_trace']]).T
        ax[0].plot(t, 20*np.log10(g), label=label, c=c, lw=1.7)
    ax[0].set(xlabel="相对近端声音到达原始麦的时间 (s)", ylabel="当前 AGC 增益 (dB)", ylim=(0, 46))
    for maximum, c in ((64, BLUE), (128, ORANGE)):
        g = 20*np.log10(maximum)
        ax[0].axhline(g, color=c, ls="--", lw=0.85, alpha=0.7)
        ax[0].text(0.03, g+0.3, f"上限 {maximum}×", transform=ax[0].get_yaxis_transform(), color=c)
    ratio = ax[0].secondary_yaxis("right", functions=(lambda a: 10**(a/20), lambda a: 20*np.log10(np.maximum(a, 1e-12))))
    ratio.set_yticks([1, 2, 4, 8, 16, 32, 64, 128])
    ratio.yaxis.set_major_formatter(ScalarFormatter())
    ratio.set_ylabel("线性倍率 (×)")
    ax[0].legend(loc="center left", fontsize=9)
    for a, name in zip(ax[1:], ("normal", "weak_candidate", "weak")):
        label, c = mapping[name]
        start = round(asr[name]['alignment']['found_s']*FS)
        x = pcm(AGC/f"{name}.wav")[start:start+round(12.5*FS), 0].astype(float)/32768
        envelope(a, x, color=c)
        y = 0.075 if name == "normal" else 0.01
        a.set(title=label+" · 自由波束原电平", ylabel="归一化幅度",
              ylim=(-y, y), xlim=(0, 12.5), xlabel="相对原始麦对齐点 (s)")
    save(fig, "07_agc.png")


def emphasis():
    fig, ax = plt.subplots(2, 1, figsize=(10.4, 6.7), layout="constrained")
    fig.suptitle("第 8 篇｜同一语料的参考频谱与预加重对照", fontsize=16)
    wave = pcm(EMPHASIS/"1_mode1.wav").astype(float)/32768
    source = pcm(EMPHASIS/"1_mode1_submitted.wav").astype(float)/32768
    a, b = wave[4*FS:15*FS, 1], source[4*FS:15*FS, 0]
    corr = correlate(a, b, method="fft")
    lag = int(correlation_lags(a.size, b.size)[np.argmax(corr)])
    f, p = welch(source[4*FS-lag:15*FS-lag, 0], fs=FS, nperseg=1024)
    _, _, ref = np.loadtxt(EMPHASIS/"1_mode1_psd.csv", delimiter=",", skiprows=1).T
    ax[0].plot(f, db(p), lw=2.8, c=GREY, label="原始送播 PCM（时间已对齐）")
    ax[0].plot(f, db(ref), lw=1.1, ls="--", c=BLUE, label="设备同步参考抽头 (5,0)")
    ax[0].set(title="参考的高频衰减在送入设备前已存在", ylabel="PSD (dBFS/Hz)", ylim=(-125, -35))
    spectra = []
    for i, mode in enumerate((1, 0, 0, 1), start=1):
        _, residual, _ = np.loadtxt(EMPHASIS/f"{i}_mode{mode}_psd.csv", delimiter=",", skiprows=1).T
        ax[1].plot(f, db(residual), color=BLUE if mode else ORANGE, label=f"第 {i} 组 · 模式 {mode}",
                   lw=1.3, ls="-" if i in (1, 2) else "--", alpha=0.82)
        spectra.append(float(f[np.argmax(residual)]))
    ax[1].set(title="单麦核心 AEC 残差 · 四轮热机谱接近重合", ylabel="PSD (dBFS/Hz)", ylim=(-140, -55))
    for a in ax:
        a.set(xscale="log", xlim=(50, 8000), xticks=[50, 100, 200, 500, 1000, 2000, 4000, 8000], xlabel="频率 (Hz)")
        a.xaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
        a.axvspan(6500, 7800, color=PURPLE, alpha=0.09)
        a.legend(loc="lower left", ncol=2, fontsize=8)
    save(fig, "08_emphasis.png")
    return dict(alignment_samples=lag, residual_peak_Hz=spectra)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    rails = reference()
    delays = correlation()
    filters()
    agc()
    spectrum = emphasis()
    (OUT/"metrics.json").write_text(json.dumps(dict(reference=rails, delays=delays, spectrum=spectrum), indent=2)+"\n", encoding="utf-8")
    print(OUT)
