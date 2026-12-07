"""Continuous PortAudio streams and generation-scoped PCM playback."""

from collections import deque
from contextlib import contextmanager
from threading import Lock
from time import monotonic_ns

import numpy as np
import sounddevice as sd
from soxr import ResampleStream

from .asr import SAMPLE_RATE


@contextmanager
def Mic(device, sample_rate, channels, channel, blocksize, latency="low"):
    """Select one zero-based channel, or retain all channels when channel=None."""
    resampler = ResampleStream(sample_rate, SAMPLE_RATE, channels if channel is None else 1)
    with sd.InputStream(device=device, samplerate=sample_rate, channels=channels,
                        blocksize=blocksize, dtype="float32", latency=latency) as stream:
        def read():
            frames, overflowed = stream.read(blocksize)
            if overflowed:
                raise RuntimeError("PortAudio microphone input overflowed")
            selected = frames if channel is None else frames[:, channel]
            return resampler.resample_chunk(np.ascontiguousarray(selected))

        yield read


class Playback:
    """One serialized PCM producer per token; cancellation may run concurrently."""

    def __init__(self, device, sample_rate, channels, blocksize, on_render=None, latency="low"):
        self.sample_rate = sample_rate
        self.token = None
        self.pending = deque()
        self.lock = Lock()
        self.error = None
        self.volume = self.render_volume = 1.0
        self.on_render = on_render
        self.on_output = None
        self.last_callback_ns = None
        self.last_callback_clock = None
        self.stream = sd.OutputStream(
            device=device, samplerate=sample_rate, channels=channels,
            blocksize=blocksize, dtype="float32", latency=latency, callback=self._render,
        )

    def __enter__(self):
        self.stream.__enter__()
        return self

    def __exit__(self, *exc):
        self.stream.__exit__(*exc)
        if exc[0] is None:
            self.check()

    def check(self):
        if self.error is not None:
            raise self.error

    def set_volume(self, value):
        if type(value) not in (int, float) or not 0 <= value <= 1:
            raise ValueError("播放音量应在 0 到 1 之间")
        with self.lock:
            self.volume = float(value)

    def begin(self, source_rate):
        self.check()
        token = ResampleStream(source_rate, self.sample_rate, 1)
        with self.lock:
            old = self.pending
            self.token, self.pending = token, deque()
        old.clear()
        return token

    def cancel(self):
        """Drop queued PCM; audio already handed to PortAudio cannot be recalled."""
        with self.lock:
            old = self.pending
            self.token, self.pending = None, deque()
        old.clear()

    def write(self, token, samples, *, last=False):
        self.check()
        if token is not self.token:
            return
        samples = token.resample_chunk(samples, last=last)
        with self.lock:
            if token is self.token and samples.size:
                self.pending.append(samples)

    def finish(self, token):
        self.write(token, np.empty(0, dtype=np.float32), last=True)

    def queued(self, token):
        with self.lock:
            return token is self.token and bool(self.pending)

    def _render(self, out, frames, time, status):
        try:
            now = monotonic_ns()
            python_gap_ms = None if self.last_callback_ns is None else (now - self.last_callback_ns) / 1e6
            native_gap_ms = None if self.last_callback_clock is None else (time.currentTime - self.last_callback_clock) * 1000
            self.last_callback_ns, self.last_callback_clock = now, time.currentTime
            out.fill(0)  # Device still requires a buffer when there is nothing to play.
            if status:
                raise RuntimeError(f"PortAudio output: {status}; callback_gap_ms={python_gap_ms}; native_gap_ms={native_gap_ms}")
            pos = 0
            with self.lock:
                token = self.token
                while pos < frames and self.pending:
                    samples = self.pending[0]
                    n = min(frames - pos, len(samples))
                    out[pos:pos + n] = samples[:n, None]
                    pos += n
                    if n == len(samples):
                        self.pending.popleft()
                    else:
                        self.pending[0] = samples[n:]
                # Apply gain at the device callback, including PCM already queued.
                # Ramp one buffer on changes to avoid a discontinuity/click.
                if self.volume != self.render_volume:
                    out *= np.linspace(self.render_volume, self.volume, frames, dtype=np.float32)[:, None]
                    self.render_volume = self.volume
                elif self.volume != 1.0:
                    out *= self.volume
            if self.on_output is not None:
                scheduled = now / 1e9 + time.outputBufferDacTime - time.currentTime
                self.on_output(scheduled, out[:, 0].astype("<f4", copy=False).tobytes())
            if self.on_render is not None:
                self.on_render(token, pos, frames, time.outputBufferDacTime, time.currentTime)
        except Exception as exc:
            self.error = exc
            raise sd.CallbackAbort from exc
