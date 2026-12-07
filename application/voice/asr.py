"""Native streaming Paraformer INT8 and independent Silero speech-start detection."""

from pathlib import Path
import logging

import numpy as np
import sherpa_onnx

SAMPLE_RATE = 16000


class StreamingASR:
    def __init__(self, model_dir, *, trailing_silence_s=0.7, max_utterance_s=20.0):
        model_dir = Path(model_dir)
        self.recognizer = sherpa_onnx.OnlineRecognizer.from_paraformer(
            tokens=str(model_dir / "tokens.txt"),
            encoder=str(model_dir / "encoder.int8.onnx"),
            decoder=str(model_dir / "decoder.int8.onnx"),
            sample_rate=SAMPLE_RATE,
            num_threads=2,
            provider="cpu",
            decoding_method="greedy_search",
            enable_endpoint_detection=True,
            rule1_min_trailing_silence=1.6,
            rule2_min_trailing_silence=trailing_silence_s,
            rule3_min_utterance_length=max_utterance_s,
        )
        logging.info("VOICE_ASR Paraformer INT8 provider=cpu threads=2 decoding=greedy_search sample_rate=%s trailing_silence_s=%s model_dir=%s", SAMPLE_RATE, trailing_silence_s, model_dir)
        self.reset()

    def reset(self):
        self.stream = self.recognizer.create_stream()
        self.sample_rate = SAMPLE_RATE

    def accept(self, samples, sample_rate):
        self.sample_rate = sample_rate
        self.stream.accept_waveform(sample_rate, samples)
        while self.recognizer.is_ready(self.stream):
            self.recognizer.decode_stream(self.stream)
            if self.recognizer.is_endpoint(self.stream):
                text = self.recognizer.get_result(self.stream)
                self.recognizer.reset(self.stream)  # Keeps queued audio.
                return text, True
        return self.recognizer.get_result(self.stream), False

    def finish(self):
        # Same tail padding as upstream online-decode-files.py to complete the last chunk.
        self.stream.accept_waveform(
            self.sample_rate, np.zeros(int(0.66 * self.sample_rate), dtype=np.float32)
        )
        self.stream.input_finished()
        while self.recognizer.is_ready(self.stream):
            self.recognizer.decode_stream(self.stream)
        return self.recognizer.get_result(self.stream), True


class SpeechStart:
    def __init__(self, model_file):
        config = sherpa_onnx.VadModelConfig()
        config.silero_vad.model = str(model_file)
        config.sample_rate = SAMPLE_RATE
        self.vad = sherpa_onnx.VoiceActivityDetector(config, buffer_size_in_seconds=60)
        self.window_size = config.silero_vad.window_size
        self.reset()

    def reset(self):
        self.vad.reset()
        self.tail = np.empty(0, dtype=np.float32)
        self.speaking = False

    def accept(self, samples):
        samples = np.concatenate((self.tail, samples))
        end = len(samples) // self.window_size * self.window_size
        started = False
        for i in range(0, end, self.window_size):
            self.vad.accept_waveform(samples[i:i + self.window_size])
            speaking = self.vad.is_speech_detected()
            started |= speaking and not self.speaking
            self.speaking = speaking
            while not self.vad.empty():
                self.vad.pop()  # Segments are not used to filter the ASR input.
        self.tail = samples[end:].copy()
        return started
