"""Silero admits continuous audio; native Paraformer normally ends the utterance."""

import numpy as np


RATE = 16000
WINDOW = 512
THRESHOLD = 0.6
EXIT_THRESHOLD = THRESHOLD - 0.15  # Silero's usual start/exit hysteresis.
PRE_ROLL = int(0.32 * RATE)
MIN_SPEECH = int(0.25 * RATE)
VAD_SILENCE = int(0.60 * RATE)
ASR_SILENCE_S = 1.2


class SileroSpeech:
    def __init__(self, model_file):
        import onnxruntime as ort

        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.model = ort.InferenceSession(str(model_file), sess_options=options, providers=["CPUExecutionProvider"])
        self.reset()

    def reset(self):
        self.h = np.zeros((2, 1, 64), dtype=np.float32)
        self.c = np.zeros_like(self.h)
        self.tail = np.empty(0, dtype=np.float32)
        self.speaking = False
        self.speech_samples = self.quiet_samples = 0

    def accept(self, samples):
        samples = np.concatenate((self.tail, samples))
        end = len(samples) // WINDOW * WINDOW
        started = False
        for i in range(0, end, WINDOW):
            x = samples[i:i + WINDOW].reshape(1, WINDOW)
            prob, self.h, self.c = self.model.run(["prob", "new_h", "new_c"], {"x": x, "h": self.h, "c": self.c})
            p = prob.item()
            self.quiet_samples = self.quiet_samples + WINDOW if p < EXIT_THRESHOLD else 0
            if self.speaking:
                if self.quiet_samples >= VAD_SILENCE:
                    self.speaking = False
                    self.speech_samples = 0
            else:
                self.speech_samples = self.speech_samples + WINDOW if p > THRESHOLD else 0
                if self.speech_samples >= MIN_SPEECH:
                    self.speaking = started = True
        self.tail = samples[end:]
        return started


class GatedASR:
    def __init__(self, asr, vad):
        self.asr, self.vad = asr, vad
        self.reset()

    def reset(self):
        self.asr.reset()
        self.vad.reset()
        self.close()

    def close(self):
        self.open = False
        self.pre_roll = np.empty(0, dtype=np.float32)

    def accept(self, pcm, vad_pcm):
        onset = self.vad.accept(vad_pcm)
        if not self.open:
            if not onset:
                self.pre_roll = np.concatenate((self.pre_roll, pcm))[-PRE_ROLL:]
                return "", False, onset, None
            self.open = True
            pcm = np.concatenate((self.pre_roll, pcm))
            self.pre_roll = np.empty(0, dtype=np.float32)

        text, final = self.asr.accept(pcm, RATE)
        if final:
            if not self.vad.speaking:
                self.asr.reset()
                self.close()
            return text, True, onset, "paraformer"
        return text, False, onset, None
