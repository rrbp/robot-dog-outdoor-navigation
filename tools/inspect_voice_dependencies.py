"""Run with env -u onnx_path: imports only, no models, inference or audio streams."""

import importlib
import importlib.metadata
import inspect
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "navigation_agent/src/dog_nav_agent"),
               str(ROOT / "third_party/CosyVoice"),
               str(ROOT / "third_party/CosyVoice/third_party/Matcha-TTS")]

for name in ["torch", "torchaudio", "torchcodec", "onnxruntime", "sherpa_onnx",
             "sounddevice", "soundfile", "soxr", "openai", "httpx",
             "cosyvoice.cli.cosyvoice", "cosyvoice.dataset.processor",
             "cosyvoice.flow.DiT.dit", "cosyvoice.hifigan.hifigan",
             "cosyvoice.hifigan.discriminator", "cosyvoice.tokenizer.tokenizer",
             "matcha.utils.audio", "application.voice.__main__", "application.voice.audio"]:
    module = importlib.import_module(name)
    print("IMPORT", name, module.__file__, flush=True)

for name in ["torch", "torchaudio", "torchcodec", "onnxruntime-gpu", "sherpa-onnx",
             "openai", "transformers", "numpy", "sounddevice", "pyworld"]:
    print("VERSION", name, importlib.metadata.version(name), flush=True)

from cosyvoice.cli.model import CosyVoice3Model
from cosyvoice.llm.llm import CosyVoice3LM
from dog_nav_agent.llm import LLM
from sherpa_onnx import OnlineRecognizer

for function in [LLM.chat_stream, OnlineRecognizer.from_transducer,
                 CosyVoice3Model.tts, CosyVoice3LM.inference_bistream]:
    print("SIGNATURE", function.__qualname__, inspect.signature(function), flush=True)

print("IMPORT_ONLY_OK: no model was instantiated and no audio device was opened", flush=True)
