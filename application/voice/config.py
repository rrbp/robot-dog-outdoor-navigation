"""Edit device formats here after enumerating the actual XVF3800 firmware."""

from pathlib import Path

from application.web_console.model_runtime import MODEL_NAME

ROOT = Path(__file__).resolve().parents[2]
ASR_MODEL = ROOT / "models/voice/sherpa-onnx-streaming-paraformer-bilingual-zh-en"
VAD_MODEL = ROOT / "models/voice/silero_vad.onnx"
TTS = {
    "source_dir": ROOT / "third_party/CosyVoice",
    "model_dir": ROOT / "models/voice/Fun-CosyVoice3-0.5B-2512",
}
QWEN_URL = "http://127.0.0.1:8000/v1"
QWEN_MODEL = MODEL_NAME
SYSTEM_PROMPT = (
    "你叫小浙，是浙江大学校园导航系统的智能助手。你可以陪人聊天、解释知识、计算、翻译、写作和整理计划。"
    "直接完成用户的日常请求，用适合朗读的自然语言回答，翻译按要求使用目标语言。"
    "这个入口只有聊天功能，没有导航工具，不知道机器人的实时位置或状态，不能执行或声称执行运动。"
    "用户需要导航时，请说明要使用已有导航工作台。"
)

# These are an explicit 16 kHz / two-channel USB profile, not device auto-detection.
INPUT_DEVICE = "reSpeaker"
INPUT_RATE = 16000
INPUT_CHANNELS = 2
# Both recognizers use the post-processed output. On this device the dedicated
# right ASR beam transcribed speaker playback; left retained near-end/barge-in.
INPUT_CHANNEL = 0
VAD_CHANNEL = 0
OUTPUT_DEVICE = "reSpeaker"
OUTPUT_RATE = 16000
OUTPUT_CHANNELS = 2
BLOCK_SECONDS = 0.02
