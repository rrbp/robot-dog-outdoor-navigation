"""Download official pinned voice assets to the Windows mirror before board upload."""

from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import tarfile
from urllib.parse import urlencode

import requests

ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / "downloads/voice"
MODELS = ROOT / "models/voice"
PROXY = "http://127.0.0.1:10809"  # Existing Windows HTTP proxy; this script never starts it.
CV_REPO = "FunAudioLLM/Fun-CosyVoice3-0.5B-2512"
CV_REVISION = "9f9c56f2514700ef79d64fd0afb693e0d672373b"
ASR_NAME = "sherpa-onnx-streaming-zipformer-small-bilingual-zh-en-2023-02-16"
CV_FILES = [
    "cosyvoice3.yaml", "llm.pt", "flow.pt", "hift.pt", "campplus.onnx", "speech_tokenizer_v3.onnx",
    "CosyVoice-BlankEN/config.json", "CosyVoice-BlankEN/generation_config.json",
    "CosyVoice-BlankEN/merges.txt", "CosyVoice-BlankEN/model.safetensors",
    "CosyVoice-BlankEN/tokenizer_config.json", "CosyVoice-BlankEN/vocab.json", "README.md",
]


def download(item):
    url, path = item
    path.parent.mkdir(parents=True, exist_ok=True)
    print("DOWNLOAD", path.name, flush=True)
    session = requests.Session()
    session.trust_env = False
    if url.startswith("https://github.com/"):
        session.proxies = {"http": PROXY, "https": PROXY}
    with session, session.get(url, stream=True, timeout=(20, 180)) as response:
        response.raise_for_status()
        with path.open("wb") as output:
            for block in response.iter_content(chunk_size=1024 * 1024):
                output.write(block)
    print("SAVED", path.name, path.stat().st_size, flush=True)


if __name__ == "__main__":
    jobs = [(f"https://modelscope.cn/api/v1/models/{CV_REPO}/repo?" +
             urlencode({"Revision": CV_REVISION, "FilePath": name}),
             MODELS / "Fun-CosyVoice3-0.5B-2512" / name) for name in CV_FILES]
    release = "https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models"
    archive = CACHE / (ASR_NAME + ".tar.bz2")
    jobs += [(f"{release}/{ASR_NAME}.tar.bz2", archive),
             (f"{release}/silero_vad.onnx", MODELS / "silero_vad.onnx")]
    with ThreadPoolExecutor(max_workers=3) as pool:
        list(pool.map(download, jobs))
    with tarfile.open(archive) as model:
        model.extractall(MODELS, filter="data")
    (ROOT / "patches/voice_models.json").write_text(json.dumps({
        "cosyvoice_model": CV_REPO, "cosyvoice_source": "ModelScope", "cosyvoice_revision": CV_REVISION,
        "cosyvoice_files": CV_FILES, "zipformer": ASR_NAME,
        "downloads": [{"url": url, "path": str(path.relative_to(ROOT)),
                       "bytes": path.stat().st_size} for url, path in jobs],
    }, indent=2) + "\n", encoding="utf8")
