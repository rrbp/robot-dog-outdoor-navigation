"""Native CosyVoice3 text-generator input and streaming mono PCM output."""

from contextlib import closing, nullcontext
from inspect import Parameter, signature
from pathlib import Path
import logging
import sys


PROMPT_TEXT = "You are a helpful assistant.<|endofprompt|>希望你以后能够做的比我还好呦。"
SPEAKER_ID = "official_zero_shot"


def load(config):
    source_dir = Path(config["source_dir"])
    model_dir = Path(config["model_dir"]).resolve()
    sys.path[:0] = [str(source_dir), str(source_dir / "third_party" / "Matcha-TTS")]
    from cosyvoice.cli.cosyvoice import AutoModel

    model = AutoModel(model_dir=str(model_dir), load_trt=False, load_vllm=False, fp16=True)
    model.add_zero_shot_spk(PROMPT_TEXT, str(source_dir / "asset" / "zero_shot_prompt.wav"), SPEAKER_ID)
    logging.info("VOICE_TTS fp16=%s load_trt=False load_vllm=False", model.model.fp16)
    from .speech_runtime import SpeechRuntime
    try:
        model.voice_runtime = SpeechRuntime(model)
    except BaseException:
        logging.exception("VOICE runtime construction failed; discarding model")
        raise
    return model


def synthesize(model, text_generator, cancel_event, *, reply_text_complete=None):
    """The input generator must return when cancel_event is set."""
    if cancel_event.is_set():
        return
    runtime = getattr(model, "voice_runtime", None)
    inference = model.inference_zero_shot
    optional = {}
    if reply_text_complete is not None:
        # The web adapter consumes this event. Upstream CosyVoice and legacy
        # adapters may forward arbitrary kwargs to the native acoustic model.
        try:
            parameter = signature(inference).parameters.get("reply_text_complete")
        except (TypeError, ValueError):
            parameter = None
        if parameter is not None and parameter.kind in (Parameter.POSITIONAL_OR_KEYWORD, Parameter.KEYWORD_ONLY):
            optional["reply_text_complete"] = reply_text_complete
    with runtime.synthesis() if runtime is not None else nullcontext():
        chunks = inference(
            text_generator, "", "", zero_shot_spk_id=SPEAKER_ID, stream=True,
            text_frontend=False, cancel_event=cancel_event, **optional,
        )
        with closing(chunks):
            for chunk in chunks:
                if cancel_event.is_set():
                    break
                yield chunk["tts_speech"].detach().float().numpy()[0]



def warmup(model, cancel_event):
    """Drain the real streaming path silently before readiness.

    Call synchronously on the inference executor, after installing the normal
    hop/Flow configuration and before attaching per-turn diagnostics. On session
    cancellation set cancel_event and await this call; native generator cleanup
    joins its producer. PCM is discarded and never reaches playback/history.
    Returns False on cancellation, True only after normal stream exhaustion.
    """
    if cancel_event.is_set():
        return False
    stream = synthesize(model, (text for text in ("你好，语音服务正在准备。",)), cancel_event)
    with closing(stream):
        for _pcm in stream:
            if cancel_event.is_set():
                return False
    return not cancel_event.is_set()


def close(model):
    runtime = getattr(model, "voice_runtime", None)
    if runtime is not None:
        runtime.close()
