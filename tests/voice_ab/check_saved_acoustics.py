"""CPU-only checks for replay ordering and the frozen acoustic conditions."""

from types import SimpleNamespace
import unittest

import numpy as np
import torch

from replay_saved_acoustics import render_stream
from probe_b import render_full_flow


class TinyAcoustics:
    def __init__(self):
        self.device = torch.device("cpu")
        self.fp16 = False
        self.hift = SimpleNamespace(inference_stream=self.hift_stream, inference=self.hift_full)
        self.flow = SimpleNamespace(token_mel_ratio=2, inference=self.flow_full)
        self.hift_cache_dict = {}
        self.stream_calls = []
        self.hift_final = []

    def hift_stream(self, speech_feat, cache, finalize):
        self.hift_final.append(finalize)
        samples = speech_feat[:, 0, :]
        past = 0 if cache is None else cache["speech_offset"]
        return samples, {"speech_offset": past + samples.shape[-1]}

    def hift_full(self, speech_feat, finalize):
        self.hift_final.append(finalize)
        return speech_feat[:, 0, :], None

    def flow_full(self, **kwargs):
        self.full_call = kwargs
        return kwargs["token"].float().repeat_interleave(2, dim=1)[:, None], None

    def token2wav(self, token, prompt_token, prompt_feat, embedding, token_offset, uuid, stream, finalize):
        self.stream_calls.append((token.tolist()[0], token_offset, stream, finalize, prompt_token, prompt_feat, embedding))
        # Toy decoder keeps two frames per token; nonfinal prefixes include one lookahead token.
        end = token.shape[1] - int(not finalize)
        mel = token[:, token_offset:end].float().repeat_interleave(2, dim=1)[:, None]
        pcm, cache = self.hift.inference_stream(speech_feat=mel, cache=self.hift_cache_dict[uuid], finalize=finalize)
        self.hift_cache_dict[uuid] = cache
        return pcm


class SavedAcousticReplay(unittest.TestCase):
    def setUp(self):
        self.native = TinyAcoustics()
        self.speaker = {
            "flow_prompt_speech_token": torch.tensor([[18, 19]], dtype=torch.int32),
            "prompt_speech_feat": torch.tensor([[[7.0], [8.0]]]),
            "flow_embedding": torch.tensor([[0.25]]),
        }

    def test_archived_prefix_span_order_and_cond(self):
        tokens = torch.tensor([[4, 6, 8, 9]], dtype=torch.int32)
        blocks = [
            {"block_index": 0, "input_tokens": 2, "token_offset": 0, "finalize": False, "samples": 2, "sample_offset": 0},
            {"block_index": 1, "input_tokens": 4, "token_offset": 1, "finalize": False, "samples": 4, "sample_offset": 2},
            {"block_index": 2, "input_tokens": 4, "token_offset": 3, "finalize": True, "samples": 2, "sample_offset": 6},
        ]
        original = self.native.hift.inference_stream
        mel, wav, obtained = render_stream(self.native, self.speaker, tokens, blocks)
        expected = [4, 4, 6, 6, 8, 8, 9, 9]
        self.assertEqual(mel[0, 0].tolist(), expected)
        np.testing.assert_array_equal(wav, np.asarray(expected, dtype=np.float32))
        self.assertEqual([call[:4] for call in self.native.stream_calls],
                         [([4, 6], 0, True, False), ([4, 6, 8, 9], 1, True, False), ([4, 6, 8, 9], 3, False, True)])
        for call in self.native.stream_calls:
            for actual, original_cond in zip(call[4:], self.speaker.values(), strict=True):
                self.assertIs(actual, original_cond)
        self.assertEqual([block["new_mel_frames"] for block in obtained], [2, 4, 2])
        self.assertEqual(self.native.hift.inference_stream, original)
        self.assertEqual(self.native.hift_cache_dict, {})

    def test_full_flow_keeps_ids_speaker_and_finalize(self):
        mel, samples = render_full_flow(self.native, self.speaker, [4, 6, 8, 9])
        call = self.native.full_call
        self.assertEqual(call["token"].tolist(), [[4, 6, 8, 9]])
        self.assertEqual(call["token_len"].tolist(), [4])
        self.assertEqual(call["prompt_token_len"].tolist(), [2])
        self.assertEqual(call["prompt_feat_len"].tolist(), [2])
        for key, original_cond in zip(("prompt_token", "prompt_feat", "embedding"), self.speaker.values(), strict=True):
            self.assertIs(call[key], original_cond)
        self.assertFalse(call["streaming"])
        self.assertTrue(call["finalize"])
        self.assertEqual(self.native.hift_final, [True])
        self.assertTrue(torch.equal(samples, mel[:, 0, :]))


if __name__ == "__main__":
    unittest.main()
