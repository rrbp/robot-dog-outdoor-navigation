"""Check the real dual-stream method's FILL-to-EOF KV contract without weights."""

from pathlib import Path
from types import SimpleNamespace
from typing import Generator
import logging
import unittest

import torch

from replay_saved_lm_eof import load_bistream


EVIDENCE = Path(__file__).resolve().parents[2] / "logs/voice_fix_20261114"
BASELINE = EVIDENCE / "before/third_party/CosyVoice/cosyvoice/llm/llm.py"
CANDIDATE = EVIDENCE / "llm_eof_candidate.py"


class CosyVoice3LM:
    speech_token_size = 10
    sos, task_id, fill_token, eos_token = 10, 12, 13, 11
    mix_ratio = [2, 2]
    llm_input_size = 1

    def __init__(self, draws):
        self.speech_embedding = torch.nn.Embedding.from_pretrained(torch.arange(24, dtype=torch.float32)[:, None] + 100)
        embed_tokens = lambda ids: ids[:, :, None].float() + 1000
        self.llm = SimpleNamespace(
            model=SimpleNamespace(model=SimpleNamespace(embed_tokens=embed_tokens)),
            forward_one_step=self.forward,
        )
        self.draws = iter(draws)
        self.chunks = []
        self.prefix = []
        self.llm_decoder = lambda xs: xs

    def forward(self, xs, masks, cache):
        entered = xs[0, :, 0].int().tolist()
        self.chunks.append(entered)
        self.prefix.extend(entered)
        assert masks.shape[-1] == len(self.prefix)
        return xs, [(torch.empty((1, 1, len(self.prefix), 1)),)]

    def sampling_ids(self, scores, history, sampling, ignore_eos=True):
        return next(self.draws) if ignore_eos else self.eos_token

    @torch.inference_mode()
    def inference_bistream(self):
        return Generator


class EofKvContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Pass a bound inference-mode wrapper, as the real loaded LM does.
        live = CosyVoice3LM([]).inference_bistream
        cls.methods = [load_bistream(path, live) for path in (BASELINE, CANDIDATE)]

    def run_pair(self, text_ids, draws):
        calls = []
        for method in self.methods:
            model = CosyVoice3LM(draws)
            text = (torch.tensor([[token]], dtype=torch.int32) for token in text_ids)
            outputs = list(method(
                model, text, torch.tensor([[151646]], dtype=torch.int32), torch.tensor([1]),
                torch.tensor([[5]], dtype=torch.int32), torch.tensor([1]), torch.empty(0)))
            calls.append((model.chunks, outputs))
        return calls

    def test_forced_fill_keeps_only_pending_text_and_task(self):
        (old, old_raw), (new, new_raw) = self.run_pair([41, 42, 43], [3])
        self.assertEqual(old_raw, new_raw)
        self.assertEqual(new_raw, [3])
        self.assertEqual(old[:-1], new[:-1])
        self.assertEqual(new[-2], [103])
        self.assertEqual(old[-1], [103, 1043, 112])
        self.assertEqual(new[-1], [1043, 112])

    def test_sampled_fill_can_have_committed_the_entire_prompt(self):
        (old, old_raw), (new, new_raw) = self.run_pair([41, 42], [CosyVoice3LM.fill_token])
        self.assertEqual(old_raw, new_raw)
        self.assertEqual(old[:-1], new[:-1])
        self.assertEqual(old[-1], new[-2] + [112])
        self.assertEqual(new[-1], [112])

    def test_another_complete_text_group_still_advances_the_cache_once(self):
        (old, old_raw), (new, new_raw) = self.run_pair([41, 42, 43, 44], [3, 4, 6])
        self.assertEqual(old_raw, new_raw)
        self.assertEqual(new_raw, [3, 4, 6])
        self.assertEqual(old[:-1], new[:-1])
        self.assertEqual(new[2], [1043, 1044])
        self.assertEqual(new[-1], [112])

    def test_eof_before_any_fill_keeps_existing_short_input_path(self):
        old, new = self.run_pair([41], [])
        self.assertEqual(old, new)
        self.assertEqual(new[0][0], [110, 152646, 1041, 112])


if __name__ == "__main__":
    unittest.main()
