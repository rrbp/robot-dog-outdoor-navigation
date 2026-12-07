"""Run patched native tts() against fake tokens, not the models or voice service."""

from pathlib import Path
import sys
import threading
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "voice_web"))
import check_tts_chunks as fake


BASELINE = None
EARLY_HOLD = (25, 25, 50, 75, 100)
LONGER_HOLD = (25, 25, 25, 50, 50, 75, 100)
PROMPT_IDS = 87


def native_for(schedule, count):
    native = fake.model()
    native.stream_hop_schedule = schedule

    def llm_job(text, prompt_text, prompt_tokens, embedding, key, cancel):
        native.tts_speech_token_dict[key] = list(range(count))
        native.llm_end_dict[key] = True

    native.llm_job = llm_job
    return native


class HopScheduleChecks(unittest.TestCase):
    def test_aligned_boundaries_and_lookahead(self):
        for schedule, stops in [
            (BASELINE, [38, 88, 188, 288, 388]),
            (EARLY_HOLD, [38, 63, 113, 188, 288, 388]),
            (LONGER_HOLD, [38, 63, 88, 138, 188, 263, 363]),
        ]:
            with self.subTest(schedule=schedule):
                final_ids = 450
                native = native_for(schedule, final_ids)
                expected = [(start, stop + 3, False) for start, stop in zip([0] + stops, stops)]
                expected.append((stops[-1], final_ids, True))
                for _ in range(2):
                    native.calls.clear()
                    list(native.tts(stream=True, flow_prompt_speech_token=fake.Tokens(PROMPT_IDS)))
                    self.assertEqual(native.calls, expected)
                    self.assertTrue(all((PROMPT_IDS + stop) % 25 == 0 for stop in stops))
                    self.assertEqual(native.stream_hop_schedule, schedule)
                    self.assertEqual(native.tts_speech_token_dict, {})
                    self.assertEqual(native.llm_end_dict, {})
                    self.assertEqual(native.hift_cache_dict, {})

    def test_final_flush_before_any_aligned_chunk(self):
        native = native_for(EARLY_HOLD, 40)
        list(native.tts(stream=True, flow_prompt_speech_token=fake.Tokens(PROMPT_IDS)))
        self.assertEqual(native.calls, [(0, 40, True)])

    def test_cancel_and_restart(self):
        native = native_for(EARLY_HOLD, 300)
        cancel = threading.Event()
        chunks = native.tts(stream=True, cancel_event=cancel, flow_prompt_speech_token=fake.Tokens(PROMPT_IDS))
        next(chunks)
        next(chunks)
        cancel.set()
        self.assertEqual(list(chunks), [])
        self.assertEqual(native.calls, [(0, 41, False), (38, 66, False)])
        self.assertEqual(native.tts_speech_token_dict, {})
        self.assertEqual(native.llm_end_dict, {})
        self.assertEqual(native.hift_cache_dict, {})
        native.calls.clear()
        list(native.tts(stream=True, flow_prompt_speech_token=fake.Tokens(PROMPT_IDS)))
        self.assertEqual(native.calls[:2], [(0, 41, False), (38, 66, False)])

    def test_nonstream_does_not_use_schedule(self):
        native = native_for(EARLY_HOLD, 100)
        list(native.tts(stream=False, flow_prompt_speech_token=fake.Tokens(PROMPT_IDS)))
        self.assertEqual(native.calls, [(0, 100, True)])


if __name__ == "__main__":
    fake.SOURCE = Path(sys.argv.pop(1))
    unittest.main(verbosity=2)
