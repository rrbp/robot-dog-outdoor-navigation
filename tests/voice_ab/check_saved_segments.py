"""No-model checks for archived replay planning, causal EOF and playback timing."""

import unittest
from pathlib import Path

from replay_saved_segments import LOWER_TARGET, partition, playback, read_fixture, wait_until


SESSION = (Path(__file__).resolve().parents[2] / "logs/voice_eos_followup_20261114/diagnostics" /
           "085d1ae7399f49668a168485e9c516ae")


class ReplayChecks(unittest.TestCase):
    def test_four_archived_pairs_preserve_exact_deltas_and_ids(self):
        reference = None
        for turn in (3, 4, 6, 8):
            with self.subTest(turn=turn):
                fixture = read_fixture(SESSION / f"turn_{turn:04d}")
                continuous = partition(fixture, False, LOWER_TARGET)
                segments = partition(fixture, True, LOWER_TARGET)
                self.assertEqual(len(fixture["deltas"]), 202)
                self.assertEqual(len(fixture["ids"]), 213)
                self.assertEqual(len(fixture["text"]), 236)
                if reference is None:
                    reference = (fixture["text"], fixture["ids"])
                self.assertEqual(reference, (fixture["text"], fixture["ids"]))
                self.assertEqual([(s["id_start"], s["id_stop"]) for s in segments],
                                 [(0, 73), (73, 138), (138, 213)])
                self.assertEqual([len(s["text"]) for s in segments], [79, 74, 83])
                for s in segments[:-1]:
                    self.assertTrue(s["text"].endswith("。"))
                    self.assertLess(s["last_delta_arrival_ns"], s["eof_ns"])
                    following = fixture["deltas"][s["delta_stop"]]
                    self.assertEqual(s["eof_ns"], following["arrival_ns"])
                for s in segments[1:]:
                    self.assertTrue(s["text"].startswith("  \n"))
                self.assertEqual(continuous[0]["delta_stop"], 202)
                self.assertEqual(segments[-1]["delta_stop"], 202)
                self.assertEqual(fixture["deltas"][-1]["ids"], [])
                self.assertLess(segments[-1]["last_delta_arrival_ns"], segments[-1]["eof_ns"])
                self.assertEqual(segments[-1]["eof_ns"], fixture["eof_ns"])

    def test_after_punctuation_wait_for_next_token_but_preserve_empty_deltas(self):
        fixture = {
            "deltas": [
                {"text": "甲。", "ids": [1, 2], "id_start": 0, "arrival_ns": 100},
                {"text": "", "ids": [], "id_start": 2, "arrival_ns": 200},
                {"text": "乙。", "ids": [3, 2], "id_start": 2, "arrival_ns": 300},
                {"text": "", "ids": [], "id_start": 4, "arrival_ns": 400},
            ],
            "eof_ns": 500, "ids": [1, 2, 3, 2], "text": "甲。乙。",
        }
        a, b = partition(fixture, True, 1)
        self.assertEqual((a["delta_stop"], a["eof_ns"]), (1, 300))
        self.assertEqual((b["delta_start"], b["delta_stop"], b["eof_ns"]), (1, 4, 500))

    def test_no_cut_inside_a_tokenized_delta(self):
        fixture = {"deltas": [{"text": "甲。乙", "ids": [1, 2, 3], "id_start": 0, "arrival_ns": 100},
                              {"text": "。", "ids": [2], "id_start": 3, "arrival_ns": 200}],
                   "eof_ns": 300, "ids": [1, 2, 3, 2], "text": "甲。乙。"}
        s, = partition(fixture, True, 1)
        self.assertEqual(s["id_stop"], 4)
        self.assertEqual(s["eof_ns"], 300)

    def test_wait_uses_absolute_deadline_with_no_backlog_sleep(self):
        timestamp = 200
        waits = []

        def fake_clock():
            return timestamp

        def fake_wait(seconds):
            nonlocal timestamp
            waits.append(seconds)
            # An artificially short wake-up exercises the deadline loop.
            timestamp += min(round(seconds * 1e9), 60)

        wait_until(300, fake_clock, fake_wait)
        self.assertEqual(waits, [1e-7, 4e-8])
        wait_until(250, fake_clock, fake_wait)
        self.assertEqual(len(waits), 2)

    def test_playback_buffers_and_ignores_empty_pcm(self):
        rows = playback([
            {"ready_ns": 100_000_000, "samples": 4000},
            {"ready_ns": 200_000_000, "samples": 2000},
            {"ready_ns": 600_000_000, "samples": 0},
            {"ready_ns": 900_000_000, "samples": 1000},
        ], 10_000)
        self.assertEqual([r["underrun_ns"] for r in rows], [0, 0, 0, 200_000_000])
        self.assertEqual([r["queued_audio_ns"] for r in rows], [0, 300_000_000, None, 0])
        self.assertEqual([r["ideal_play_start_ns"] for r in rows],
                         [100_000_000, 500_000_000, None, 900_000_000])


if __name__ == "__main__":
    unittest.main()
