"""Device-free regression of arecord completion classification."""
import tempfile
import unittest
import wave
from pathlib import Path
from voice_recorder_server import completed_state

class Checks(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.path = Path(self.temp.name)/'test.wav'
        self.write(32)
    def tearDown(self): self.temp.cleanup()
    def write(self, frames):
        with wave.open(str(self.path),'wb') as f:
            f.setnchannels(2);f.setsampwidth(2);f.setframerate(16000)
            f.writeframes(bytes(frames*4))
    def test_user_stop_one(self):
        s=completed_state(self.path,1,'Recording WAVE...\nAborted by signal Interrupt...\n',True)
        self.assertEqual(s['state'],'done');self.assertEqual(s['exitcode'],1)
        self.assertTrue(s['stopped_by_user'])
    def test_no_user_stop_one(self):
        with self.assertRaises(RuntimeError): completed_state(self.path,1,'Aborted by signal Interrupt...',False)
    def test_eio_still_fails(self):
        with self.assertRaisesRegex(RuntimeError,'设备'):
            completed_state(self.path,1,'Aborted by signal Interrupt...\nread error: Input/output error',True)
    def test_empty_wav_fails(self):
        self.write(0)
        with self.assertRaisesRegex(RuntimeError,'没有音频帧'):
            completed_state(self.path,1,'Aborted by signal Interrupt...',True)
    def test_unrelated_one_fails(self):
        with self.assertRaises(RuntimeError): completed_state(self.path,1,'Unknown failure',True)
    def test_overrun_fails(self):
        with self.assertRaisesRegex(RuntimeError,'设备'):
            completed_state(self.path,1,'Aborted by signal Interrupt...\noverrun!!!',True)
if __name__=='__main__':unittest.main()
