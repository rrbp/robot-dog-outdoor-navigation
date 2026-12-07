"""Check the actual PortAudio callback with queued PCM and a fake output device."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from application.voice.audio import Playback


class VolumeChecks(unittest.TestCase):
    def test_gain_changes_already_queued_pcm_and_mutes_without_dropping_time(self):
        with patch('application.voice.audio.sd.OutputStream') as device:
            rendered=[]
            p=Playback('fake',16000,2,320,on_render=lambda *args:rendered.append(args))
            token=p.begin(16000)
            source=np.full(320*6,.5,dtype=np.float32)
            p.write(token,source,last=True)
            clock=SimpleNamespace(currentTime=0.,outputBufferDacTime=0.)
            def render():
                output=np.empty((320,2),dtype=np.float32)
                p._render(output,320,clock,False)
                p.check()
                return output
            np.testing.assert_allclose(render(),.5)
            p.set_volume(.4)
            ramp=render()
            self.assertAlmostEqual(float(ramp[0,0]),.5)
            self.assertAlmostEqual(float(ramp[-1,0]),.2)
            np.testing.assert_allclose(render(),.2)
            p.set_volume(0)
            self.assertEqual(float(render()[-1,0]),0.)
            np.testing.assert_array_equal(render(),0.)
            p.set_volume(1)
            self.assertEqual(float(render()[-1,0]),.5)
            self.assertEqual(sum(x[1] for x in rendered),320*6)
            self.assertFalse(p.queued(token))
            np.testing.assert_array_equal(source,.5)
            device.assert_called_once()

    def test_invalid_gain_does_not_change_playback(self):
        with patch('application.voice.audio.sd.OutputStream'):
            p=Playback('fake',16000,2,320)
            for value in (-.1,1.1,float('nan'),float('inf'),True,'0'):
                with self.assertRaises(ValueError):p.set_volume(value)
            self.assertEqual(p.volume,1.)


if __name__=='__main__':unittest.main()
