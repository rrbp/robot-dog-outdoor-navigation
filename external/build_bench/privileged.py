"""Run one helper; stop its process group when the recorder's pipe closes."""
import os
import signal
import subprocess
import sys
import threading

p = subprocess.Popen(sys.argv[1:], start_new_session=True)

def stop(*_):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)

def lifeline():
    sys.stdin.buffer.read(1)
    stop()

signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
threading.Thread(target=lifeline, daemon=True).start()
sys.exit(p.wait())
