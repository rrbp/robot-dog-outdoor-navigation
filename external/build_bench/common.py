import json
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent

def save_json(path, obj):
    path = Path(path)
    temp = path.with_suffix(path.suffix + '.tmp')
    with temp.open('w',encoding='utf-8') as f:
        json.dump(obj, f, indent=2, ensure_ascii=False, allow_nan=False)
        f.write('\n')
        f.flush()
        os.fsync(f.fileno())
    temp.replace(path)
    if hasattr(os,'O_DIRECTORY'):
        fd=os.open(path.parent,os.O_RDONLY|os.O_DIRECTORY)
        try:os.fsync(fd)
        finally:os.close(fd)

class Helper:
    def __init__(self, command, log):
        self.command = command
        self.log = Path(log)
        self.file = self.log.open('w')
        self.process = subprocess.Popen(
            ['sudo', '-n', sys.executable, str(ROOT/'privileged.py'), *command],
            stdin=subprocess.PIPE, stdout=self.file, stderr=subprocess.STDOUT)

    def alive(self):
        return self.process.poll() is None

    def stop(self):
        if self.process.stdin:
            self.process.stdin.close()
        try:
            self.process.wait(timeout=15)
        finally:
            self.file.close()

def event(file, kind, **fields):
    file.write(json.dumps(dict(time_ns=time.time_ns(), monotonic_ns=time.monotonic_ns(),
                              event=kind, **fields), ensure_ascii=False)+'\n')
    file.flush()
