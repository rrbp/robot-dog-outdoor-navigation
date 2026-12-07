"""Service-only synchronization: PHC discipline persists while PTP egress is gated."""
import os
import errno
import re
import signal
import subprocess
import time
import threading
from pathlib import Path
from sync import ClockSync as RecorderClockSync

# The tighter 100 us checks still control readiness. Gate outgoing PTP for
# a clock discontinuity, such as the NIC writing UTC into the TAI PHC.
PTP_DISCONTINUITY_NS = 1_000_000


class Helper:
    """Root service owns each helper directly, including suspension and exit."""
    def __init__(self, command, log):
        self.file = Path(log).open('w')
        self.process = subprocess.Popen(command, stdout=self.file, stderr=subprocess.STDOUT)

    def alive(self):
        return self.process.poll() is None

    def pause(self):
        if not self.alive():
            return
        self.process.send_signal(signal.SIGSTOP)
        # Wait for the child to stop before nft makes sends fail with EPERM.
        deadline = time.monotonic() + 0.1
        while self.alive() and time.monotonic() < deadline:
            stopped = os.waitid(os.P_PID, self.process.pid, os.WSTOPPED | os.WNOHANG)
            if stopped is not None:
                return
            time.sleep(0.001)

    def stop(self):
        if self.alive():
            self.process.send_signal(signal.SIGCONT)
            self.process.terminate()
            try:
                self.process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.file.close()


class ClockSync(RecorderClockSync):
    def __init__(self, cfg, folder):
        super().__init__(cfg, folder)
        self.gated = None
        self.reason = 'starting'
        self.phc_fd = os.open(cfg['phc'], os.O_RDONLY)
        # Linux dynamic POSIX clock ID, defined by FD_TO_CLOCKID in clock_gettime(3).
        self.clock_id = ((~self.phc_fd) << 3) | 3
        self.last_carrier = False
        self.good_samples = []
        self.gate(True)
        self.monitor_stop = threading.Event()
        self.monitor_error = None
        self.snapshot = dict(ready=False, offset_ns=None, reason='starting')
        self.monitor = threading.Thread(target=self._monitor, daemon=True)

    def gate(self, blocked):
        if blocked == self.gated:
            return
        ptp = self.helpers[0] if self.helpers else None
        if blocked and ptp is not None:
            ptp.pause()
        # Atomic nft transaction: no unrelated firewall tables/chains are touched.
        exists = subprocess.run(['nft', 'list', 'table', 'inet', 'dognav_ptp'],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
        rules = 'delete table inet dognav_ptp\n' if exists else ''
        rules += 'add table inet dognav_ptp\n'
        rules += 'add chain inet dognav_ptp output { type filter hook output priority -10; policy accept; }\n'
        if blocked:
            rules += ('add rule inet dognav_ptp output oifname "' + self.cfg['interface'] +
                      '" udp dport { 319, 320 } drop\n')
        subprocess.run(['nft', '-f', '-'], input=rules, text=True, check=True)
        self.gated = blocked
        if not blocked and ptp is not None and ptp.alive():
            ptp.process.send_signal(signal.SIGCONT)

    def start(self):
        # Reuse recorder config/settings exactly, but remove its bounded MASTER
        # and convergence waits: cable-down is an ordinary persistent state.
        self._start_ptp()
        # Timestamp initialization and management socket setup are finished.
        # Pause PTP while gated so dropped TX cannot repeatedly trigger FAULTY.
        self.helpers[0].pause()
        self.helpers.append(Helper(['phc2sys','-s','CLOCK_REALTIME','-c',self.cfg['phc'],
                                    '-O',str(self.offset),'-R','1','-N','5','-S','0.5','-m','-q'],self.folder/'phc2sys.log'))
        self.monitor.start()

    def _start_ptp(self):
        conf=self.folder/'ptp4l.conf'
        conf.write_text(f'''[global]
domainNumber {self.cfg['ptp_domain']}
ptp_minor_version 0
network_transport UDPv4
delay_mechanism E2E
time_stamping hardware
serverOnly 1
priority1 128
priority2 128
clockClass 248
clockAccuracy 0xfe
offsetScaledLogVariance 0xffff
utc_offset {self.offset}
timeSource 0x50
uds_address {self.socket}
uds_ro_address {self.socket}ro
logging_level 6
''')
        self.helpers.append(Helper(['ptp4l','-i',self.cfg['interface'],'-f',str(conf),'-m','-q'],self.folder/'ptp4l.log'))
        settings=(f'SET GRANDMASTER_SETTINGS_NP clockClass 248 clockAccuracy 0xfe '
                  f'offsetScaledLogVariance 0xffff currentUtcOffset {self.offset} leap61 0 leap59 0 '
                  'currentUtcOffsetValid 1 ptpTimescale 1 timeTraceable 0 frequencyTraceable 0 timeSource 0x50')
        for _ in range(8):
            time.sleep(.5)
            r=subprocess.run(['pmc','-u','-b','0','-i','/run/dognav-time-sync/pmc','-s',self.socket,settings],
                             capture_output=True,text=True,timeout=3)
            if 'RESPONSE MANAGEMENT GRANDMASTER_SETTINGS_NP' in r.stdout:
                (self.folder/'grandmaster_settings.txt').write_text(r.stdout);break
        else:raise RuntimeError('Could not set valid UTC offset in PTP announcements')

    def healthy(self):
        if self.monitor_error is not None:
            raise RuntimeError('PHC monitor failed') from self.monitor_error
        return len(self.helpers) == 2 and all(helper.alive() for helper in self.helpers)

    def phc_status(self):
        return dict(self.snapshot)

    def _monitor(self):
        try:
            while not self.monitor_stop.is_set():
                self.snapshot = self._sample()
                self.monitor_stop.wait(.05)
        except Exception as error:
            self.monitor_error = error
            self.gate(True)

    def _tail(self, name):
        with (self.folder/name).open('rb') as stream:
            stream.seek(0, os.SEEK_END)
            stream.seek(max(0, stream.tell()-4096))
            return stream.read().decode(errors='replace')

    def _log_status(self):
        rows = re.findall(r'\[([\d.]+)\].*?offset\s+(-?\d+)\s+s(\d+)', self._tail('phc2sys.log'))
        ready = len(rows) >= 3 and all(abs(int(row[1])) < 100000 and int(row[2]) >= 2 for row in rows[-3:])
        fresh = bool(rows) and time.monotonic()-float(rows[-1][0]) < 4
        return dict(ready=ready and fresh, offset_ns=int(rows[-1][1]) if rows else None)

    def _carrier(self):
        interface = Path('/sys/class/net')/self.cfg['interface']
        try:
            return (interface/'carrier').read_text().strip() == '1'
        except OSError as error:
            # Linux carrier_show returns EINVAL while netif_running is false.
            # IFF_UP (bit 0) distinguishes administrative down from a real read
            # failure. operstate=down alone also includes an unplugged UP port.
            if error.errno == errno.EINVAL and not (int((interface/'flags').read_text(), 16) & 1):
                return False
            raise

    def _sample(self):
        result = self._log_status()
        carrier = self._carrier()
        readings = []
        for _ in range(5):
            before = time.time_ns()
            phc_ns = time.clock_gettime_ns(self.clock_id)
            after = time.time_ns()
            readings.append((after-before, phc_ns-(before+after)//2-self.offset*1_000_000_000))
        interval, measured = min(readings)
        measurement_uncertainty = interval//2
        accurate = abs(measured) + measurement_uncertainty < 100_000
        now = time.monotonic()
        if not carrier or not self.last_carrier or not accurate or not result['ready']:
            self.good_samples = []
        elif not self.good_samples or now-self.good_samples[-1] >= 1:
            self.good_samples = (self.good_samples + [now])[-3:]
        ready = len(self.good_samples) == 3
        self.last_carrier = carrier
        self.reason = ('waiting_carrier' if not carrier else
                       'phc_converging' if not ready else 'phc_ready')
        # Hold an already-open transport through a short precision excursion.
        # The readiness flag above still blocks launch until the PHC recovers.
        discontinuity = abs(measured) >= PTP_DISCONTINUITY_NS
        self.gate(not carrier or discontinuity or (self.gated and not ready))
        states = re.findall(r'port 1 .* to ([A-Z_]+) ', self._tail('ptp4l.log'))
        result.update(ptp_port=states[-1] if states else 'initializing', ready=ready, carrier=carrier, measured_offset_ns=measured,
                      measurement_uncertainty_ns=measurement_uncertainty,
                      ptp_egress_blocked=self.gated, reason=self.reason)
        return result

    def stop(self):
        self.monitor_stop.set()
        if self.monitor.is_alive():
            self.monitor.join(timeout=5)
        self.gate(True)
        try:
            super().stop()
        finally:
            os.close(self.phc_fd)
            # Leave the owned gate blocking until the next successful startup.
