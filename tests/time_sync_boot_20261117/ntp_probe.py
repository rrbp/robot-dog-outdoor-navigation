"""Read-only NTP observations; never set a clock or change a service."""
import argparse
import concurrent.futures
import datetime
import json
import math
from pathlib import Path
import socket
import statistics
import struct
import subprocess
import time

SERVERS = ["ntp.aliyun.com", "time1.cloud.tencent.com", "ntp.ntsc.ac.cn",
           "time.cloudflare.com", "82.64.230.205"]
NTP_EPOCH = 2208988800


def ntp_time(data):
    sec, fraction = struct.unpack("!II", data)
    return sec - NTP_EPOCH + fraction / 2**32


def observe(host, round_index):
    row = dict(host=host, round=round_index, queried_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
    try:
        addresses = list(dict.fromkeys(x[4][0] for x in socket.getaddrinfo(host, 123, socket.AF_INET, socket.SOCK_DGRAM)))
        ip = addresses[round_index % len(addresses)]
        row.update(addresses=addresses, ip=ip)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.settimeout(1.5)
            sock.connect((ip, 123))
            packet = bytearray(48)
            packet[0] = (4 << 3) | 3
            t1 = time.time()
            ntp = t1 + NTP_EPOCH
            packet[40:48] = struct.pack("!II", int(ntp), int((ntp % 1) * 2**32))
            mono1 = time.monotonic_ns()
            sock.send(packet)
            response = sock.recv(1024)
            mono4 = time.monotonic_ns()
            t4 = time.time()
        if len(response) < 48:
            raise ValueError(f"short NTP response: {len(response)}")
        if response[24:32] != packet[40:48]:
            raise ValueError("NTP originate timestamp does not match this query")
        mode, leap, version = response[0] & 7, response[0] >> 6, (response[0] >> 3) & 7
        stratum = response[1]
        row.update(mode=mode, leap=leap, version=version, stratum=stratum,
                   reference_id=response[12:16].hex())
        if mode != 4 or leap == 3 or not 1 <= stratum <= 15:
            raise ValueError(f"unusable NTP source mode={mode} leap={leap} stratum={stratum} reference={response[12:16]!r}")
        t2, t3 = ntp_time(response[32:40]), ntp_time(response[40:48])
        row.update(ok=True, offset_ms=((t2-t1)+(t3-t4))*500,
                   delay_ms=((t4-t1)-(t3-t2))*1000,
                   monotonic_rtt_ms=(mono4-mono1)/1e6,
                   server_processing_ms=(t3-t2)*1000,
                   root_delay_ms=struct.unpack("!i", response[4:8])[0]/65536*1000,
                   root_dispersion_ms=struct.unpack("!I", response[8:12])[0]/65536*1000)
    except Exception as exc:
        row.update(ok=False, error=f"{type(exc).__name__}: {exc}")
    return row


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--rounds", type=int, default=5)
    parser.add_argument("--interval", type=float, default=12.)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    before = subprocess.run(["timedatectl", "timesync-status"], capture_output=True, text=True)
    (args.output/"timesync_before.txt").write_text(before.stdout+before.stderr)
    rows = []
    start = time.monotonic()
    for index in range(args.rounds):
        wait = start+index*args.interval-time.monotonic()
        if wait > 0:
            time.sleep(wait)
        with concurrent.futures.ThreadPoolExecutor(max_workers=len(SERVERS)) as pool:
            batch = list(pool.map(lambda host: observe(host, index), SERVERS))
        rows.extend(batch)
        (args.output/"samples.json").write_text(json.dumps(rows, indent=2))
        print(json.dumps(dict(round=index, results=[{k:r.get(k) for k in ("host","ip","ok","offset_ms","delay_ms","error")} for r in batch])), flush=True)
    summaries = []
    for host in SERVERS:
        all_rows = [r for r in rows if r["host"] == host]
        valid = [r for r in all_rows if r["ok"]]
        summary = dict(host=host, responses=len(valid), attempted=len(all_rows), addresses=sorted({r.get("ip", "") for r in all_rows}))
        if valid:
            offsets = [r["offset_ms"] for r in valid]
            delays = [r["delay_ms"] for r in valid]
            summary.update(delay_min_ms=min(delays), delay_median_ms=statistics.median(delays), delay_max_ms=max(delays),
                           offset_median_ms=statistics.median(offsets), offset_min_ms=min(offsets), offset_max_ms=max(offsets),
                           offset_sample_std_ms=statistics.stdev(offsets) if len(offsets)>1 else None,
                           sequential_offset_rms_delta_ms=math.sqrt(statistics.mean((b-a)**2 for a,b in zip(offsets,offsets[1:]))) if len(offsets)>1 else None)
        summaries.append(summary)
    report = dict(read_only=True, note="Offsets are relative to the currently slewing host clock. Jitter statistics are these five observations, not chrony long-term estimates.",
                  elapsed_monotonic_s=time.monotonic()-start, servers=summaries)
    (args.output/"summary.json").write_text(json.dumps(report, indent=2))
    after = subprocess.run(["timedatectl", "timesync-status"], capture_output=True, text=True)
    (args.output/"timesync_after.txt").write_text(after.stdout+after.stderr)
    print(json.dumps(report, indent=2), flush=True)


if __name__ == "__main__":
    main()
