"""Rebuild recorded clock mappings; never modify source CSVs or measurements."""
import csv
from collections import deque
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

PROJECT = Path('/home/zhaolab/outdoor_navigation')
DATA_ROOT = Path('/home/zhaolab/Data/benchmark_data')
OUTPUT = PROJECT / 'tests/output/recording_timing'
DATASETS = {
    'lite3_480s': '20261105_105228_966340_lite3_remote_20261105_025222_140066',
    'lite3_300s': '20261105_104314_691780_lite3_remote_20261105_024236_284700',
}


def main():
    reports = []
    details = []
    for name, directory in DATASETS.items():
        dataset = DATA_ROOT / directory
        manifest = json.loads((dataset / 'manifest.json').read_text())
        quality = json.loads((dataset / 'quality.json').read_text())
        with (dataset / 'imu.csv').open() as handle:
            rows = list(csv.DictReader(handle))
        ticks = np.array([int(row['extended_ms']) for row in rows], dtype=np.int64)
        valid = np.array([row['mapping_valid'] == '1' for row in rows])
        host_mono = np.array([int(row['host_rx_mono_ns']) for row in rows], dtype=np.int64)
        host_wall = np.array([int(row['host_rx_utc_ns']) for row in rows], dtype=np.int64)
        wall_offset = host_wall - host_mono
        epoch = int(wall_offset[0])
        stamps = np.zeros(len(rows), dtype=np.int64)
        stamps[valid] = [int(row['mapped_utc_ns']) for row in rows if row['mapping_valid'] == '1']
        if name == 'lite3_300s':
            # Use acquisition estimates with their contemporaneous wall-clock offset.
            stamps[valid] += epoch - wall_offset[valid]
        indices = np.flatnonzero(~valid)
        blocks = np.split(indices, np.flatnonzero(np.diff(indices) != 1) + 1)
        details.append(f'\n## {name}\n\nSource: {dataset.as_posix()}\n')
        details.append(f"Requested {manifest['requested_duration_seconds']} s; manifest "
                       f"state={manifest['state']}, mode={manifest['mode']}; saved quality "
                       f"status={quality['status']}. RGB/depth "
                       f"{quality['streams']['rgb']['frames']}/"
                       f"{quality['streams']['depth']['frames']}, actual PCAP data packets "
                       f"{quality['lidar']['packets']['2368']}, source IMU {len(rows)}. "
                       f"Original common UTC coverage {quality['common_coverage']['seconds']} s; "
                       'this is not a reason to crop saved source tails. Both captures have '
                       'two missing LiDAR sequence values; unrecorded packets cannot be recovered.')
        details.append('Source PCAP volumes in numeric order: ' + ', '.join(
            f'{path.name} ({path.stat().st_size} bytes)' for path in
            sorted((dataset / 'lidar').glob('packets.pcap*'),
                   key=lambda path: int(path.name[12:] or 0))) + '.')
        gyro = np.array([[float(row[f'g{axis}_raw']) for axis in 'xyz'] for row in rows])
        seconds = (ticks - ticks[0]) * .001
        yaw = np.unwrap(np.deg2rad([float(row['yaw_raw']) for row in rows]))
        details.append(f'Gyro unit evidence: unwrapped yaw change {yaw[-1] - yaw[0]:.9f} rad, '
                       f'integral of raw gz {np.trapz(gyro[:, 2], seconds):.9f}. '
                       'Use raw gyro in rad/s despite recorder SDK-declared deg/s; acceleration '
                       'is m/s². First 2 s / 10 s gyro vector RMS: '
                       f'{np.sqrt(np.mean(np.sum(gyro[seconds < 2] ** 2, axis=1))):.6f} / '
                       f'{np.sqrt(np.mean(np.sum(gyro[seconds < 10] ** 2, axis=1))):.6f} rad/s. '
                       'The 480 s capture starts moving during its third second; its offline '
                       'initialization must use the observed initial stationary interval.')
        for block in blocks:
            left, right = int(block[0]) - 1, int(block[-1]) + 1
            # Interpolate the clock transform, not gyro/acceleration measurements.
            # Equal recorded device ticks keep equal reconstructed timestamps.
            stamps[block] = stamps[left] + np.rint(
                (ticks[block] - ticks[left]) *
                ((int(stamps[right]) - int(stamps[left])) / (ticks[right] - ticks[left]))
            ).astype(np.int64)
            details.append(f"seq {rows[left + 1]['seq']}–{rows[right - 1]['seq']}: "
                           f"{len(block)} rows; anchors {stamps[left]} / {stamps[right]} ns")
        folder = OUTPUT / name
        folder.mkdir(parents=True, exist_ok=True)
        with (folder / 'imu_timing.csv').open('w', newline='') as handle:
            writer = csv.writer(handle)
            writer.writerow(['row_index', 'timestamp_ns', 'source_mapping_valid'])
            writer.writerows((index, int(stamp), int(valid[index]))
                             for index, stamp in enumerate(stamps))
        delta = np.diff(stamps)
        reports.append(f"| {name} | {len(rows)} | {len(indices)} | "
                       f"{int((delta < 0).sum())} | {int((delta == 0).sum())} | "
                       f"{delta.max() / 1e6:.6f} |")
        if name == 'lite3_300s':
            for stream in ['rgb', 'depth']:
                with (dataset / f'{stream}.csv').open() as handle:
                    camera = list(csv.DictReader(handle))
                camera_stamps = np.array([
                    int(row['global_us']) * 1000 - int(row['receive_ns']) +
                    int(row['receive_monotonic_ns']) + epoch for row in camera
                ], dtype=np.int64)
                with (folder / f'{stream}_timing.csv').open('w', newline='') as handle:
                    writer = csv.writer(handle)
                    writer.writerow(['row_index', 'timestamp_ns'])
                    writer.writerows(enumerate(camera_stamps))
                details.append(f'{stream}: {len(camera)} frames; corrected range '
                               f'{camera_stamps[0]}–{camera_stamps[-1]} ns; '
                               f'interval {np.diff(camera_stamps).min()}–'
                               f'{np.diff(camera_stamps).max()} ns.')

            # Read the recorder's existing offline parser; these functions never open devices.
            sys.dont_write_bytecode = True
            sys.path.insert(0, '/home/zhaolab/Code/build_bench')
            from lidar import PcapReader, ethernet, jt128
            packet_times, receive_times, sequences, offsets = [], [], [], []
            increments = deque(maxlen=1000)
            segments = []
            offset = 0
            packet_counts = {}
            for path in sorted((dataset / 'lidar').glob('packets.pcap*'),
                               key=lambda path: int(path.name[12:] or 0)):
                reader = PcapReader(path)
                for receive_ns, packet, truncated in reader.read():
                    port, address, payload = ethernet(packet)
                    packet_counts[port] = packet_counts.get(port, 0) + 1
                    if port != 2368:
                        continue
                    sequence, raw_us = jt128(payload)
                    source_ns = (raw_us - 37_000_000) * 1000
                    if not packet_times:
                        segments.append((0, sequence, 0))
                    else:
                        step = source_ns - packet_times[-1]
                        if abs(step) > 20_000_000:
                            # Packet sequence/order stays continuous across the two clock steps.
                            # Restore the neighboring measured packet interval; keep all firing offsets.
                            expected_step = int(np.median(increments))
                            offset += expected_step - step
                            segments.append((len(packet_times), sequence, offset))
                            details.append(f'LiDAR boundary packet index {len(packet_times)}, '
                                           f'seq {sequence}: source step {step} ns, '
                                           f'nearby median {expected_step} ns, cumulative '
                                           f'offset {offset} ns; preceding seq {sequences[-1]}.')
                        else:
                            increments.append(step)
                    packet_times.append(source_ns)
                    receive_times.append(receive_ns)
                    sequences.append(sequence)
                    offsets.append(offset)
                details.append(f'{path.name}: final incomplete-record flag {reader.truncated}.')
                reader.close()
            with (folder / 'lidar_timing_segments.csv').open('w', newline='') as handle:
                writer = csv.writer(handle)
                writer.writerow(['row_index_start', 'seq_start', 'offset_ns'])
                writer.writerows(segments)
            packet_times = np.array(packet_times, dtype=np.int64)
            receive_times = np.array(receive_times, dtype=np.int64)
            corrected = packet_times + np.array(offsets, dtype=np.int64)
            capture_epoch = np.r_[0, np.cumsum(np.diff(receive_times) < 0)]
            imu_epoch = np.r_[0, np.cumsum(np.abs(np.diff(wall_offset)) > 10_000_000)]
            corrected_receive = np.empty(len(receive_times), dtype=np.int64)
            for section in np.unique(capture_epoch):
                selected = capture_epoch == section
                wall = host_wall[imu_epoch == section]
                shift = wall_offset[imu_epoch == section]
                correction = shift[0] + np.rint(np.interp(
                    receive_times[selected] - wall[0], wall - wall[0], shift - shift[0]
                )).astype(np.int64)
                corrected_receive[selected] = receive_times[selected] - correction + epoch
            latency = (corrected_receive - corrected) / 1e6
            details.append(f'LiDAR packets {len(packet_times)}, expected decoded points '
                           f'{len(packet_times) * 256}; corrected packet range '
                           f'{corrected[0]}–{corrected[-1]} ns; negative packet steps '
                           f'{int((np.diff(corrected) < 0).sum())}; packet counts {packet_counts}. '
                           f'Corrected receive minus source time min/median/p99/max ms: '
                           f'{np.percentile(latency, [0, 50, 99, 100]).tolist()}.')

            # Independent diagnostic: device tick -> low-latency robot anchors ->
            # recorded NTP-style dog/host midpoint pairs. This does not alter the sidecar.
            dog = np.array([int(row['dog_rx_mono_ns']) for row in rows], dtype=np.int64)
            starts = np.r_[0, np.flatnonzero(np.diff(ticks // 250)) + 1]
            ends = np.r_[starts[1:], len(rows)]
            chosen = np.array([left + np.argmin(dog[left:right] - ticks[left:right] * 1_000_000)
                               for left, right in zip(starts, ends)])
            tick_ns = (ticks - ticks[0]) * 1_000_000
            fit = np.polyfit(tick_ns[chosen], dog[chosen] - dog[0], 1)
            estimated_dog = dog[0] + np.rint(np.polyval(fit, tick_ns)).astype(np.int64)
            with (dataset / 'imu_clock.csv').open() as handle:
                probes = [row for row in csv.DictReader(handle)
                          if row['accepted'] == '1' and row['session'] == rows[0]['session']]
            dog_anchor = np.array([(int(row['dog_t2_mono_ns']) + int(row['dog_t3_mono_ns'])) // 2
                                   for row in probes], dtype=np.int64)
            host_anchor = np.array([(int(row['host_t1_mono_ns']) + int(row['host_t4_mono_ns'])) // 2
                                    for row in probes], dtype=np.int64)
            probe_host = host_anchor[0] + np.rint(np.interp(
                estimated_dog - dog_anchor[0], dog_anchor - dog_anchor[0],
                host_anchor - host_anchor[0])).astype(np.int64)
            difference_ms = (stamps - epoch - probe_host) / 1e6
            details.append(f'Continuous-clock epoch constant: {epoch} ns. Independent '
                           f'four-timestamp-probe comparison for reconstructed IMU rows '
                           f'min/median/p99/max ms: '
                           f'{np.percentile(difference_ms[~valid], [0, 50, 99, 100]).tolist()}. '
                           'These residuals compare clock estimators, not ground truth acquisition times.')
    (OUTPUT / 'REPORT.md').write_text(
        '# Saved recording timing\n\n'
        f'Generator: tests/rebuild_recording_timing.py; SHA256 '
        f'{hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}.\n\n'
        'Original captures and sensor values are read-only. Each sidecar row corresponds '
        'to the same zero-based source CSV row; timestamp_ns is integer nanoseconds on '
        'the declared replay clock. '
        'The 480 s recording retains every valid original IMU timestamp and all original '
        'camera/LiDAR timestamps. Only invalid IMU clock mappings are reconstructed '
        'between adjacent valid clock anchors using the saved device counter. '
        'No sensor values or extra samples are interpolated. Equal ticks stay equal.\n\n'
        '| Dataset | IMU rows | Reconstructed times | Backwards steps | Equal steps | Largest step ms |\n'
        '|---|---:|---:|---:|---:|---:|\n' + '\n'.join(reports) + '\n\n' +
        '\n\n'.join(details) + '\n\n'
        'For 300 s, all sidecars use continuous host-monotonic replay time anchored to '
        'the initial UTC epoch, not the original post-step UTC. The camera acquisition '
        'time is global_us*1000 minus its contemporaneous receive wall-minus-monotonic '
        'offset plus the initial epoch. Valid IMU acquisition estimates receive the same '
        'clock conversion; invalid mappings use their two valid neighbors and original '
        'device tick. The actual host step is -653200223 ns. LiDAR source-calendar steps '
        'are independently unwrapped at exact source packet ordinals; the final offset '
        '653282000 ns differs from the host step by 81777 ns. The neighboring packet '
        'interval is quantized to microseconds. This is a recoverable replay timeline, '
        'not a measured cross-sensor synchronization calibration.\n\n'
        'LiDAR segment offsets must be applied to every corresponding decoded point '
        'timestamp, preserving official block/laser firing offsets, then scan headers '
        'must be recomputed. Do not search overlapping original UTC intervals. The '
        'official UDP1.4 parser writes packet_index*per_points_num in block/channel order; '
        'driver/hesai_lidar_sdk.hpp compacts packets in order. Current decoder has default '
        'echo filter 0, FOV -1/-1 and remake flag false. Before ordinal/256 association, '
        'the converter must establish all decoded frame counts are multiples of 256 and '
        'the total is 1349168*256=345387008. Source PCAPs and decoded arrays stay unchanged; '
        'corrections apply to the derived bag and corrected scan index.\n\n'
        'The 480 s reconstruction agrees with nearby valid mappings within approximately '
        '1.081 ms in the independently inspected ±5 s windows. This is mapping consistency, '
        'not measured acquisition accuracy. Around the long gap the 11 recorded bidirectional '
        'clock probes were accepted, with RTT 0.174–0.782 ms. The physical camera-to-body '
        'extrinsics remain unaccepted; old indoor calibration evidence is not new-data accuracy.\n',
        encoding='utf-8')
    with (OUTPUT / 'REPORT.md').open('a', encoding='utf-8') as handle:
        handle.write(
            '\n## Conversion contract and retained evidence\n\n'
            '| Dataset | Inclusive start ns | Exclusive end ns | Full expected decoded points |\n'
            '|---|---:|---:|---:|\n'
            '| lite3_300s | 1793846636000000000 | 1793846938000000000 | 345387008 |\n'
            '| lite3_480s | 1793847187000000000 | 1793847669000000000 | 552488960 |\n\n'
            'Both complete classic-PCAP audits found no truncated record at any volume end. '
            'All five 24-byte PCAP headers equal '
            '`d4c3b2a10200040000000000000000000000040001000000`. '
            'Concatenation retains the first global header and skips the next volumes’ '
            '24-byte headers; records stay in numeric volume order. PCAP record integrity '
            'does not imply that the first/last rotating scan is a complete revolution.\n\n'
            'All calibration files are identical between these two captures. camera.json '
            'SHA256 is `79a5786af98f13b4060fec479bd4eb15a56741b51ea4705e9ebfed2abbbe34f5`; '
            'lidar_angles.csv SHA256 is '
            '`ac4c88a06f6a7c7acb8f50d36445a8ab0a4e00c715dc5e7d455f531cbf198ad3`. '
            'The official SDK firetime file at '
            '`third_party/hesai_sdk/correction/firetime_correction/JT128_Firetime Correction File.csv` '
            'has SHA256 `ffaa1d2c6bd2f6f2cfaf2011020a4db755b83fa7344ac28951246e4efbf8ce5d`. '
            'Each dataset supplies the actual 640×480 RGB/depth intrinsics and factory '
            'depth→RGB transform; depth_scale_mm=1.0. Joint extrinsics remain uncalibrated.\n\n'
            'The SDK fault-signature audit found two ordinary 1100-byte JT128 packets '
            'in the 480 s PCAP with valid `eeff0104` headers but accidental `cddc` bytes '
            'at payload offset 21. Source packet indices/sequences: 1488532/4605461 and '
            '1559631/4676560. The unconditional SOME/IP-offset fault guard discards them. '
            'Their adjacent source UTC microseconds are '
            '`1793847518891436, 1793847518891659, 1793847518891882` and '
            '`1793847534741474, 1793847534741696, 1793847534741920`; '
            'neighboring sequences are consecutive and have the same valid protocol header. '
            'The affected decoder output has corresponding missing packet groups in frames '
            '3308/3466 and total 552488448 points, 512 below the complete-source expectation. '
            'The corrected decoder must retain both ordinary data packets and reach '
            '552488960 points. The 300 s source has zero such fault-signature candidates. '
            'These two SDK-dropped recorded packets are separate from each capture’s two '
            'unrecorded sequence values.\n\n'
            'Retain this report, the generator, five sidecar CSVs, the original captures, '
            'current decoder patch/provenance and final conversion manifests. Intermediate '
            'console logs and duplicate timing reconstructions are unnecessary.\n')


if __name__ == '__main__':
    main()
