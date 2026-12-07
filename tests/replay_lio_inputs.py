"""Recorded UDP -> live Hesai SDK, plus causal IMU clock conversion; no point-cloud bag.

The sender only targets loopback. PCAP payload order and timestamps are not repaired.
Separate processes prevent a blocked IMU DDS publish from throttling the LiDAR source.
"""
import csv
import heapq
from itertools import chain
import json
import multiprocessing as mp
import os
from pathlib import Path
import signal
import socket
import sys
import time

RECORDER = Path("/home/zhaolab/Code/build_bench")
sys.path.insert(0, str(RECORDER))


def lidar_packets(dataset, lidar_ip):
    from lidar import PcapReader, ethernet

    paths = sorted((dataset / "lidar").glob("packets.pcap*"),
                   key=lambda p: int(p.name.removeprefix("packets.pcap") or "0"))
    for path in paths:
        reader = PcapReader(path)
        try:
            for received_ns, frame, truncated in reader.read():
                packet = ethernet(frame)
                # Same measurement UDP stream as live_lidar.cpp; never replay PTP.
                if packet is not None and packet[0] == 2368 and packet[1] == lidar_ip:
                    yield received_ns, packet[2], truncated
            if reader.truncated:
                raise EOFError(f"Incomplete PCAP record: {path}")
        finally:
            reader.close()


def csv_events(path, time_field, kind, epoch_offset=0):
    with path.open(newline="") as source:
        for row in csv.DictReader(source):
            yield int(row[time_field]) + epoch_offset, kind, row


def wait_for_event(source_ns, source_start_ns, wall_start_ns, rate):
    deadline = wall_start_ns + round((source_ns - source_start_ns) / rate)
    remaining = deadline - time.monotonic_ns()
    if remaining > 0:
        time.sleep(remaining / 1e9)
    # Late events are still sent, without shifting the original schedule.
    return max(0, time.monotonic_ns() - deadline)


def play_lidar(settings, ready, go, wall_start):
    packets = lidar_packets(Path(settings["dataset"]), settings["lidar_ip"])
    first = next(packets)
    count = byte_count = truncated_count = backwards = max_lateness = 0
    previous = first[0]
    output = Path(settings["output"])
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp, \
            (output / "lidar_sender.csv").open("w", newline="") as log:
        writer = csv.writer(log)
        writer.writerow(["capture_ns", "packets_sent", "bytes_sent", "max_schedule_lateness_ns"])
        ready.set()
        go.wait()
        wall_start_ns = wall_start.value
        last_log = time.monotonic_ns()
        for captured_ns, payload, truncated in chain([first], packets):
            lateness = wait_for_event(captured_ns, settings["source_start_ns"], wall_start_ns, settings["rate"])
            udp.sendto(payload, ("127.0.0.1", settings["udp_port"]))
            count += 1
            byte_count += len(payload)
            truncated_count += truncated
            backwards += captured_ns < previous
            previous = captured_ns
            max_lateness = max(max_lateness, lateness)
            if time.monotonic_ns() - last_log >= 1_000_000_000:
                writer.writerow([captured_ns, count, byte_count, max_lateness])
                log.flush()
                last_log = time.monotonic_ns()
        writer.writerow([previous, count, byte_count, max_lateness])
    (output / "lidar_sender.json").write_text(json.dumps(dict(
        packets_sent=count, bytes_sent=byte_count, captured_truncated_packets=truncated_count,
        capture_time_backwards=backwards, max_schedule_lateness_ms=max_lateness / 1e6,
        target=f"127.0.0.1:{settings['udp_port']}",
        timestamp_source="PCAP capture timestamps in original numeric file/record order",
        interpretation="Sent UDP count, not SDK-accepted packet or cloud count; no EOF cloud flush."), indent=2) + "\n")


def play_imu(settings, ready, go, wall_start):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Imu
    from imu import ImuClock
    from imu_relay import NATIVE

    dataset, output = Path(settings["dataset"]), Path(settings["output"])
    offset = settings["receive_epoch_offset_ns"]
    probes = csv_events(dataset / "imu_clock.csv", "host_t4_mono_ns", "probe", offset)
    samples = csv_events(dataset / "imu.csv", "host_rx_mono_ns", "sample", offset)
    # Both files are already in host receive order; never sort by device time.
    events = heapq.merge(probes, samples, key=lambda event: event[0])
    session = clock = None
    count = probe_count = blanks = equal = backwards = max_lateness = 0
    previous_stamp = None
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("recorded_imu_input")
    publisher = node.create_publisher(Imu, "/sensors/imu/data",
                                     QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    try:
        with (output / "imu_input.csv").open("w", newline="") as log:
            writer = csv.writer(log)
            writer.writerow(["session", "seq", "raw_ms", "receive_ns", "stored_mapped_utc_ns",
                             "replay_mapped_utc_ns", "schedule_lateness_ns"])
            ready.set()
            go.wait()
            wall_start_ns = wall_start.value
            for received_ns, kind, row in events:
                # Earlier recorded probe history initializes the link causally;
                # unavailable pre-recording device samples are never invented.
                lateness = 0
                if received_ns >= settings["source_start_ns"]:
                    lateness = wait_for_event(received_ns, settings["source_start_ns"], wall_start_ns, settings["rate"])
                sid = row["session"]
                if kind == "probe":
                    if sid != session:
                        session, clock = sid, ImuClock()
                    clock.probe(*(int(row[key]) for key in (
                        "host_t1_mono_ns", "dog_t2_mono_ns", "dog_t3_mono_ns", "host_t4_mono_ns")))
                    probe_count += 1
                    continue
                if sid != session:
                    raise RuntimeError(f"IMU session {sid} has no preceding recorded clock reply")
                raw, *values = NATIVE.unpack_from(bytes.fromhex(row["payload_hex"]), 12)
                _, stamp = clock.sample(raw, int(row["dog_rx_mono_ns"]),
                                        int(row["host_rx_mono_ns"]), int(row["host_rx_utc_ns"]))
                msg = Imu()
                msg.header.frame_id = "base_link"
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
                msg.orientation_covariance[0] = -1.
                for axis, value in zip("xyz", values[3:6]):
                    setattr(msg.angular_velocity, axis, float(value))
                for axis, value in zip("xyz", values[6:9]):
                    setattr(msg.linear_acceleration, axis, float(value))
                publisher.publish(msg)
                writer.writerow([sid, row["seq"], raw, received_ns, row["mapped_utc_ns"], stamp, lateness])
                count += 1
                blanks += not row["mapped_utc_ns"]
                if previous_stamp is not None:
                    equal += stamp == previous_stamp
                    backwards += stamp < previous_stamp
                previous_stamp = stamp
                max_lateness = max(max_lateness, lateness)
        (output / "imu_sender.json").write_text(json.dumps(dict(
            samples_published=count, probes_applied=probe_count, source_blank_mapped_times=blanks,
            output_equal_stamps=equal, output_backward_stamps=backwards,
            max_schedule_lateness_ms=max_lateness / 1e6,
            timing="Current live ImuClock, past recorded probes + raw payload; no interpolation or sidecar",
            startup="Recorded prior link probes retained; device fit starts at first saved sample, not original warm state"), indent=2) + "\n")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rosgraph_msgs.msg import Clock

    dataset = Path(os.environ["LIO_DATASET"])
    output = Path(os.environ["LIO_RUN_OUTPUT"])
    output.mkdir(parents=True, exist_ok=True)
    manifest = json.loads((dataset / "manifest.json").read_text())
    with (dataset / "imu.csv").open() as source:
        first_imu = next(csv.DictReader(source))
    offset = int(first_imu["host_rx_utc_ns"]) - int(first_imu["host_rx_mono_ns"])
    packets = lidar_packets(dataset, manifest["config"]["lidar_ip"])
    first_packet_ns = next(packets)[0]
    packets.close()
    settings = dict(dataset=str(dataset), output=str(output), lidar_ip=manifest["config"]["lidar_ip"],
                    udp_port=int(os.environ.get("LIO_REPLAY_UDP_PORT", "23680")),
                    rate=float(os.environ.get("LIO_PLAY_RATE", "1")), receive_epoch_offset_ns=offset,
                    source_start_ns=min(first_packet_ns, int(first_imu["host_rx_mono_ns"]) + offset),
                    drain_seconds=float(os.environ.get("LIO_DRAIN_SECONDS", "20")))
    if settings["rate"] <= 0:
        raise ValueError("LIO_PLAY_RATE must be positive")
    context = mp.get_context("spawn")
    go, wall_start = context.Event(), context.Value("q", 0)
    ready = [context.Event(), context.Event()]
    workers = [context.Process(target=target, args=(settings, flag, go, wall_start), name=name)
               for target, flag, name in zip([play_lidar, play_imu], ready, ["pcap_sender", "imu_sender"])]
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("recorded_input_clock")
    publisher = node.create_publisher(Clock, "/clock", 10)
    state = dict(**settings, status="starting", transport="Loopback UDP + existing live SDK, no decoded cloud files")
    try:
        for worker in workers:
            worker.start()
        while not all(flag.is_set() for flag in ready):
            for worker in workers:
                if worker.exitcode is not None:
                    raise RuntimeError(f"{worker.name} exited before input start: {worker.exitcode}")
            time.sleep(.01)
        wall_start.value = time.monotonic_ns() + 1_000_000_000
        state.update(status="running", wall_start_mono_ns=wall_start.value)
        (output / "raw_replay.json").write_text(json.dumps(state, indent=2) + "\n")
        go.set()
        drain_start = None
        while True:
            now = time.monotonic_ns()
            source_ns = settings["source_start_ns"] + round(max(0, now - wall_start.value) * settings["rate"])
            msg = Clock()
            msg.clock.sec, msg.clock.nanosec = divmod(source_ns, 1_000_000_000)
            publisher.publish(msg)
            for worker in workers:
                if worker.exitcode not in (None, 0):
                    raise RuntimeError(f"{worker.name} failed: {worker.exitcode}")
            if all(worker.exitcode == 0 for worker in workers):
                if drain_start is None:
                    drain_start = now
                if (now - drain_start) / 1e9 >= settings["drain_seconds"]:
                    break
            time.sleep(.01)
        state["status"] = "input_complete"
    finally:
        for worker in workers:
            if worker.is_alive():
                worker.terminate()
            if worker.pid is not None:
                worker.join()
        state["worker_exit_codes"] = {worker.name: worker.exitcode for worker in workers}
        if state["status"] != "input_complete":
            state["status"] = "interrupted_or_failed"
        (output / "raw_replay.json").write_text(json.dumps(state, indent=2) + "\n")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
