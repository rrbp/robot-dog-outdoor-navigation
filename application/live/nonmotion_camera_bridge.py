"""Live ROS 2 RGB-D bridge for Orbbec Gemini 336L with adaptive day/night lighting control."""
import gc
import json
import os
import signal
import sys
import time

sys.dont_write_bytecode = True
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

import cv2
import numpy as np
import pyorbbecsdk as ob
from pyorbbecsdk import (
    AlignFilter,
    Config,
    Context,
    OBAlignMode,
    OBClockType,
    OBFormat,
    OBFrameAggregateOutputMode,
    OBSensorType,
    OBStreamType,
    Pipeline,
)
import rclpy
from builtin_interfaces.msg import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

from camera_lighting_controller import GeminiCameraTuner, load_camera_tuning_config

SENSOR_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
_DEFAULT_CONFIG_PATH = '/home/zhaolab/Code/build_bench/config.json'
_FALLBACK_CONFIG_PATH = os.path.abspath(
    os.path.join(_THIS_DIR, '..', '..', 'external', 'build_bench', 'config.json')
)
CONFIG_PATH = _DEFAULT_CONFIG_PATH if os.path.exists(_DEFAULT_CONFIG_PATH) else _FALLBACK_CONFIG_PATH
NO_FRAME_TIMEOUT_S = float(os.environ.get('CAMERA_NO_FRAME_TIMEOUT_S', '3.0'))
MAX_RECONNECT_ATTEMPTS = int(os.environ.get('CAMERA_MAX_RECONNECT_ATTEMPTS', '10'))
RECONNECT_BACKOFF_S = float(os.environ.get('CAMERA_RECONNECT_BACKOFF_S', '1.0'))

run = True


def stop(*_args):
    global run
    run = False


def _fields(obj, names):
    return {n: getattr(obj, n) for n in names.split()}


class BridgeCamera:
    """Thin OrbbecSDK v2 camera wrapper that loads depth preset BEFORE pipeline.start()."""

    def __init__(self, cfg, tuner: GeminiCameraTuner):
        self.context = Context()
        self.context.set_timestamp_clock_type(OBClockType.REALTIME)
        self.pipeline = Pipeline()
        self.started = False
        self.device = self.pipeline.get_device()
        if not self.device.is_global_timestamp_supported():
            raise RuntimeError('Camera does not support global timestamps')
        self.device.enable_global_timestamp(True)

        # Firmware 1.8.x requires loading depth preset BEFORE any stream starts.
        tuner.apply_preset_before_start(self.device)

        info = self.device.get_device_info()
        self.info = dict(
            name=info.get_name(),
            serial=info.get_serial_number(),
            firmware=info.get_firmware_version(),
        )

        stream_cfg = Config()
        stream_cfg.set_align_mode(OBAlignMode.DISABLE)
        stream_cfg.set_frame_aggregate_output_mode(OBFrameAggregateOutputMode.ANY_SITUATION)
        self.profiles = {}
        for name, sensor, fmt in (
            ('rgb', OBSensorType.COLOR_SENSOR, OBFormat.RGB),
            ('depth', OBSensorType.DEPTH_SENSOR, OBFormat.Y16),
        ):
            profile = self.pipeline.get_stream_profile_list(sensor).get_video_stream_profile(
                cfg['width'], cfg['height'], fmt, cfg['fps']
            )
            self.profiles[name] = profile
            stream_cfg.enable_stream(profile)

        self.calibration = {}
        for name, profile in self.profiles.items():
            dist = profile.get_distortion()
            self.calibration[name] = dict(
                intrinsic=_fields(profile.get_intrinsic(), 'fx fy cx cy width height'),
                distortion=_fields(dist, 'k1 k2 k3 k4 k5 k6 p1 p2'),
                distortion_model=str(dist.model),
            )

        self.pipeline.enable_frame_sync()
        self.pipeline.start(stream_cfg)
        self.started = True

        tuner.init_recommended_filters(self.device)
        tuner.apply_mode(self.device, tuner.state_machine.mode, reason=tuner.state_machine.last_reason)

    def stop(self):
        if self.started:
            self.pipeline.stop()
            self.started = False


def close_camera(cam):
    if cam is None:
        return
    try:
        cam.stop()
    except Exception as exc:
        print(f'[camera_bridge] ignoring error while stopping stale camera: {exc}', flush=True)
    for attr in ('pipeline', 'device', 'context'):
        try:
            setattr(cam, attr, None)
        except Exception:
            pass


def open_camera(cfg, tuner: GeminiCameraTuner):
    cam = BridgeCamera(cfg, tuner)
    q = cam.calibration['rgb']['intrinsic']
    d = cam.calibration['rgb']['distortion']
    K = np.array([[q['fx'], 0.0, q['cx']], [0.0, q['fy'], q['cy']], [0.0, 0.0, 1.0]])
    D = np.array([d[z] for z in ['k1', 'k2', 'p1', 'p2', 'k3', 'k4', 'k5', 'k6']])
    mapx, mapy = cv2.initUndistortRectifyMap(K, D, np.eye(3), K, (q['width'], q['height']), cv2.CV_32FC1)
    k_flat = [q['fx'], 0.0, q['cx'], 0.0, q['fy'], q['cy'], 0.0, 0.0, 1.0]
    p_flat = [q['fx'], 0.0, q['cx'], 0.0, 0.0, q['fy'], q['cy'], 0.0, 0.0, 0.0, 1.0, 0.0]
    al = AlignFilter(OBStreamType.COLOR_STREAM)
    return cam, al, mapx, mapy, k_flat, p_flat


def sleep_interruptible(seconds):
    deadline = time.monotonic() + seconds
    while run and time.monotonic() < deadline:
        time.sleep(min(0.1, max(0.0, deadline - time.monotonic())))


def build_status(counts, first, last, gaps, bad, reconnects, last_reconnect_utc, tuner: GeminiCameraTuner | None = None):
    res = dict(
        counts=counts.copy(),
        hz={
            x: (counts[x] - 1) * 1e9 / (last[x] - first[x]) if last[x] > first[x] else None
            for x in first
        },
        gaps=gaps.copy(),
        bad_global=bad,
        reconnects=reconnects,
        updated_utc=time.time(),
        frame='camera_color_optical_frame',
        alignment='official SDK AlignFilter COLOR_STREAM',
        depth='32FC1 meters',
        rgb='rgb8 rectified INTER_LINEAR',
        camera_info='rectified device RGB K/P; D=0; R=I',
        rectification='shared RGB K/D maps after SDK D2C; depth INTER_NEAREST',
    )
    if tuner is not None:
        res['strong_light_tuning'] = tuner.summary()
    if last_reconnect_utc is not None:
        res['last_reconnect_utc'] = last_reconnect_utc
    return res


def write_preview_jpg(rgb_img):
    try:
        small = cv2.resize(rgb_img, (320, 240), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode('.jpg', small[:, :, ::-1], [int(cv2.IMWRITE_JPEG_QUALITY), 65])
        if ok:
            tmp = 'camera_preview.jpg.tmp'
            with open(tmp, 'wb') as fh:
                fh.write(buf.tobytes())
            os.replace(tmp, 'camera_preview.jpg')
    except Exception:
        pass


def write_status(result, emit_stdout=True):
    tmp = 'camera_live.json.tmp'
    with open(tmp, 'w') as fh:
        json.dump(result, fh, indent=2)
    os.replace(tmp, 'camera_live.json')
    if emit_stdout:
        print(json.dumps(result), flush=True)


def main():
    global run
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('nonmotion_camera_bridge')
    pubs = {
        x: node.create_publisher(Image, topic, SENSOR_QOS)
        for x, topic in [
            ('rgb', '/camera/color/image_raw'),
            ('depth', '/camera/aligned_depth_to_color/image_raw'),
        ]
    }
    info_pub = node.create_publisher(CameraInfo, '/camera/color/camera_info', SENSOR_QOS)

    with open(CONFIG_PATH) as fh:
        cfg = json.load(fh)
    tuner = GeminiCameraTuner(load_camera_tuning_config())

    cam = None
    al = None
    exit_code = 0
    try:
        cam, al, mapx, mapy, k_flat, p_flat = open_camera(cfg, tuner)
        counts = {'rgb': 0, 'depth': 0}
        prev = {}
        first = {}
        last = {}
        gaps = {'rgb': 0, 'depth': 0}
        bad = 0
        reconnects = 0
        last_reconnect_utc = None
        start_mono = time.monotonic()
        last_frame_mono = start_mono
        last_hb_mono = 0.0
        last_preview_mono = 0.0
        done = False

        while run:
            need_reconnect = False
            reason = ''
            fs = None
            try:
                fs = cam.pipeline.wait_for_frames(200)
            except Exception as exc:
                need_reconnect = True
                reason = f'wait_for_frames exception: {exc}'

            if not need_reconnect:
                if fs is None:
                    stalled = time.monotonic() - last_frame_mono
                    if stalled >= NO_FRAME_TIMEOUT_S:
                        need_reconnect = True
                        reason = f'no frames for {stalled:.2f}s (timeout={NO_FRAME_TIMEOUT_S:.1f}s)'
                    else:
                        continue
                else:
                    try:
                        af = al.process(fs)
                    except Exception as exc:
                        need_reconnect = True
                        reason = f'AlignFilter exception: {exc}'
                        af = None
                    if not need_reconnect:
                        if af is None:
                            stalled = time.monotonic() - last_frame_mono
                            if stalled >= NO_FRAME_TIMEOUT_S:
                                need_reconnect = True
                                reason = f'AlignFilter returned None for {stalled:.2f}s'
                            else:
                                continue
                        else:
                            af = af.as_frame_set()
                            published_any = False
                            for x, f in [('rgb', af.get_color_frame()), ('depth', af.get_depth_frame())]:
                                if f is None or prev.get(x) == f.get_index():
                                    continue
                                stamp = f.get_global_timestamp_us() * 1000
                                # Stamp anomalies are diagnostic; keep the device stamp and publish the frame.
                                if stamp <= last.get(x, 0) or abs(stamp - time.time_ns()) > 2000000000:
                                    bad += 1
                                if x in prev:
                                    gaps[x] += max(0, f.get_index() - prev[x] - 1)
                                prev[x] = f.get_index()
                                first.setdefault(x, stamp)
                                last[x] = stamp
                                counts[x] += 1
                                published_any = True
                                hd = Header(
                                    stamp=Time(sec=stamp // 10**9, nanosec=stamp % 10**9),
                                    frame_id='camera_color_optical_frame',
                                )
                                w = f.get_width()
                                h = f.get_height()
                                if x == 'rgb':
                                    raw_rgb = np.frombuffer(f.get_data(), np.uint8).reshape(h, w, 3)
                                    now_m = time.monotonic()
                                    if tuner.maybe_update_lighting(cam.device, raw_rgb, f, now_m):
                                        write_status(
                                            build_status(
                                                counts, first, last, gaps, bad, reconnects, last_reconnect_utc, tuner
                                            ),
                                            emit_stdout=False,
                                        )
                                    a = cv2.remap(raw_rgb, mapx, mapy, cv2.INTER_LINEAR)
                                    if now_m - last_preview_mono >= 0.8:
                                        write_preview_jpg(a)
                                        last_preview_mono = now_m
                                    enc = 'rgb8'
                                    step = w * 3
                                    info_pub.publish(
                                        CameraInfo(
                                            header=hd,
                                            height=h,
                                            width=w,
                                            distortion_model='plumb_bob',
                                            d=[0.0] * 5,
                                            k=k_flat,
                                            r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                                            p=p_flat,
                                        )
                                    )
                                else:
                                    depth_m = tuner.filter_depth_frame(f, h, w)
                                    a = cv2.remap(depth_m, mapx, mapy, cv2.INTER_NEAREST)
                                    enc = '32FC1'
                                    step = w * 4
                                pubs[x].publish(
                                    Image(
                                        header=hd,
                                        height=h,
                                        width=w,
                                        encoding=enc,
                                        is_bigendian=False,
                                        step=step,
                                        data=a.tobytes(),
                                    )
                                )
                            if published_any:
                                last_frame_mono = time.monotonic()
                            else:
                                stalled = time.monotonic() - last_frame_mono
                                if stalled >= NO_FRAME_TIMEOUT_S:
                                    need_reconnect = True
                                    reason = f'no new color/depth frame for {stalled:.2f}s'

            if need_reconnect and run:
                print(
                    f'[camera_bridge] disconnect/stall detected ({reason}); '
                    f'closing stale pipeline and reconnecting (max_attempts={MAX_RECONNECT_ATTEMPTS})...',
                    flush=True,
                )
                close_camera(cam)
                cam = None
                al = None
                gc.collect()

                reconnected = False
                for attempt in range(1, MAX_RECONNECT_ATTEMPTS + 1):
                    if not run:
                        break
                    try:
                        tuner = GeminiCameraTuner(load_camera_tuning_config())
                        cam, al, mapx, mapy, k_flat, p_flat = open_camera(cfg, tuner)
                        prev.clear()  # Hardware frame indices reset after USB re-enumeration.
                        reconnects += 1
                        last_reconnect_utc = time.time()
                        last_frame_mono = time.monotonic()
                        print(
                            f'[camera_bridge] reconnected on attempt {attempt} '
                            f'(total_reconnects={reconnects}, serial={cam.info.get("serial")}); '
                            f'global timestamp sync re-enabled on CLOCK_REALTIME',
                            flush=True,
                        )
                        write_status(
                            build_status(counts, first, last, gaps, bad, reconnects, last_reconnect_utc, tuner)
                        )
                        reconnected = True
                        break
                    except Exception as exc:
                        print(
                            f'[camera_bridge] reconnect attempt {attempt}/{MAX_RECONNECT_ATTEMPTS} failed: {exc}',
                            flush=True,
                        )
                        sleep_interruptible(RECONNECT_BACKOFF_S)

                if not reconnected and run:
                    print(
                        f'[camera_bridge] FATAL: failed to reconnect after {MAX_RECONNECT_ATTEMPTS} attempts; exiting.',
                        file=sys.stderr,
                        flush=True,
                    )
                    exit_code = 1
                    break

            now_m = time.monotonic()
            if now_m - start_mono > 10 and not done:
                write_status(
                    build_status(counts, first, last, gaps, bad, reconnects, last_reconnect_utc, tuner),
                    emit_stdout=True,
                )
                last_hb_mono = now_m
                done = True
            elif counts['rgb'] > 0 and now_m - last_hb_mono >= 2.0:
                write_status(
                    build_status(counts, first, last, gaps, bad, reconnects, last_reconnect_utc, tuner),
                    emit_stdout=False,
                )
                last_hb_mono = now_m
    finally:
        close_camera(cam)
        node.destroy_node()
        rclpy.try_shutdown()
        print('CAMERA_PIPELINE_STOPPED', flush=True)

    if exit_code != 0:
        sys.exit(exit_code)


if __name__ == '__main__':
    main()
