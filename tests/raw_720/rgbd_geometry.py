"""Reconstruct device-free SDK frames, then use the live camera's image operators.

No custom depth projection: the installed Orbbec AlignFilter owns D2C, exactly
as in application/live/nonmotion_camera_bridge.py. Recorded source stamps are
carried separately because the SDK frame factory has no global-time setter.
"""
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
import pyorbbecsdk as ob


class RecordedCameraGeometry:
    def __init__(self, dataset, calibration):
        self.dataset = Path(dataset)
        self.profiles = {}
        for name, kind, fmt in [('rgb', ob.OBFrameType.COLOR_FRAME, ob.OBFormat.RGB),
                                ('depth', ob.OBFrameType.DEPTH_FRAME, ob.OBFormat.Y16)]:
            c = calibration[name]
            q = c['intrinsic']
            frame = ob.Frame.create_video_frame(kind, fmt, q['width'], q['height'])
            profile = frame.get_stream_profile().as_video_stream_profile()
            intrinsic = ob.OBCameraIntrinsic()
            for key, value in q.items():
                setattr(intrinsic, key, value)
            distortion = ob.OBCameraDistortion()
            for key, value in c['distortion'].items():
                setattr(distortion, key, value)
            distortion.model = getattr(ob.OBCameraDistortionModel, c['distortion_model'].split('.')[-1])
            profile.set_intrinsic(intrinsic)
            profile.set_distortion(distortion)
            self.profiles[name] = profile
        extrinsic = ob.OBExtrinsic()
        extrinsic.rot = np.array(calibration['depth_to_rgb']['rotation'], dtype=np.float32).reshape(3, 3)
        extrinsic.transform = np.array(calibration['depth_to_rgb']['translation_mm'], dtype=np.float32)
        self.profiles['depth'].bind_extrinsic_to(self.profiles['rgb'], extrinsic)
        self.align = ob.AlignFilter(ob.OBStreamType.COLOR_STREAM)
        self.color = calibration['rgb']['intrinsic']
        q = self.color
        self.k = np.array([[q['fx'], 0., q['cx']], [0., q['fy'], q['cy']], [0., 0., 1.]])
        d = calibration['rgb']['distortion']
        distortion = np.array([d[key] for key in ['k1', 'k2', 'p1', 'p2', 'k3', 'k4', 'k5', 'k6']])
        self.mapx, self.mapy = cv2.initUndistortRectifyMap(
            self.k, distortion, np.eye(3), self.k, (q['width'], q['height']), cv2.CV_32FC1)

    def frameset(self, rows):
        frames = ob.Frame.create_frame_set()
        for name, row in rows.items():
            # PNG preserves original RGB bytes / uint16 depth values; no geometry here.
            pixels = np.asarray(Image.open(self.dataset / row['path']))
            pixels = np.ascontiguousarray(pixels, dtype=np.uint16 if name == 'depth' else np.uint8)
            frame = ob.Frame.create_frame_from_stream_profile(self.profiles[name])
            frame.update_data(pixels.view(np.uint8).reshape(-1))
            ob.Frame.set_frame_device_timestamp_us(frame, int(row['device_us']))
            frame.set_system_timestamp_us(int(row['sdk_system_us']))
            if name == 'depth':
                frame.as_depth_frame().set_value_scale(float(row['depth_scale_mm']))
            frames.push_frame(frame)
        return frames

    def process(self, frames):
        aligned = self.align.process(frames)
        if aligned is None:  # Same native filter result handling as the live bridge.
            return {}
        aligned = aligned.as_frame_set()
        result = {}
        for name, frame in [('rgb', aligned.get_color_frame()), ('depth', aligned.get_depth_frame())]:
            if frame is None:
                continue
            height, width = frame.get_height(), frame.get_width()
            if name == 'rgb':
                pixels = np.frombuffer(frame.get_data(), np.uint8).reshape(height, width, 3)
                result[name] = cv2.remap(pixels, self.mapx, self.mapy, cv2.INTER_LINEAR)
            else:
                pixels = np.frombuffer(frame.get_data(), np.uint16).reshape(height, width)
                metres = pixels.astype(np.float32) * frame.get_depth_scale() * .001
                result[name] = cv2.remap(metres, self.mapx, self.mapy, cv2.INTER_NEAREST)
        return result
