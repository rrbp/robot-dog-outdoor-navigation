import hashlib
import importlib.metadata
import time
import numpy as np
from pyorbbecsdk import (Context, Pipeline, Config, OBClockType, OBSensorType,
                        OBFormat, OBAlignMode, OBFrameMetadataType, OBFrameAggregateOutputMode)

def fields(obj, names):
    return {n:getattr(obj,n) for n in names.split()}

class Camera:
    def __init__(self, cfg):
        self.context=Context()
        self.context.set_timestamp_clock_type(OBClockType.REALTIME)
        self.pipeline=Pipeline(); self.started=False
        d=self.pipeline.get_device(); self.device=d
        if not d.is_global_timestamp_supported():
            raise RuntimeError('Camera does not support global timestamps')
        d.enable_global_timestamp(True)
        info=d.get_device_info()
        self.info=dict(name=info.get_name(),serial=info.get_serial_number(),
                       firmware=info.get_firmware_version(),sdk=importlib.metadata.version('pyorbbecsdk2'),
                       clock='CLOCK_REALTIME / Unix UTC microseconds',
                       timestamp_reference='SDK native; Gemini 330 default exposure-end; not corrected to exposure midpoint',
                       frame_sync=True,frame_aggregate_mode='ANY_SITUATION; retain unpaired frames',
                       depth_registration='native depth; alignment disabled')
        config=Config(); config.set_align_mode(OBAlignMode.DISABLE)
        config.set_frame_aggregate_output_mode(OBFrameAggregateOutputMode.ANY_SITUATION)
        self.profiles={}
        for name,sensor,fmt in [('rgb',OBSensorType.COLOR_SENSOR,OBFormat.RGB),
                                ('depth',OBSensorType.DEPTH_SENSOR,OBFormat.Y16)]:
            v=self.pipeline.get_stream_profile_list(sensor).get_video_stream_profile(
                cfg['width'],cfg['height'],fmt,cfg['fps'])
            self.profiles[name]=v; config.enable_stream(v)
            self.info[name]=dict(width=v.get_width(),height=v.get_height(),fps=v.get_fps(),format=str(v.get_format()))
        self.calibration={}
        for name,v in self.profiles.items():
            dist=v.get_distortion()
            self.calibration[name]=dict(intrinsic=fields(v.get_intrinsic(),'fx fy cx cy width height'),
                                       distortion=fields(dist,'k1 k2 k3 k4 k5 k6 p1 p2'),
                                       distortion_model=str(dist.model))
        ext=self.profiles['depth'].get_extrinsic_to(self.profiles['rgb'])
        self.calibration['depth_to_rgb']=dict(rotation=np.asarray(ext.rot,dtype=float).reshape(-1).tolist(),
                                              translation_mm=np.asarray(ext.transform,dtype=float).reshape(-1).tolist(),
                                              equation='p_rgb_mm = R @ p_depth_mm + t_mm',rotation_storage='row-major')
        self.pipeline.enable_frame_sync()
        self.pipeline.start(config);self.started=True
        self.previous={}; self.counts={'rgb':0,'depth':0};self.gaps={'rgb':0,'depth':0}
        self.last_seen={}; self.last_global={};self.bad_global=0

    def read(self):
        frames=self.pipeline.wait_for_frames(200)
        if frames is None:return []
        received_ns=time.time_ns();mono=time.monotonic_ns();result=[]
        for name,f in [('rgb',frames.get_color_frame()),('depth',frames.get_depth_frame())]:
            if f is None:continue
            index=f.get_index()
            if self.previous.get(name)==index:continue
            if name in self.previous:
                delta=index-self.previous[name]
                if delta!=1:self.gaps[name]+=max(1,delta-1)
            self.previous[name]=index; self.counts[name]+=1;self.last_seen[name]=mono
            dtype=np.uint16 if name=='depth' else np.uint8
            shape=(f.get_height(),f.get_width())+(() if name=='depth' else (3,))
            array=np.frombuffer(f.get_data(),dtype=dtype).reshape(shape).copy()
            g=f.get_global_timestamp_us()
            valid=g>self.last_global.get(name,0) and abs(g-received_ns//1000)<2_000_000
            self.last_global[name]=g
            if not valid:self.bad_global+=1
            exposure=None
            if f.has_metadata(OBFrameMetadataType.EXPOSURE):
                exposure=f.get_metadata_value(OBFrameMetadataType.EXPOSURE)
            row=dict(stream=name,frame_id=index,device_us=f.get_timestamp_us(),global_us=g,
                     sdk_system_us=f.get_system_timestamp_us(),receive_ns=received_ns,
                     receive_monotonic_ns=mono,global_valid=int(valid),exposure_sdk=exposure,
                     depth_scale_mm=f.get_depth_scale() if name=='depth' else '',
                     pixel_sha256=hashlib.sha256(array.tobytes()).hexdigest())
            result.append((row,array))
        return result

    def stop(self):
        if self.started:self.pipeline.stop();self.started=False
