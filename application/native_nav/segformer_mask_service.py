#!/usr/bin/env python3
"""SegFormer-B0 Unix socket semantic mask IPC service.

Modes:
  - scheme_a (default, backward-compatible):
      Keeps static architectural/structural classes (Cityscapes IDs 1..7, d=0),
      removes dynamic classes (IDs 11..18) dilated by an 11x11 ellipse kernel,
      and removes road (0), vegetation (8), terrain (9), and sky (10) with fb=0.
      Returns uint8 HxW binary mask (0 or 255).
  - semantic6 (BTC v2 2.5D split-range semantic micro-grid):
      Returns uint8 HxW class map:
        0 = other
        1 = SEM_DYNAMIC (Cityscapes 11..18 dilated 11x11 ellipse)
        2 = SEM_GROUND  (road 0, sidewalk 1)
        3 = SEM_STATIC  (classes 2..8: building..vegetation)
        4 = SKY         (class 10)
        5 = TERRAIN     (class 9)
"""
from __future__ import annotations

import argparse
from pathlib import Path
import signal
import socket
import struct
import sys
import time

import cv2
import numpy as np
import torch
import torch.nn.functional as F
from transformers import SegformerForSemanticSegmentation, SegformerImageProcessor

REQ_HDR = struct.Struct("<III")  # width, height, channels
RESP_HDR = struct.Struct("<II")  # width, height

# Cityscapes 19-class Scheme-A (d=0, fb=0):
# Keep: 1=sidewalk, 2=building, 3=wall, 4=fence, 5=pole, 6=traffic_light, 7=traffic_sign
# Exclude+dilate(11px): 11=person, 12=rider, 13=car, 14=truck, 15=bus, 16=train, 17=motorcycle, 18=bicycle
STRUCT_LUT = np.zeros(256, dtype=np.uint8)
STRUCT_LUT[[1, 2, 3, 4, 5, 6, 7]] = 255
DYN_LUT = np.zeros(256, dtype=np.uint8)
DYN_LUT[[11, 12, 13, 14, 15, 16, 17, 18]] = 255
DYN_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))

# Semantic-6 LUT for BTC v2 mapping:
# 0=other, 1=SEM_DYNAMIC(11..18 dilated), 2=SEM_GROUND(0,1), 3=SEM_STATIC(2..8), 4=SKY(10), 5=TERRAIN(9)
SEM6_LUT = np.zeros(256, dtype=np.uint8)
SEM6_LUT[[0, 1]] = 2
SEM6_LUT[[2, 3, 4, 5, 6, 7, 8]] = 3
SEM6_LUT[9] = 5
SEM6_LUT[10] = 4
SEM6_LUT[[11, 12, 13, 14, 15, 16, 17, 18]] = 1


class RunningFlag:
    def __init__(self) -> None:
        self.running = True

    def stop(self, signum: int, _frame) -> None:
        self.running = False


def recv_exact(conn: socket.socket, nbytes: int, flag: RunningFlag) -> bytes | None:
    buf = bytearray(nbytes)
    view = memoryview(buf)
    got = 0
    while got < nbytes:
        if not flag.running:
            return None
        try:
            n = conn.recv_into(view[got:])
        except socket.timeout:
            continue
        if n == 0:
            return None
        got += n
    return bytes(buf)


def infer_cityscapes_pred(
    img_bgr: np.ndarray,
    processor: SegformerImageProcessor,
    model: SegformerForSemanticSegmentation,
    device: torch.device,
) -> np.ndarray:
    h, w = img_bgr.shape[:2]
    if img_bgr.ndim == 2:
        rgb = cv2.cvtColor(img_bgr, cv2.COLOR_GRAY2RGB)
    elif img_bgr.shape[2] == 4:
        rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGRA2RGB)
    else:
        rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)

    inputs = processor(images=rgb, return_tensors="pt")
    pixel_values = inputs["pixel_values"].to(device, non_blocking=True)
    with torch.inference_mode():
        if device.type == "cuda":
            with torch.amp.autocast("cuda", dtype=torch.float16):
                logits = model(pixel_values=pixel_values).logits
        else:
            logits = model(pixel_values=pixel_values).logits
        up = F.interpolate(logits, size=(h, w), mode="bilinear", align_corners=False)
        pred = up.argmax(dim=1)[0].to(torch.uint8).cpu().numpy()
    return pred


def infer_scheme_a_mask(
    img_bgr: np.ndarray,
    processor: SegformerImageProcessor,
    model: SegformerForSemanticSegmentation,
    device: torch.device,
) -> np.ndarray:
    pred = infer_cityscapes_pred(img_bgr, processor, model, device)
    mask = STRUCT_LUT[pred]
    dyn = DYN_LUT[pred]
    if dyn.any():
        dyn_dil = cv2.dilate(dyn, DYN_KERNEL)
        mask[dyn_dil > 0] = 0
    return np.ascontiguousarray(mask, dtype=np.uint8)


def infer_semantic6_mask(
    img_bgr: np.ndarray,
    processor: SegformerImageProcessor,
    model: SegformerForSemanticSegmentation,
    device: torch.device,
) -> np.ndarray:
    pred = infer_cityscapes_pred(img_bgr, processor, model, device)
    out = SEM6_LUT[pred]
    dyn = DYN_LUT[pred]
    if dyn.any():
        dyn_dil = cv2.dilate(dyn, DYN_KERNEL)
        out[dyn_dil > 0] = 1
    return np.ascontiguousarray(out, dtype=np.uint8)


def main() -> int:
    parser = argparse.ArgumentParser(description="SegFormer-B0 Unix socket mask service")
    parser.add_argument("--socket", required=True, help="Unix domain socket path")
    parser.add_argument(
        "--model",
        default="/home/zhaolab/outdoor_navigation/models/segformer_b0",
        help="Local SegFormer-B0 directory",
    )
    parser.add_argument("--device", default="cuda", choices=["cuda", "cpu"])
    parser.add_argument("--mode", default="scheme_a", choices=["scheme_a", "semantic6"])
    args = parser.parse_args()

    flag = RunningFlag()
    signal.signal(signal.SIGINT, flag.stop)
    signal.signal(signal.SIGTERM, flag.stop)

    if args.device == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("CUDA requested for segformer_mask_service but torch.cuda.is_available() is False")
    device = torch.device(args.device)
    infer_fn = infer_semantic6_mask if args.mode == "semantic6" else infer_scheme_a_mask

    t0 = time.monotonic()
    processor = SegformerImageProcessor.from_pretrained(args.model, local_files_only=True)
    model = SegformerForSemanticSegmentation.from_pretrained(args.model, local_files_only=True).to(device).eval()

    # Warm up two frames before exposing the socket so frame 1 has steady-state latency.
    dummy = np.zeros((480, 640, 3), dtype=np.uint8)
    for _ in range(2):
        _ = infer_fn(dummy, processor, model, device)
    if device.type == "cuda":
        torch.cuda.synchronize()
    warmup_ms = (time.monotonic() - t0) * 1000.0

    sock_path = Path(args.socket)
    sock_path.parent.mkdir(parents=True, exist_ok=True)
    if sock_path.exists():
        sock_path.unlink()

    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        srv.bind(str(sock_path))
        srv.listen(4)
        srv.settimeout(0.25)
        print(
            f"[segformer_mask_service] READY mode={args.mode} socket={sock_path} "
            f"model={args.model} device={device} warmup_ms={warmup_ms:.1f}",
            flush=True,
        )

        frames = 0
        sum_ms = 0.0
        max_ms = 0.0
        sum_keep_pct = 0.0

        while flag.running:
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                if not flag.running:
                    break
                raise

            with conn:
                conn.settimeout(0.5)
                while flag.running:
                    hdr = recv_exact(conn, REQ_HDR.size, flag)
                    if hdr is None:
                        break
                    width, height, channels = REQ_HDR.unpack(hdr)
                    if width == 0 or height == 0 or channels not in (1, 3, 4):
                        raise ValueError(f"Invalid image header: {width}x{height}x{channels}")
                    payload = recv_exact(conn, width * height * channels, flag)
                    if payload is None:
                        break
                    if channels == 1:
                        img = np.frombuffer(payload, dtype=np.uint8).reshape((height, width))
                    else:
                        img = np.frombuffer(payload, dtype=np.uint8).reshape((height, width, channels))

                    t_inf = time.monotonic()
                    mask = infer_fn(img, processor, model, device)
                    inf_ms = (time.monotonic() - t_inf) * 1000.0

                    conn.sendall(RESP_HDR.pack(width, height))
                    conn.sendall(mask.data)

                    frames += 1
                    sum_ms += inf_ms
                    if inf_ms > max_ms:
                        max_ms = inf_ms
                    sum_keep_pct += 100.0 * float(np.count_nonzero(mask)) / float(width * height)
                    if frames == 1 or (frames % 60) == 0:
                        print(
                            f"[segformer_mask_service] mode={args.mode} frames={frames} "
                            f"mean_infer_ms={sum_ms / frames:.2f} max_infer_ms={max_ms:.2f} "
                            f"mean_nonzero_pct={sum_keep_pct / frames:.1f}%",
                            flush=True,
                        )
    finally:
        try:
            srv.close()
        except OSError:
            pass
        try:
            if sock_path.exists():
                sock_path.unlink()
        except OSError:
            pass

    mean_ms = (sum_ms / frames) if frames else 0.0
    print(
        f"[segformer_mask_service] Shutdown clean after frames={frames} mean_infer_ms={mean_ms:.2f}",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
