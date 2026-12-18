#!/usr/bin/env python3
"""Freenove ESP32-WROVER CAM から 160x120 RGB565 スナップショットを 1 枚取得して PNG 保存するデバッグ用スクリプト"""
import argparse
import struct
import sys
import time
import numpy as np
from PIL import Image, ImageDraw
import serial

MAGIC = b"\xAA\x55SNAP"


def read_exact(ser: serial.Serial, n: int, timeout_s: float = 10.0) -> bytes:
    buf = bytearray()
    deadline = time.time() + timeout_s
    while len(buf) < n:
        if time.time() > deadline:
            raise TimeoutError(f"Timeout reading {n} bytes (got {len(buf)})")
        chunk = ser.read(n - len(buf))
        if chunk:
            buf.extend(chunk)
    return bytes(buf)


def wait_for_magic(ser: serial.Serial, timeout_s: float = 6.0) -> None:
    window = bytearray()
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        window.extend(b)
        if len(window) > len(MAGIC):
            del window[:-len(MAGIC)]
        if bytes(window) == MAGIC:
            return
    raise TimeoutError("Did not receive SNAP magic header from ESP32")


def rgb565_to_rgb888(raw: bytes, w: int, h: int) -> np.ndarray:
    arr = np.frombuffer(raw, dtype=">u2").reshape((h, w))  # Big-Endian RGB565
    r5 = (arr >> 11) & 0x1F
    g6 = (arr >> 5) & 0x3F
    b5 = arr & 0x1F
    r = ((r5 << 3) | (r5 >> 2)).astype(np.uint8)
    g = ((g6 << 2) | (g6 >> 4)).astype(np.uint8)
    b = ((b5 << 3) | (b5 >> 2)).astype(np.uint8)
    return np.stack([r, g, b], axis=-1)


def main() -> None:
    ap = argparse.ArgumentParser(description="Capture 160x120 RGB565 snapshot from ESP32-WROVER CAM")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="sim/cam_snap.png")
    ap.add_argument("--scale", type=int, default=4, help="Nearest-neighbor upscale factor (default: 4 -> 640x480)")
    ap.add_argument("--rotation", type=int, default=90, choices=(0, 90, 180, 270),
                    help="Clockwise rotation to upright the image (default: 90, matches CAMERA_ROTATION_DEG)")
    ap.add_argument("--cmd", default="", help="Optional command before snap (e.g. red, orange, cal)")
    args = ap.parse_args()

    ser = serial.Serial()
    ser.port = args.port
    ser.baudrate = args.baud
    ser.timeout = 0.2
    ser.dtr = False
    ser.rts = False
    ser.open()
    time.sleep(0.3)
    ser.reset_input_buffer()

    if args.cmd:
        ser.write((args.cmd.strip() + "\n").encode())
        time.sleep(0.3)
        ser.reset_input_buffer()

    t0 = time.time()
    ser.write(b"snap\n")
    wait_for_magic(ser)
    hdr = read_exact(ser, 12)
    w, h, cx, cy, count = struct.unpack("<HHhhI", hdr)
    raw = read_exact(ser, w * h * 2)
    ser.close()
    dt = time.time() - t0

    rgb = rgb565_to_rgb888(raw, w, h)
    # ESP32 が返す cx/cy は回転補正後の論理座標なので、表示画像も同じ向きに回す。
    # 時計回り rotation° = numpy.rot90(k=-rotation/90) (numpy の正の k は反時計回り)
    if args.rotation:
        rgb = np.rot90(rgb, k=-(args.rotation // 90))
    h, w, _ = rgb.shape
    img = Image.fromarray(rgb, mode="RGB")
    if args.scale > 1:
        img = img.resize((w * args.scale, h * args.scale), Image.Resampling.NEAREST)

    draw = ImageDraw.Draw(img)
    s = args.scale
    # 画面三分割ガイド線 (LEFT / CENTER / RIGHT の境界: errX = +-0.25 -> x = 0.375w, 0.625w)
    for frac in (0.375, 0.625):
        gx = int(w * frac * s)
        draw.line([(gx, 0), (gx, h * s)], fill=(255, 255, 0), width=1)

    if cx >= 0 and cy >= 0:
        px, py = cx * s, cy * s
        r = 12
        draw.ellipse([(px - r, py - r), (px + r, py + r)], outline=(0, 255, 0), width=2)
        draw.line([(px - r - 4, py), (px + r + 4, py)], fill=(0, 255, 0), width=2)
        draw.line([(px, py - r - 4), (px, py + r + 4)], fill=(0, 255, 0), width=2)

    img.save(args.out)
    print(f"Saved {args.out} ({w}x{h} -> {w*s}x{h*s}) in {dt:.1f}s | ESP32 centroid=({cx}, {cy}), px={count}")


if __name__ == "__main__":
    main()
