#!/usr/bin/env python3
"""
polar_video.py - convert a video / GIF into polar frames for the holospin POV display.

Usage:
    python polar_video.py anim.gif
    python polar_video.py clip.mp4 --fps 10 --max-frames 200 --crop auto
    python polar_video.py clip.mp4 --split                  (one .bin per frame)
    python polar_video.py anim.gif --send COM5 --loop       (stream live to the ESP32)

Output (default): polar_<name>.anim.bin - frames laid back to back, each one
    0xAA 0x55, then [column][led][R,G,B]      (13826 bytes for 64x72)
i.e. every frame is exactly what polar.py makes and what the ESP32 receiver
expects. --split writes polar_<name>_NNNN.bin instead.

The firmware only holds ONE image, so playback means streaming frames over
serial. --send does that: it writes a frame, waits for the "OK" reply and
sleeps to keep the requested --fps. The real rate is capped by serial speed:
13826 bytes at 115200 baud is ~1.2 s per frame (~0.8 fps), because the
firmware opens Serial at 115200. Raise the baud in both places (e.g. 921600
-> ~6 fps, 2000000 -> ~14 fps) for smoother animation.

Crop / flip / reverse / gamma behave exactly like polar.py. Needs numpy and
Pillow; videos need opencv-python (cv2); --send needs pyserial.
"""
import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageSequence

HEADER = b"\xAA\x55"
WORK_SIZE = 512  # frames are shrunk to this many px before sampling (speed)
GIF_EXT = {".gif", ".webp", ".apng", ".png"}


# ---------------------------------------------------------------- reading --

def pil_frames(path):
    """Yield (RGB image, duration_ms) from an animated GIF/WebP/APNG."""
    img = Image.open(path)
    for fr in ImageSequence.Iterator(img):
        rgba = fr.convert("RGBA")
        bg = Image.new("RGB", rgba.size, (0, 0, 0))
        bg.paste(rgba, mask=rgba.getchannel("A"))
        yield bg, fr.info.get("duration", img.info.get("duration", 100))


def cv_frames(path):
    """Yield (RGB image, source_fps) from a video file."""
    try:
        import cv2
    except ImportError:
        sys.exit("videos need opencv: pip install opencv-python")
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        sys.exit(f"cannot open {path}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 25.0
    try:
        while True:
            ok, bgr = cap.read()
            if not ok:
                break
            yield Image.fromarray(bgr[:, :, ::-1]), fps
    finally:
        cap.release()


def read_frames(path, out_fps, max_frames):
    """Yield RGB frames resampled to out_fps (None = keep source timing)."""
    if path.suffix.lower() in GIF_EXT:
        # GIF frames have individual durations, so resample by accumulated time
        frames = list(pil_frames(path))
        total = sum(max(d, 1) for _, d in frames) / 1000.0
        if out_fps is None:
            out_fps = len(frames) / total if total else 10.0
        n_out = max(1, int(total * out_fps))
        starts, t = [], 0.0
        for _, d in frames:
            starts.append(t)
            t += max(d, 1) / 1000.0
        idx = 0
        for i in range(n_out):
            ts = i / out_fps
            while idx + 1 < len(frames) and starts[idx + 1] <= ts:
                idx += 1
            yield frames[idx][0]
            if max_frames and i + 1 >= max_frames:
                return
        return

    count, next_t, t = 0, 0.0, 0.0
    for im, src_fps in cv_frames(path):
        step = 1.0 / (out_fps or src_fps)
        if t + 1e-9 >= next_t:
            yield im
            count += 1
            next_t += step
            if max_frames and count >= max_frames:
                return
        t += 1.0 / src_fps


# ---------------------------------------------------------------- mapping --

def square_canvas(img, crop):
    """Square canvas whose inscribed circle is the polar disc (same as polar.py)."""
    w, h = img.size
    if crop == "width":
        d = w
    elif crop == "height":
        d = h
    elif crop == "auto":
        d = min(w, h)
    else:  # fit
        d = math.ceil(math.hypot(w, h))
    left, top = (w - d) // 2, (h - d) // 2
    return img.crop((left, top, left + d, top + d))  # outside -> black


class PolarMapper:
    """Precomputes pixel -> (column, led) once, then converts frames fast."""

    def __init__(self, size, cols, leds, flip, reverse, gamma):
        self.cols, self.leds, self.size = cols, leds, size
        R = size / 2
        ys, xs = np.mgrid[0:size, 0:size]
        dx = (xs + 0.5) - R
        dy = R - (ys + 0.5)
        rho = np.hypot(dx, dy)
        inside = rho < R
        led = np.minimum((rho / R * leds).astype(np.int64), leds - 1)
        if reverse:
            led = leds - 1 - led
        ang = np.arctan2(dy, dx)
        if flip:
            ang = -ang
        col = (np.floor((ang % (2 * math.pi)) / (2 * math.pi) * cols)
               .astype(np.int64) % cols)
        cell = (col * leds + led)
        self.mask = inside.ravel()
        self.cell = cell.ravel()[self.mask]
        self.n = cols * leds
        self.count = np.bincount(self.cell, minlength=self.n)
        # cells that got no pixel: sample their centre pixel instead
        empty = np.nonzero(self.count == 0)[0]
        c, l = np.divmod(empty, leds)
        if reverse:
            l = leds - 1 - l
        a = (c + 0.5) / cols * 2 * math.pi
        if flip:
            a = -a
        rr = (l + 0.5) / leds * R
        px = np.clip((R + rr * np.cos(a)).astype(int), 0, size - 1)
        py = np.clip((R - rr * np.sin(a)).astype(int), 0, size - 1)
        self.empty, self.empty_idx = empty, py * size + px
        self.lut = np.array([round(255 * (i / 255) ** gamma) for i in range(256)],
                            dtype=np.uint8)

    def convert(self, canvas):
        if canvas.size != (self.size, self.size):
            canvas = canvas.resize((self.size, self.size), Image.LANCZOS)
        pix = np.asarray(canvas, dtype=np.float64).reshape(-1, 3)
        out = np.zeros((self.n, 3))
        inside = pix[self.mask]
        for ch in range(3):
            out[:, ch] = np.bincount(self.cell, weights=inside[:, ch],
                                     minlength=self.n)
        nz = self.count > 0
        out[nz] /= self.count[nz, None]
        if len(self.empty):
            out[self.empty] = pix[self.empty_idx]
        return self.lut[np.rint(out).astype(np.uint8)].tobytes()


# ------------------------------------------------------------------- main --

def send_stream(port, baud, frames, fps, loop):
    try:
        import serial
    except ImportError:
        sys.exit("--send needs pyserial: pip install pyserial")
    ser = serial.Serial(port, baud, timeout=2)
    time.sleep(2)  # ESP32 resets when the port opens
    ser.reset_input_buffer()
    period = 1.0 / fps if fps else 0.0
    print(f"streaming {len(frames)} frames to {port} @ {baud} baud (Ctrl+C stops)")
    try:
        while True:
            for i, fr in enumerate(frames):
                t0 = time.time()
                ser.write(fr)
                # the firmware prints RPM lines too, so wait for the OK line
                deadline = time.time() + 5
                while time.time() < deadline:
                    if ser.readline().strip() == b"OK":
                        break
                else:
                    print(f"frame {i}: no OK from device", file=sys.stderr)
                rest = period - (time.time() - t0)
                if rest > 0:
                    time.sleep(rest)
            if not loop:
                break
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


def main():
    ap = argparse.ArgumentParser(description="Video/GIF -> polar frames for the holospin display")
    ap.add_argument("file", help="input video or animated image (mp4, avi, mov, mkv, gif, webp, ...)")
    ap.add_argument("-c", "--cols", type=int, default=64, help="columns around the circle (ImageColums)")
    ap.add_argument("-l", "--leds", type=int, default=72, help="LEDs per strip (LedAmount)")
    ap.add_argument("--crop", choices=["width", "height", "auto", "fit"], default="auto")
    ap.add_argument("--gamma", type=float, default=2.2, help="LED gamma, 1.0 to disable")
    ap.add_argument("--flip", action="store_true", help="mirror the image")
    ap.add_argument("--reverse", action="store_true", help="LED 0 at the outer edge instead of the center")
    ap.add_argument("--fps", type=float, default=None, help="output frame rate (default: source rate)")
    ap.add_argument("--max-frames", type=int, default=0, help="stop after N frames (0 = all)")
    ap.add_argument("--split", action="store_true", help="write one .bin per frame instead of one file")
    ap.add_argument("--send", metavar="PORT", help="stream frames to the ESP32 on this serial port")
    ap.add_argument("--baud", type=int, default=115200, help="serial baud rate (must match the firmware)")
    ap.add_argument("--loop", action="store_true", help="with --send: repeat forever")
    args = ap.parse_args()

    if args.cols < 1 or args.leds < 1:
        sys.exit("cols and leds must be at least 1")

    src = Path(args.file)
    if not src.exists():
        sys.exit(f"no such file: {src}")

    mapper, frames = None, []
    for img in read_frames(src, args.fps, args.max_frames):
        canvas = square_canvas(img, args.crop)
        if mapper is None:
            size = min(canvas.width, WORK_SIZE)
            mapper = PolarMapper(size, args.cols, args.leds, args.flip,
                                 args.reverse, args.gamma)
        frames.append(HEADER + mapper.convert(canvas))
        if len(frames) % 10 == 0:
            print(f"\r{len(frames)} frames...", end="", file=sys.stderr, flush=True)
    if not frames:
        sys.exit("no frames decoded")
    print(f"\r{len(frames)} frames converted", file=sys.stderr)

    if args.split:
        for i, fr in enumerate(frames):
            src.with_name(f"polar_{src.stem}_{i:04d}.bin").write_bytes(fr)
        print(f"wrote {len(frames)} files polar_{src.stem}_NNNN.bin "
              f"({len(frames[0])} bytes each)")
    else:
        out = src.with_name(f"polar_{src.stem}.anim.bin")
        out.write_bytes(b"".join(frames))
        print(f"wrote {out} ({len(frames)} frames x {len(frames[0])} bytes)")

    if args.send:
        send_stream(args.send, args.baud, frames, args.fps, args.loop)


if __name__ == "__main__":
    main()
