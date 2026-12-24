#!/usr/bin/env python3
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Stream either paired RGB-D panels or the original RGB camera frames to the video encoder."""
import argparse
import json
import struct
import sys

import cv2
import numpy as np
import zmq


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("endpoint")
    parser.add_argument("--rgb", nargs=3, metavar=("NAME", "WIDTH", "HEIGHT"))
    args = parser.parse_args()
    if args.rgb:
        name, width, height = args.rgb[0], int(args.rgb[1]), int(args.rgb[2])
    cv2.setNumThreads(1)
    with zmq.Context() as context, context.socket(zmq.SUB) as sub:
        sub.setsockopt(zmq.LINGER, 0)
        sub.setsockopt(zmq.CONFLATE, 1)
        sub.setsockopt(zmq.SUBSCRIBE, b"")
        sub.connect(args.endpoint)
        while True:
            packet = sub.recv()
            if len(packet) < 4:
                continue
            start = 4 + struct.unpack_from("<I", packet)[0]
            if args.rgb:
                # perception::CameraFrame already uses top-down RGB8. No flip or depth panel.
                if start > 8196 or len(packet) != start + width * height * 3:
                    continue
                try:
                    header = json.loads(packet[4:start])
                except (ValueError, UnicodeError):
                    continue
                if (isinstance(header, dict) and header.get("kind") == "camera" and header.get("version") == 1
                        and header.get("encoding") == "rgb8" and header.get("name") == name
                        and header.get("width") == width and header.get("height") == height):
                    sys.stdout.buffer.write(packet[start:])
                continue
            color = start + 64 * 36 * 4
            if start > 4100 or len(packet) != color + 320 * 180 * 3:
                continue
            depth = np.frombuffer(packet, "<f4", 64 * 36, start).reshape(36, 64)
            rgb = np.frombuffer(packet, np.uint8, offset=color).reshape(180, 320, 3)
            valid = np.isfinite(depth) & (depth > 0)
            scale = np.rint(255 * (1 - np.clip(np.where(valid, depth, 2.5) / 2.5, 0, 1)))
            colored = cv2.applyColorMap(scale.astype(np.uint8), cv2.COLORMAP_JET)
            colored[~valid] = 0
            panel = cv2.resize(colored, (320, 180), interpolation=cv2.INTER_NEAREST)
            sys.stdout.buffer.write(np.hstack((rgb[::-1, :, ::-1], panel)).tobytes())


if __name__ == "__main__":
    try:
        main()
    except (BrokenPipeError, KeyboardInterrupt):
        pass
