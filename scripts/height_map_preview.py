#!/usr/bin/env python3
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Render a policy's published elevation grid to a 480x288 BGR24 video pipe."""
import argparse
import json
import struct
import sys

import numpy as np
import yaml
import zmq


def decode(packet, grid, clock):
    if len(packet) < 4:
        raise ValueError("short grid")
    n, = struct.unpack_from("<I", packet)
    if not 0 < n <= 4096 or 4+n > len(packet):
        raise ValueError("bad grid header")
    h = json.loads(packet[4:4+n])
    rows, cols = grid["rows"], grid["cols"]
    if not (h["version"] == 1 and h["clock"] == clock and h["frame"] == grid["frame_id"] and
            h["profile"] == "height-map-v1" and
            h["unit"] == "m" and h["dtype"] == "float32le" and h["rows"] == rows and h["cols"] == cols and
            0 < rows*cols <= 4096 and all(abs(h[k]-grid[k]) < 1e-6
                                          for k in ("resolution_m", "origin_x_m", "origin_y_m")) and
            len(packet) == 4+n+4*rows*cols):
        raise ValueError("incompatible grid")
    return np.frombuffer(packet, "<f4", offset=4+n).reshape(rows, cols)


def render(heights, grid):
    import cv2
    rows, cols = heights.shape
    res = grid["resolution_m"]
    valid = np.isfinite(heights)
    image = np.full((288, 480, 3), (36, 31, 28), np.uint8)
    if valid.any():
        centre = np.rint(-np.array([grid["origin_x_m"], grid["origin_y_m"]])/res).astype(int)
        zero = (heights[tuple(centre)] if all(0 <= c < size for c, size in zip(centre, heights.shape))
                and valid[tuple(centre)] else np.median(heights[valid]))
        z = np.where(valid, heights-zero, 0.)
        scale = min(415/((rows+.65*cols)*res), 185/(.26*(rows+cols)*res+np.ptp(z[valid])+.01))
        x, y = np.indices((rows, cols))
        px = 240 + scale*res*((x-(rows-1)/2)-.65*(y-(cols-1)/2))
        py = -scale*(.26*res*(x+y)+z)
        py += 148-(py[valid].min()+py[valid].max())/2
        u = np.array([1., -.26])*scale*res*.47
        v = np.array([-.65, -.26])*scale*res*.47
        points = np.rint(np.stack((px, py), axis=-1)[:, :, None, :]+np.array([-u-v, u-v, u+v, -u+v])).astype("int32")
        level = np.clip(np.rint(z*180+125), 0, 255).astype(np.uint8)
        colors = cv2.applyColorMap(level, cv2.COLORMAP_VIRIDIS).reshape(-1, 3).tolist()
        for i in range(rows-1, -1, -1):
            for j in np.flatnonzero(valid[i])[::-1]:
                cv2.fillConvexPoly(image, points[i, j], colors[i*cols+j])
    cv2.putText(image, "LOCAL ELEVATION   +X front: upper right", (12, 22),
                cv2.FONT_HERSHEY_SIMPLEX, .49, (230, 230, 230), 1, cv2.LINE_AA)
    cv2.putText(image, f"{rows} x {cols}   {res*100:g} cm/cell   blank: unknown", (12, 277),
                cv2.FONT_HERSHEY_SIMPLEX, .47, (220, 220, 220), 1, cv2.LINE_AA)
    return image


def main():
    import cv2
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config")
    parser.add_argument("grid")
    parser.add_argument("mode", choices=("sim", "real"))
    args = parser.parse_args()
    with open(args.config, encoding="utf-8") as f:
        grid = yaml.safe_load(f)["perception"][args.grid]
    sim = args.mode == "sim"
    cv2.setNumThreads(1)
    with zmq.Context() as ctx, ctx.socket(zmq.SUB) as sub:
        sub.setsockopt(zmq.CONFLATE, 1)
        sub.setsockopt(zmq.MAXMSGSIZE, 4096*8+4100)
        sub.setsockopt(zmq.SUBSCRIBE, b"")
        sub.connect(grid.get("sim_endpoint", grid["endpoint"]) if sim else grid["endpoint"])
        while True:
            packet = sub.recv()
            try:
                heights = decode(packet, grid, "sim" if sim else grid.get("clock", "robot"))
            except (TypeError, KeyError, ValueError, OverflowError):
                continue
            sys.stdout.buffer.write(render(heights, grid).tobytes())


if __name__ == "__main__":
    try:
        main()
    except (BrokenPipeError, KeyboardInterrupt):
        pass
