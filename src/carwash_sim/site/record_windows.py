"""Capture only the Gazebo and RViz X11 backing pixmaps, including when obscured."""

import argparse
import ctypes as C
from ctypes.util import find_library
from pathlib import Path
import time

import cv2
import numpy as np


class Image(C.Structure):
    _fields_ = [
        ("width", C.c_int),
        ("height", C.c_int),
        ("offset", C.c_int),
        ("format", C.c_int),
        ("data", C.c_void_p),
        ("byte_order", C.c_int),
        ("bitmap_unit", C.c_int),
        ("bitmap_bit_order", C.c_int),
        ("bitmap_pad", C.c_int),
        ("depth", C.c_int),
        ("stride", C.c_int),
        ("bits", C.c_int),
    ]


def function(lib, name, args, result):
    f = getattr(lib, name)
    f.argtypes = args
    f.restype = result
    return f


class WindowCapture:
    def __init__(self, ids):
        x = C.CDLL(find_library("X11"))
        composite = C.CDLL(find_library("Xcomposite"))
        ptr, xid, integer, ui = C.c_void_p, C.c_ulong, C.c_int, C.c_uint
        self.display = function(x, "XOpenDisplay", [C.c_char_p], ptr)(None)
        if not self.display:
            raise RuntimeError("No X11 display for window capture")
        self.close_display = function(x, "XCloseDisplay", [ptr], integer)
        redirect = function(composite, "XCompositeRedirectWindow", [ptr, xid, integer], None)
        self.unredirect = function(
            composite, "XCompositeUnredirectWindow", [ptr, xid, integer], None
        )
        name_pixmap = function(composite, "XCompositeNameWindowPixmap", [ptr, xid], xid)
        self.release = function(x, "XFreePixmap", [ptr, xid], integer)
        self.read = function(
            x, "XGetImage", [ptr, xid, integer, integer, ui, ui, xid, integer], C.POINTER(Image)
        )
        self.destroy = function(x, "XDestroyImage", [C.POINTER(Image)], integer)
        geometry = function(
            x,
            "XGetGeometry",
            [
                ptr,
                xid,
                C.POINTER(xid),
                C.POINTER(integer),
                C.POINTER(integer),
                C.POINTER(ui),
                C.POINTER(ui),
                C.POINTER(ui),
                C.POINTER(ui),
            ],
            integer,
        )
        self.streams = []
        for win in ids:
            redirect(self.display, win, 0)
            pixmap = name_pixmap(self.display, win)
            w, h = ui(), ui()
            if not geometry(
                self.display,
                pixmap,
                C.byref(xid()),
                C.byref(integer()),
                C.byref(integer()),
                C.byref(w),
                C.byref(h),
                C.byref(ui()),
                C.byref(ui()),
            ):
                raise RuntimeError("Window backing pixmap is unavailable")
            self.streams.append((win, pixmap, w.value, h.value))

    def frame(self, stream):
        _, pixmap, w, h = stream
        img = self.read(self.display, pixmap, 0, 0, w, h, ~0, 2)
        if not img:
            raise RuntimeError("Cannot capture window contents")
        try:
            data = img.contents
            if data.bits != 32 or data.byte_order != 0:
                raise ValueError("Expected a 32-bit little-endian XImage")
            buf = C.string_at(data.data, data.stride * h)
            array = (
                np.frombuffer(buf, np.uint8).reshape(h, data.stride)[:, : 4 * w].reshape(h, w, 4)
            )
            return cv2.cvtColor(array, cv2.COLOR_BGRA2BGR)
        finally:
            self.destroy(img)

    def close(self):
        for win, pixmap, _, _ in self.streams:
            self.release(self.display, pixmap)
            self.unredirect(self.display, win, 0)
        self.close_display(self.display)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--gazebo-id", required=True, type=lambda x: int(x, 0))
    p.add_argument("--rviz-id", required=True, type=lambda x: int(x, 0))
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--seconds", type=float, default=0.0)
    a = p.parse_args()
    capture = WindowCapture([a.gazebo_id, a.rviz_id])
    writer = None
    try:
        start = time.monotonic()
        number = 0
        while True:
            imgs = [capture.frame(s) for s in capture.streams]
            if number == 0 or (a.seconds > 0 and number == 100):
                for name, img in zip(["gazebo", "rviz"], imgs):
                    cv2.imwrite(str(a.out / (name + ".png")), img)
            if not a.seconds:
                break
            thumbs = [cv2.resize(im, (round(im.shape[1] * 640 / im.shape[0]), 640)) for im in imgs]
            combined = np.hstack(thumbs)
            # Even dimensions for common video players.
            combined = combined[:, : combined.shape[1] // 2 * 2]
            if writer is None:
                writer = cv2.VideoWriter(
                    str(a.out / "navigation.mp4"),
                    cv2.VideoWriter_fourcc(*"mp4v"),
                    10,
                    (combined.shape[1], combined.shape[0]),
                )
                if not writer.isOpened():
                    raise RuntimeError("Cannot open navigation recording")
            writer.write(combined)
            number += 1
            if time.monotonic() - start >= a.seconds:
                break
            time.sleep(max(0, start + number / 10 - time.monotonic()))
    finally:
        if writer:
            writer.release()
        capture.close()


if __name__ == "__main__":
    main()
