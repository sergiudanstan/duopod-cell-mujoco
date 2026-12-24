"""Rendering-only RGB overlay and file encoders (no simulation dependency)."""
from contextlib import contextmanager
from functools import lru_cache

import imageio_ffmpeg
import numpy as np
import skia


def _rgbx(img):
    rgb = np.asarray(img)
    if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8:
        raise ValueError("expected uint8 RGB image")
    rgba = np.empty((*rgb.shape[:2], 4), dtype=np.uint8)
    rgba[..., :3] = rgb
    rgba[..., 3] = 255
    return rgba


@lru_cache(maxsize=2)
def _font(size):
    for path in ("/System/Library/Fonts/Supplemental/Arial.ttf", "/System/Library/Fonts/Helvetica.ttc"):
        face = skia.Typeface.MakeFromFile(path)
        if face is not None:
            break
    else:
        face = skia.FontMgr.RefDefault().matchFamilyStyle(None, skia.FontStyle.Normal())
    if face is None:
        raise RuntimeError("no system font available for the render overlay")
    font = skia.Font(face, size)
    font.setEdging(skia.Font.kAntiAlias)
    return font


def draw_overlay(img, rows):
    """Draw original panel and text on a copy of an RGB image."""
    rgba = _rgbx(img)
    h, w = rgba.shape[:2]
    info = skia.ImageInfo.Make(w, h, skia.kRGB_888x_ColorType, skia.kOpaque_AlphaType)
    surface = skia.Surface.MakeRasterDirect(info, rgba, rgba.strides[0])
    if surface is None:
        raise RuntimeError("cannot allocate RGB drawing surface")
    canvas = surface.getCanvas()
    canvas.drawRoundRect(skia.Rect.MakeLTRB(16, 16, 641, 151), 12, 12,
                         skia.Paint(AntiAlias=True, Color=skia.ColorSetARGB(215, 255, 255, 255)))
    for y, text, size, gray in rows:
        font = _font(size)
        baseline = y - font.getMetrics().fAscent
        canvas.drawString(text, 32, baseline, font,
                          skia.Paint(AntiAlias=True, Color=skia.ColorSetARGB(255, gray, gray, gray)))
    return np.ascontiguousarray(rgba[..., :3])


def write_png(path, img):
    rgba = _rgbx(img)
    image = skia.Image.fromarray(rgba, colorType=skia.kRGB_888x_ColorType,
                                 alphaType=skia.kOpaque_AlphaType)
    data = image.encodeToData(skia.kPNG, 100)
    if data is None:
        raise RuntimeError("PNG encoding failed")
    path.write_bytes(bytes(data))


@contextmanager
def video_writer(path, width, height, fps):
    """Open the same RGB24 -> H.264 YUV420p stream used by imageio's ffmpeg plugin."""
    writer = imageio_ffmpeg.write_frames(str(path), (width, height), fps=fps, codec="libx264",
                                       quality=8, macro_block_size=1, pix_fmt_in="rgb24",
                                       pix_fmt_out="yuv420p")
    try:
        writer.send(None)
        yield writer.send
    finally:
        writer.close()
