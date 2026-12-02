"""Pure-Python + NumPy standard 24-bit RGB PNG encoder/decoder (zero external DLL dependencies)."""

from __future__ import annotations

from pathlib import Path
import struct
import sys
import types
import zlib

import numpy as np

PNG_SIG = b"\x89PNG\r\n\x1a\n"


def _chunk(tag: bytes, data: bytes) -> bytes:
    crc = zlib.crc32(tag + data) & 0xFFFFFFFF
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)


def write_rgb_png(path: str | Path, rgb: np.ndarray) -> None:
    arr = np.asarray(rgb, dtype=np.uint8)
    if arr.ndim != 3 or arr.shape[2] != 3:
        raise ValueError(f"Expected HxWx3 uint8 RGB array, got {arr.shape}")
    h, w, _ = arr.shape
    # Prepend filter-type 0 byte to each scanline
    scanlines = np.concatenate(
        [np.zeros((h, 1), dtype=np.uint8), arr.reshape(h, w * 3)], axis=1
    ).tobytes()
    ihdr = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    payload = PNG_SIG + _chunk(b"IHDR", ihdr) + _chunk(b"IDAT", zlib.compress(scanlines, 1)) + _chunk(b"IEND", b"")
    Path(path).write_bytes(payload)


def read_rgb_png(path: str | Path) -> np.ndarray:
    raw = Path(path).read_bytes()
    if not raw.startswith(PNG_SIG):
        raise ValueError(f"Not a valid PNG file: {path}")
    pos = 8
    w = h = 0
    idat_parts: list[bytes] = []
    while pos < len(raw):
        length = struct.unpack(">I", raw[pos : pos + 4])[0]
        tag = raw[pos + 4 : pos + 8]
        chunk_data = raw[pos + 8 : pos + 8 + length]
        pos += 12 + length
        if tag == b"IHDR":
            w, h, bit_depth, color_type, *_ = struct.unpack(">IIBBBBB", chunk_data)
            if bit_depth != 8 or color_type not in (2, 6):
                raise ValueError(f"Unsupported PNG format bit_depth={bit_depth} color_type={color_type}")
            channels = 3 if color_type == 2 else 4
        elif tag == b"IDAT":
            idat_parts.append(chunk_data)
        elif tag == b"IEND":
            break
    decompressed = zlib.decompress(b"".join(idat_parts))
    stride = w * channels
    out = np.zeros((h, stride), dtype=np.uint8)
    offset = 0
    for r in range(h):
        ftype = decompressed[offset]
        row = np.frombuffer(decompressed, dtype=np.uint8, count=stride, offset=offset + 1).copy()
        offset += 1 + stride
        if ftype == 1:  # Sub
            for c in range(channels, stride):
                row[c] = (int(row[c]) + int(row[c - channels])) & 0xFF
        elif ftype == 2 and r > 0:  # Up
            row = ((row.astype(np.int32) + out[r - 1].astype(np.int32)) & 0xFF).astype(np.uint8)
        out[r] = row
    img = out.reshape(h, w, channels)
    return img[:, :, :3]


class _ShimImage:
    def __init__(self, arr: np.ndarray) -> None:
        self.arr = np.asarray(arr, dtype=np.uint8).copy()

    @property
    def width(self) -> int:
        return int(self.arr.shape[1])

    @property
    def height(self) -> int:
        return int(self.arr.shape[0])

    @staticmethod
    def fromarray(arr: np.ndarray) -> _ShimImage:
        return _ShimImage(arr)

    def thumbnail(self, size: tuple[int, int]) -> None:
        del size

    def save(self, path: str | Path, **kwargs) -> None:
        del kwargs
        write_rgb_png(path, self.arr)


class _ShimDraw:
    def __init__(self, image: _ShimImage) -> None:
        self.img = image

    def rectangle(self, box, outline=None, fill=None, width: int = 1) -> None:
        x0, y0, x1, y1 = [int(v) for v in box]
        h, w, _ = self.img.arr.shape
        x0, x1 = max(0, min(x0, w - 1)), max(0, min(x1, w - 1))
        y0, y1 = max(0, min(y0, h - 1)), max(0, min(y1, h - 1))
        if x1 <= x0 or y1 <= y0:
            return
        if fill is not None:
            self.img.arr[y0 : y1 + 1, x0 : x1 + 1] = fill
        if outline is not None:
            t = max(1, int(width))
            self.img.arr[y0 : min(h, y0 + t), x0 : x1 + 1] = outline
            self.img.arr[max(0, y1 - t + 1) : y1 + 1, x0 : x1 + 1] = outline
            self.img.arr[y0 : y1 + 1, x0 : min(w, x0 + t)] = outline
            self.img.arr[y0 : y1 + 1, max(0, x1 - t + 1) : x1 + 1] = outline

    def text(self, xy, text: str, fill=(255, 255, 255)) -> None:
        del xy, text, fill


def install_png_shims() -> None:
    """Install lightweight PIL + imageio shims when native C DLLs are unavailable."""
    imageio_v2 = types.ModuleType("imageio.v2")
    imageio_v2.imwrite = lambda uri, im, **kw: write_rgb_png(uri, im)
    imageio_root = types.ModuleType("imageio")
    imageio_root.v2 = imageio_v2
    sys.modules["imageio"] = imageio_root
    sys.modules["imageio.v2"] = imageio_v2

    pil_image_mod = types.ModuleType("PIL.Image")
    pil_image_mod.fromarray = _ShimImage.fromarray
    pil_draw_mod = types.ModuleType("PIL.ImageDraw")
    pil_draw_mod.Draw = _ShimDraw
    pil_root = types.ModuleType("PIL")
    pil_root.Image = pil_image_mod
    pil_root.ImageDraw = pil_draw_mod
    sys.modules["PIL"] = pil_root
    sys.modules["PIL.Image"] = pil_image_mod
    sys.modules["PIL.ImageDraw"] = pil_draw_mod
