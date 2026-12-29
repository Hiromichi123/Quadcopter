"""Generate the same RGBA net weave for OGRE, Three.js and Unreal. No asset downloads."""
import struct
import zlib


def chunk(kind, data):
    return (struct.pack(">I", len(data)) + kind + data
            + struct.pack(">I", zlib.crc32(kind + data)))


def weave(out, columns, rows, overhead=False):
    # 32 texels per ~80 mm pitch. The holes have zero alpha, including at grazing angles.
    pitch = 32
    w, h = columns*pitch, rows*pitch
    fiber = bytes((20, 66, 74, 86 if overhead else 183))
    knot = bytes((17, 49, 58, 125 if overhead else 235))
    hole = fiber[:3] + bytes(1)
    amber = bytes((238, 166, 51, 205))
    tile = []
    for y in range(pitch):
        row = []
        for x in range(pitch):
            a, b = min(x, pitch-1-x), min(y, pitch-1-y)
            row.append(knot if max(a,b)<2 else fiber if min(a,b)==0 else hole)
        tile.append(b"".join(row)*columns)
    band = amber*w
    data = b"".join(b"\0" + (band if y<5 or y>=h-5 else tile[y%pitch]) for y in range(h))
    header = struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0)
    out.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header)
                    + chunk(b"IDAT", zlib.compress(data, 9)) + chunk(b"IEND", b""))


def generate(folder):
    weave(folder/"net_long.png", 64, 33)
    weave(folder/"net_short.png", 51, 33)
    weave(folder/"net_top.png", 64, 51, True)
