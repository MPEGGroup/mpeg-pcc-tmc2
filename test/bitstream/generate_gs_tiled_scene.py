#!/usr/bin/env python3
"""Generate a deterministic GS scene for exercising atlas tile packing."""

import argparse
import math
import struct
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "output",
        type=Path,
        help="directory for the generated scene and importance scores",
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    count = 10000
    fields = (
        ["x", "y", "z", "nx", "ny", "nz"]
        + [f"f_dc_{i}" for i in range(3)]
        + [f"f_rest_{i}" for i in range(45)]
        + [
            "opacity",
            "scale_0",
            "scale_1",
            "scale_2",
            "rot_0",
            "rot_1",
            "rot_2",
            "rot_3",
        ]
    )
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        f"element vertex {count}\n"
        + "".join(f"property float {name}\n" for name in fields)
        + "end_header\n"
    )
    point = struct.Struct("<" + "f" * len(fields))
    with (args.output / "frame_0000.ply").open("wb") as stream:
        stream.write(header.encode("ascii"))
        for i in range(count):
            cluster = 0.0 if i < 7500 else 4.0
            x = cluster + (i % 23) * 0.001
            y = ((i // 23) % 23) * 0.001
            z = ((i // 529) % 5) * 0.001
            values = (
                [x, y, z, 0.0, 0.0, 1.0]
                + [0.1, 0.2, 0.3]
                + [0.01 * math.sin(i * 0.01 + j) for j in range(45)]
                + [0.5, -2.0, -2.0, -2.0, 1.0, 0.0, 0.0, 0.0]
            )
            stream.write(point.pack(*values))
    with (args.output / "frame_0000.impScores.txt").open("w") as stream:
        for i in range(count):
            stream.write(f"{1.0 + i / count:.8f}\n")


if __name__ == "__main__":
    main()
