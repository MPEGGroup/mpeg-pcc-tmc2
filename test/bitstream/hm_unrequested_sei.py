import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile


def sei_payload_types(data):
    starts = list(re.finditer(b"\x00\x00(?:\x00)?\x01", data))
    if not starts:
        raise ValueError("No Annex B NAL units found")
    result = []
    nal_types = []
    for i, start in enumerate(starts):
        end = starts[i + 1].start() if i + 1 < len(starts) else len(data)
        nal = data[start.end() : end]
        if len(nal) < 2:
            raise ValueError("Truncated NAL unit")
        nal_type = (nal[0] >> 1) & 63
        nal_types.append(nal_type)
        if nal_type not in (39, 40):
            continue
        rbsp = re.sub(b"\x00\x00\x03", b"\x00\x00", nal[2:])
        pos = 0
        while pos < len(rbsp) and rbsp[pos:] != b"\x80":
            payload_type = 0
            while pos < len(rbsp) and rbsp[pos] == 255:
                payload_type += 255
                pos += 1
            if pos >= len(rbsp):
                raise ValueError("Truncated SEI payload type")
            payload_type += rbsp[pos]
            pos += 1
            size = 0
            while pos < len(rbsp) and rbsp[pos] == 255:
                size += 255
                pos += 1
            if pos >= len(rbsp):
                raise ValueError("Truncated SEI payload size")
            size += rbsp[pos]
            pos += 1
            if pos + size > len(rbsp):
                raise ValueError("Truncated SEI payload")
            result.append((nal_type, payload_type))
            pos += size
    if not any(nal_type < 32 for nal_type in nal_types):
        raise ValueError("No coded picture found")
    return result


def main():
    encoder, config = map(os.path.abspath, sys.argv[1:])
    with tempfile.TemporaryDirectory(prefix="tmc2-hm-sei-") as directory:
        directory = Path(directory)
        outputs = []
        for i in range(2):
            source = directory / f"source{i}.yuv"
            source.write_bytes(
                bytes((x * 13 + y * 7) % 256 for y in range(64) for x in range(64))
                + bytes([128]) * (64 * 64 // 2)
            )
            command = [
                encoder,
                f"--srcVideo={source}",
                "--codecId=4",
                "--width=64",
                "--height=64",
                "--nbyte=1",
                f"--encoderParameters={config}",
            ]
            result = subprocess.run(
                command,
                cwd=directory,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=50,
            )
            if result.returncode:
                raise RuntimeError(f"HM encoder failed:\n{result.stdout}")
            output = source.with_suffix(".bin").read_bytes()
            payloads = sei_payload_types(output)
            if any(nal == 39 and payload in (144, 148) for nal, payload in payloads):
                raise AssertionError(f"Unexpected CLL/ambient SEI: {payloads}")
            if (40, 132) not in payloads:
                raise AssertionError(
                    f"Requested decoded-picture-hash SEI missing: {payloads}"
                )
            outputs.append(output)
        if outputs[0] != outputs[1]:
            raise AssertionError("Independent HM encodes produced different bitstreams")


if __name__ == "__main__":
    main()
