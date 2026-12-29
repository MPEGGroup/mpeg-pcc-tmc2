#!/usr/bin/env python3
"""Independent structural checker for GS V3C streams.

Uses only the syntax trace of the v3c-cpp-coder parser (parse_v3c_sample_stream)
and the raw HEVC SPS of the video sub-bitstreams; no TMC2 code is used. Checks
the atlas tile partitioning, that raw patches lie inside their tile without
overlap and are covered by packed geometry regions, that packed regions lie in
their tile and packed map without overlap, and that every video fits the HEVC
level it signals and, unless disabled, the packed-video size limit.
"""

import argparse
import re
import subprocess
import sys
from collections import defaultdict

LINE_RE = re.compile(r"^(\d+)\.\d+:\s+(\w+)((?:\[\s*\d+\s*\])*)\s*=\s*(-?\d+)")
PAYLOAD_RE = re.compile(r"^(\d+)\.\d+:\s+v3c_unit_payload\((\d+)\)")
TYPE_NAMES = {0: "occupancy", 1: "geometry", 2: "attribute"}
# HEVC MaxLumaPs per general_level_idc (Table A.8).
HEVC_MAX_LUMA_PS = {
    30: 36864,
    60: 122880,
    63: 245760,
    90: 552960,
    93: 983040,
    120: 2228224,
    123: 2228224,
    150: 8912896,
    153: 8912896,
    156: 8912896,
    180: 35651584,
    183: 35651584,
    186: 35651584,
}


class Bits:
    def __init__(self, data):
        self.d, self.p = data, 0

    def u(self, n):
        v = 0
        for _ in range(n):
            v = (v << 1) | ((self.d[self.p >> 3] >> (7 - (self.p & 7))) & 1)
            self.p += 1
        return v

    def ue(self):
        z = 0
        while self.u(1) == 0:
            z += 1
        return (1 << z) - 1 + self.u(z)


def rbsp(nal):
    out, zeros = bytearray(), 0
    for b in nal:
        if zeros >= 2 and b == 3:
            zeros = 0
            continue
        out.append(b)
        zeros = zeros + 1 if b == 0 else 0
    return bytes(out)


def hevc_sps(payload):
    pos = 0
    while pos + 4 <= len(payload):
        n = int.from_bytes(payload[pos : pos + 4], "big")
        nal = payload[pos + 4 : pos + 4 + n]
        pos += 4 + n
        if not nal or ((nal[0] >> 1) & 0x3F) != 33:
            continue
        b = Bits(rbsp(nal[2:]))
        b.u(4)
        msl = b.u(3)
        b.u(1)
        b.u(8)
        b.u(32)
        b.u(48)
        level = b.u(8)
        prof = [(b.u(1), b.u(1)) for _ in range(msl)]
        if msl > 0:
            b.u(2 * (8 - msl))
        for pp, lp in prof:
            b.u(88 if pp else 0)
            b.u(8 if lp else 0)
        b.ue()
        cf = b.ue()
        if cf == 3:
            b.u(1)
        w, h = b.ue(), b.ue()
        return w, h, level
    return None


def partitions(n, minus1, total):
    pos, size = [0], []
    for i in range(n - 1):
        size.append((minus1[i] + 1) * 64)
        pos.append(pos[-1] + size[-1])
    size.append(total - pos[-1])
    return pos, size


def overlap(a, b):
    return (
        a[0] < b[0] + b[2]
        and b[0] < a[0] + a[2]
        and a[1] < b[1] + b[3]
        and b[1] < a[1] + a[3]
    )


def occupied(rect, points, blk, method):
    # Sequential raw-patch arrangement fills 3 * points samples in raster order; the
    # rest of the last row is unused and may be used by a later patch.
    x, y, w, h = rect
    if method != 0 or blk != 1:
        return [rect], w * h >= 3 * points
    rows, rest = divmod(3 * points, w)
    rects = [(x, y, w, rows)] if rows else []
    if rest:
        rects.append((x, y + rows, rest, 1))
    return rects, rows + (rest > 0) <= h


def covered(rect, rects):
    xs = sorted(
        {rect[0], rect[0] + rect[2]}
        | {
            v
            for r in rects
            for v in (r[0], r[0] + r[2])
            if rect[0] < v < rect[0] + rect[2]
        }
    )
    ys = sorted(
        {rect[1], rect[1] + rect[3]}
        | {
            v
            for r in rects
            for v in (r[1], r[1] + r[3])
            if rect[1] < v < rect[1] + rect[3]
        }
    )
    for x0, x1 in zip(xs, xs[1:]):
        for y0, y1 in zip(ys, ys[1:]):
            if not any(
                r[0] <= x0 and x1 <= r[0] + r[2] and r[1] <= y0 and y1 <= r[1] + r[3]
                for r in rects
            ):
                return False
    return True


def check(stream, parser, max_w, max_h):
    errors, info = [], {}
    trace = subprocess.run([parser, stream], capture_output=True, text=True)
    if trace.returncode != 0 or re.search(
        r"error|fail|exception", trace.stdout + trace.stderr, re.I
    ):
        errors.append(f"parser rc={trace.returncode} or reported an error")
    data = open(stream, "rb").read()

    v = {}
    regions = defaultdict(dict)
    asps, afti = {}, {}
    tiles_frames, cur_frame, cur_tile = [], None, None
    patches = defaultdict(list)
    pvd, cur_pmi, cur_type = [], None, None
    patch_cur = {}
    method = 0
    for line in trace.stdout.splitlines():
        m = PAYLOAD_RE.match(line)
        if m:
            if cur_type in (2, 3, 4, 5):
                key = cur_pmi if cur_type == 5 else "vuh%d" % cur_type
                pvd.append(
                    (key, data[int(m.group(1)) : int(m.group(1)) + int(m.group(2))])
                )
            continue
        m = LINE_RE.match(line)
        if not m:
            continue
        name, idx, val = (
            m.group(2),
            [int(x) for x in re.findall(r"\d+", m.group(3))],
            int(m.group(4)),
        )
        if name == "vuh_unit_type":
            cur_type, cur_pmi = val, 0
        elif name == "vuh_packed_map_index":
            cur_pmi = val
        elif name.startswith("pin_region_") and len(idx) == 2:
            regions[idx[1]][name[len("pin_region_") :]] = val
        elif name.startswith(
            (
                "vps_frame_",
                "vps_packed_video_present_flag",
                "pin_packed_maps_count",
                "pin_regions_count",
            )
        ):
            v[name] = val
        elif name.startswith("asps_"):
            asps[name] = val
        elif name == "aaps_vpcc_gs_data_arrangement_method":
            method = val
        elif name.startswith("afti_"):
            (
                afti.setdefault(name, []).append(val)
                if idx
                else afti.__setitem__(name, val)
            )
        elif name == "ath_atlas_frame_parameter_set_id":
            cur_tile = 0
        elif name == "ath_id":
            cur_tile = val
        elif name == "ath_atlas_frm_order_cnt_lsb":
            if cur_frame != val or cur_tile in tiles_frames[-1][1]:
                tiles_frames.append((val, []))
                cur_frame = val
            tiles_frames[-1][1].append(cur_tile)
        elif name.startswith("rpdu_"):
            patch_cur[name] = val
            if name == "rpdu_points_minus1":
                patches[(len(tiles_frames) - 1, cur_tile)].append(dict(patch_cur))
                patch_cur.clear()

    fw, fh = asps["asps_frame_width"], asps["asps_frame_height"]
    blk = 1 << asps.get("asps_log2_patch_packing_block_size", 0)
    if afti.get("afti_single_tile_in_atlas_frame_flag", 1):
        tile_rects = [(0, 0, fw, fh)]
    else:
        if (
            afti["afti_uniform_partition_spacing_flag"]
            or not afti["afti_single_partition_per_tile_flag"]
        ):
            errors.append(
                "checker only supports explicit spacing with one partition per tile"
            )
            return errors, info
        nc, nr = (
            afti["afti_num_partition_columns_minus1"] + 1,
            afti["afti_num_partition_rows_minus1"] + 1,
        )
        px, pw = partitions(nc, afti.get("afti_partition_column_width_minus1", []), fw)
        py, ph = partitions(nr, afti.get("afti_partition_row_height_minus1", []), fh)
        if any(s < 64 or s % blk for s in pw + ph):
            errors.append(
                f"partition sizes {pw}x{ph} violate >=64 / block-size multiple"
            )
        tile_rects = [
            (px[c], py[r], pw[c], ph[r]) for r in range(nr) for c in range(nc)
        ]
    info["atlas"] = f"{fw}x{fh}"
    info["tiles"] = len(tile_rects)
    if (v.get("vps_frame_width", fw), v.get("vps_frame_height", fh)) != (fw, fh):
        errors.append("VPS frame size differs from ASPS")

    for f, (_, ids) in enumerate(tiles_frames):
        if sorted(ids) != list(range(len(tile_rects))):
            errors.append(
                f"frame {f}: tile layer IDs {ids} != 0..{len(tile_rects) - 1}"
            )
    info["frames"] = len(tiles_frames)

    npatch = 0
    for (f, t), plist in patches.items():
        tx, ty, tw, th = tile_rects[t]
        rects = []
        for p in plist:
            r = (
                p["rpdu_2d_pos_x"] * blk,
                p["rpdu_2d_pos_y"] * blk,
                (p["rpdu_2d_size_x_minus1"] + 1) * blk,
                (p["rpdu_2d_size_y_minus1"] + 1) * blk,
            )
            if r[0] + r[2] > tw or r[1] + r[3] > th:
                errors.append(f"frame {f} tile {t}: patch {r} exceeds tile {tw}x{th}")
            occ, fits = occupied(r, p["rpdu_points_minus1"] + 1, blk, method)
            if not fits:
                errors.append(
                    f"frame {f} tile {t}: patch {r} is too small for its points"
                )
            if any(overlap(o, q) for o in occ for q in rects):
                errors.append(f"frame {f} tile {t}: patch {r} overlaps another patch")
            rects.extend(occ)
            npatch += 1
        explicit = [rg for rg in regions.values() if "top_left_x" in rg]
        if not any(rg["type_id_minus2"] == 1 for rg in explicit):
            continue
        geo = [
            (
                rg["unpack_top_left_x"],
                rg["unpack_top_left_y"],
                rg["width_minus1"] + 1,
                rg["height_minus1"] + 1,
            )
            for rg in explicit
            if rg["type_id_minus2"] == 1 and rg.get("tile_id", 0) == t
        ]
        for r in rects:
            if not covered((tx + r[0], ty + r[1], r[2], r[3]), geo):
                errors.append(
                    f"frame {f} tile {t}: patch {r} not covered by geometry regions"
                )
    info["patches"] = npatch

    # Absent pin_packed_maps_count_minus1 is inferred as 0; without packing there are no packed maps.
    npm = (
        v.get("pin_packed_maps_count_minus1", 0) + 1
        if v.get("vps_packed_video_present_flag")
        else 0
    )
    sizes = {}
    for pmi, payload in pvd:
        sps = hevc_sps(payload)
        if sps:
            sizes.setdefault(pmi, sps)
    if sorted(k for k in sizes if isinstance(k, int)) != list(range(npm)):
        errors.append(
            f"SPS found for packed maps {sorted(sizes)}, expected 0..{npm - 1}"
        )
    if "vuh3" in sizes and (sizes["vuh3"][0] < fw or sizes["vuh3"][1] < fh):
        errors.append(
            f"geometry video {sizes['vuh3'][:2]} smaller than atlas {fw}x{fh}"
        )
    for pmi, (w, h, level) in sizes.items():
        if max_w and max_h and (w > max_w or h > max_h):
            errors.append(f"video {pmi}: {w}x{h} exceeds {max_w}x{max_h}")
        lim = HEVC_MAX_LUMA_PS.get(level)
        if lim is None or w * h > lim or max(w, h) > int((8 * lim) ** 0.5):
            errors.append(f"video {pmi}: {w}x{h} not allowed by HEVC level_idc {level}")
    info["packed_maps"] = npm
    info["max_video"] = (
        "%dx%d" % (max(s[0] for s in sizes.values()), max(s[1] for s in sizes.values()))
        if sizes
        else "-"
    )
    info["levels"] = sorted({s[2] for s in sizes.values()})

    by_map = defaultdict(list)
    unpacked = defaultdict(list)
    info["packing"] = (
        "explicit" if any("top_left_x" in rg for rg in regions.values()) else "implicit"
    )
    for i, rg in sorted(regions.items()):
        if "top_left_x" not in rg:
            if rg.get("tile_id", 0) >= len(tile_rects):
                errors.append(f"region {i}: tile id out of range")
            continue
        t = rg.get("tile_id", 0)
        pr = (
            rg["top_left_x"],
            rg["top_left_y"],
            rg["width_minus1"] + 1,
            rg["height_minus1"] + 1,
        )
        if rg.get("rotation_flag", 0):
            pr = (pr[0], pr[1], pr[3], pr[2])
        ur = (
            rg["unpack_top_left_x"],
            rg["unpack_top_left_y"],
            rg["width_minus1"] + 1,
            rg["height_minus1"] + 1,
        )
        if t >= len(tile_rects):
            errors.append(f"region {i}: tile id {t} out of range")
            continue
        tx, ty, tw, th = tile_rects[t]
        if not (
            tx <= ur[0]
            and ty <= ur[1]
            and ur[0] + ur[2] <= tx + tw
            and ur[1] + ur[3] <= ty + th
        ):
            errors.append(
                f"region {i}: unpack rect {ur} outside tile {t} {tile_rects[t]}"
            )
        pmi = rg.get("packed_map_index", 0)
        if pmi in sizes and (
            pr[0] + pr[2] > sizes[pmi][0] or pr[1] + pr[3] > sizes[pmi][1]
        ):
            errors.append(
                f"region {i}: packed rect {pr} outside packed map {pmi} {sizes[pmi][:2]}"
            )
        if any(overlap(pr, q) for q in by_map[pmi]):
            errors.append(
                f"region {i}: packed rect {pr} overlaps another region in packed map {pmi}"
            )
        by_map[pmi].append(pr)
        key = (
            rg["type_id_minus2"],
            rg.get("attr_index", 0),
            rg.get("attr_partition_index", 0),
            rg.get("map_index", 0),
            rg.get("lod_mask", 0),
        )
        if any(overlap(ur, q) for q in unpacked[key]):
            errors.append(
                f"region {i}: unpack rect {ur} overlaps another {TYPE_NAMES.get(key[0])} region"
            )
        unpacked[key].append(ur)
    info["regions"] = len(regions)
    return errors, info


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("streams", nargs="+")
    ap.add_argument("--parser", default="bin/parse_v3c_sample_stream")
    ap.add_argument(
        "--max-width",
        type=int,
        default=8192,
        help="0 disables the packed-video size limit",
    )
    ap.add_argument(
        "--max-height",
        type=int,
        default=4096,
        help="0 disables the packed-video size limit",
    )
    a = ap.parse_args()
    failed = 0
    for s in a.streams:
        errors, info = check(s, a.parser, a.max_width, a.max_height)
        print(
            ("PASS " if not errors else "FAIL ")
            + s
            + "  "
            + " ".join(f"{k}={v}" for k, v in info.items())
        )
        for e in errors[:20]:
            print("   ", e)
        failed += bool(errors)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
