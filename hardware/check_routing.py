#!/usr/bin/env python3
"""Audit a KiCad .kicad_pcb file for routing geometry defects that DRC misses.

Checks:
  1. Bare 90-degree (or sharp <= 110 deg interior) trace corners not on a pad/via.
  2. Acute (< 85 deg interior) angles at any trace junction (bare, T-junction, pad, or via).
  3. Zero-length or micro-stub segments (< 0.05 mm).

Exit code:
  0  Clean (no errors)
  1  Routing geometry defects found
  2  Usage / file parse error
"""

from __future__ import annotations

import argparse
import math
import re
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any


TOKEN_RE = re.compile(r'\(|\)|"(?:\\.|[^"\\])*"|[^\s()]+')


def parse_sexpr(text: str) -> list[Any]:
    stack: list[list[Any]] = [[]]
    for tok in TOKEN_RE.findall(text):
        if tok == "(":
            node: list[Any] = []
            stack[-1].append(node)
            stack.append(node)
        elif tok == ")":
            if len(stack) == 1:
                raise ValueError("Unbalanced closing parenthesis")
            stack.pop()
        else:
            if len(tok) >= 2 and tok[0] == '"' and tok[-1] == '"':
                tok = tok[1:-1].replace('\\"', '"').replace("\\\\", "\\")
            stack[-1].append(tok)
    if len(stack) != 1 or not stack[0]:
        raise ValueError("Malformed S-expression")
    return stack[0][0]


def near_point(pt: tuple[float, float], pts: list[tuple[Any, ...]], tol: float) -> tuple[Any, ...] | None:
    x, y = pt
    for item in pts:
        if math.hypot(x - item[0], y - item[1]) <= tol:
            return item
    return None


def analyze_pcb(
    pcb_path: Path,
    *,
    max_sharp_deg: float = 110.0,
    acute_deg: float = 85.0,
    min_stub_mm: float = 0.05,
    via_tol: float = 0.05,
    pad_tol: float = 0.08,
) -> dict[str, Any]:
    root = parse_sexpr(pcb_path.read_text(encoding="utf-8"))
    if not root or root[0] != "kicad_pcb":
        raise ValueError(f"{pcb_path} does not appear to be a KiCad PCB file")

    nets: dict[str, str] = {}
    segments: list[tuple[tuple[float, float], tuple[float, float], float, str, str]] = []
    vias: list[tuple[float, float]] = []
    pads: list[tuple[float, float, str, str]] = []

    for item in root[1:]:
        if not isinstance(item, list) or not item:
            continue
        tag = item[0]
        if tag == "net" and len(item) >= 3:
            nets[str(item[1])] = str(item[2])
        elif tag == "via":
            for sub in item[1:]:
                if isinstance(sub, list) and sub and sub[0] == "at" and len(sub) >= 3:
                    vias.append((float(sub[1]), float(sub[2])))
        elif tag == "segment":
            start = end = None
            width = 0.0
            layer = ""
            net = ""
            for sub in item[1:]:
                if not isinstance(sub, list) or not sub:
                    continue
                if sub[0] == "start" and len(sub) >= 3:
                    start = (float(sub[1]), float(sub[2]))
                elif sub[0] == "end" and len(sub) >= 3:
                    end = (float(sub[1]), float(sub[2]))
                elif sub[0] == "width" and len(sub) >= 2:
                    width = float(sub[1])
                elif sub[0] == "layer" and len(sub) >= 2:
                    layer = str(sub[1])
                elif sub[0] == "net" and len(sub) >= 2:
                    raw_net = str(sub[1])
                    net = nets.get(raw_net, raw_net)
            if start is not None and end is not None:
                segments.append((start, end, width, layer, net))
        elif tag == "footprint":
            fx = fy = frot = 0.0
            ref = ""
            for sub in item[1:]:
                if not isinstance(sub, list) or not sub:
                    continue
                if sub[0] == "at" and len(sub) >= 3:
                    fx, fy = float(sub[1]), float(sub[2])
                    frot = float(sub[3]) if len(sub) >= 4 else 0.0
                elif sub[0] == "property" and len(sub) >= 3 and sub[1] == "Reference":
                    ref = str(sub[2])
                elif sub[0] == "fp_text" and len(sub) >= 3 and sub[1] == "reference" and not ref:
                    ref = str(sub[2])
            # KiCad footprint angle rotates CCW in screen coords (Y-down), i.e. -frot in math coords.
            rad = math.radians(-frot)
            cos_r, sin_r = math.cos(rad), math.sin(rad)
            for sub in item[1:]:
                if isinstance(sub, list) and len(sub) >= 2 and sub[0] == "pad":
                    pad_num = str(sub[1])
                    for psub in sub[1:]:
                        if isinstance(psub, list) and psub and psub[0] == "at" and len(psub) >= 3:
                            px, py = float(psub[1]), float(psub[2])
                            bx = fx + px * cos_r - py * sin_r
                            by = fy + px * sin_r + py * cos_r
                            pads.append((bx, by, ref or "?", pad_num))

    endpoints: dict[tuple[str, str, tuple[float, float]], list[tuple[tuple[float, float], float]]] = defaultdict(list)
    micro_stubs: list[dict[str, Any]] = []

    for p1, p2, width, layer, net in segments:
        length = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        if length < min_stub_mm:
            micro_stubs.append(
                {
                    "layer": layer,
                    "net": net,
                    "start": (round(p1[0], 4), round(p1[1], 4)),
                    "end": (round(p2[0], 4), round(p2[1], 4)),
                    "length_mm": round(length, 4),
                }
            )
            if length < 1e-6:
                continue
        k1 = (round(p1[0], 3), round(p1[1], 3))
        k2 = (round(p2[0], 3), round(p2[1], 3))
        if k1 == k2:
            continue
        endpoints[(layer, net, k1)].append(((p2[0] - p1[0], p2[1] - p1[1]), width))
        endpoints[(layer, net, k2)].append(((p1[0] - p2[0], p1[1] - p2[1]), width))

    bare_sharp: list[dict[str, Any]] = []
    acute_angles: list[dict[str, Any]] = []

    for (layer, net, pt), vecs in sorted(endpoints.items()):
        on_via = near_point(pt, vias, via_tol) is not None
        pad_hit = near_point(pt, pads, pad_tol)
        pad_label = f"{pad_hit[2]}:{pad_hit[3]}" if pad_hit else None
        degree = len(vecs)

        for i in range(degree):
            for j in range(i + 1, degree):
                v1, w1 = vecs[i]
                v2, w2 = vecs[j]
                l1 = math.hypot(*v1)
                l2 = math.hypot(*v2)
                if l1 < 1e-6 or l2 < 1e-6:
                    continue
                dot = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2)))
                angle = math.degrees(math.acos(dot))
                finding = {
                    "layer": layer,
                    "net": net,
                    "at": pt,
                    "angle_deg": round(angle, 1),
                    "leg1_mm": round(l1, 3),
                    "leg2_mm": round(l2, 3),
                    "width_mm": min(w1, w2),
                    "degree": degree,
                    "on_via": on_via,
                    "on_pad": pad_label,
                }
                if angle < acute_deg:
                    acute_angles.append(finding)
                elif degree == 2 and angle <= max_sharp_deg and not on_via and pad_label is None:
                    bare_sharp.append(finding)

    return {
        "segments": len(segments),
        "vias": len(vias),
        "pads": len(pads),
        "bare_sharp": bare_sharp,
        "acute_angles": acute_angles,
        "micro_stubs": micro_stubs,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Check a KiCad .kicad_pcb for 90-degree / acute trace bends.")
    parser.add_argument("pcb", type=Path, help="Path to .kicad_pcb file")
    parser.add_argument(
        "--max-sharp-deg",
        type=float,
        default=110.0,
        help="Flag 2-segment bare trace corners with interior angle <= this (default: 110 deg; 45-deg miter = 135 deg)",
    )
    parser.add_argument(
        "--acute-deg",
        type=float,
        default=85.0,
        help="Flag any trace junction pair with interior angle < this (default: 85 deg)",
    )
    parser.add_argument(
        "--min-stub-mm",
        type=float,
        default=0.05,
        help="Warn on segments shorter than this length in mm (default: 0.05 mm)",
    )
    parser.add_argument(
        "--strict-stubs",
        action="store_true",
        help="Also exit non-zero on micro-stubs (by default stubs are warnings)",
    )
    args = parser.parse_args(argv)

    if not args.pcb.is_file():
        print(f"ERROR: file not found: {args.pcb}", file=sys.stderr)
        return 2

    try:
        res = analyze_pcb(
            args.pcb,
            max_sharp_deg=args.max_sharp_deg,
            acute_deg=args.acute_deg,
            min_stub_mm=args.min_stub_mm,
        )
    except Exception as exc:
        print(f"ERROR: failed to parse {args.pcb}: {exc}", file=sys.stderr)
        return 2

    print(
        f"Routing geometry audit: {args.pcb} "
        f"({res['segments']} segments, {res['vias']} vias, {res['pads']} pads)"
    )

    bare_sharp = res["bare_sharp"]
    acute = res["acute_angles"]
    stubs = res["micro_stubs"]

    print(f"  [FAIL] Bare sharp/90-deg bends (<= {args.max_sharp_deg:.0f} deg): {len(bare_sharp)}" if bare_sharp else f"  [OK]   Bare sharp/90-deg bends: 0")
    for f in bare_sharp:
        print(
            f"         {f['layer']:<4} {f['net']:<18} @ ({f['at'][0]:7.3f}, {f['at'][1]:7.3f}) "
            f"angle={f['angle_deg']:5.1f} deg  legs=({f['leg1_mm']:.2f}, {f['leg2_mm']:.2f}) mm"
        )

    print(f"  [FAIL] Acute junctions (< {args.acute_deg:.0f} deg): {len(acute)}" if acute else f"  [OK]   Acute junctions: 0")
    for f in acute:
        loc = f"pad {f['on_pad']}" if f["on_pad"] else ("via" if f["on_via"] else "bare")
        print(
            f"         {f['layer']:<4} {f['net']:<18} @ ({f['at'][0]:7.3f}, {f['at'][1]:7.3f}) "
            f"angle={f['angle_deg']:5.1f} deg  ({loc}, deg={f['degree']})  legs=({f['leg1_mm']:.2f}, {f['leg2_mm']:.2f}) mm"
        )

    if stubs:
        label = "FAIL" if args.strict_stubs else "WARN"
        print(f"  [{label}] Micro-stubs (< {args.min_stub_mm} mm): {len(stubs)}")
        for s in stubs[:20]:
            print(
                f"         {s['layer']:<4} {s['net']:<18} {s['start']} -> {s['end']} len={s['length_mm']:.4f} mm"
            )
        if len(stubs) > 20:
            print(f"         ... and {len(stubs) - 20} more")
    else:
        print("  [OK]   Micro-stubs: 0")

    failed = bool(bare_sharp or acute or (args.strict_stubs and stubs))
    print("\nVERDICT: FAIL" if failed else "\nVERDICT: PASS")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
