#!/usr/bin/env python3
"""Wall time of smooth blends on a figure: 16 smooth_add and 3 smooth_cut over swept limbs.

Runs `figure.sculta` several times and reports the median in-process time that the CLI prints
(process start-up is excluded). Every part must report `WT=ok NM=0 B=0`.

    python3 bench/blend/bench_blend.py --bin target/release/sculta --baseline /path/to/main/sculta
"""
from __future__ import annotations

import argparse
import re
import statistics
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


def run(binary: str, script: Path, reps: int) -> tuple[float, list[str]]:
    times, parts = [], []
    for _ in range(reps):
        out = subprocess.run([binary, "eval", "--strict", str(script)], capture_output=True, text=True, check=True).stdout
        times.append(float(re.search(r"^OK \[([0-9.]+)ms\]", out, re.M).group(1)))
        parts = [line for line in out.splitlines() if re.match(r"- \S+: V=", line)]
        bad = [p for p in parts if "WT=ok NM=0 B=0" not in p]
        if bad or not parts:
            sys.exit(f"{binary}: not watertight: {bad or out}")
    return statistics.median(times), parts


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bin", default=str(HERE.parents[1] / "target/release/sculta"))
    ap.add_argument("--baseline", help="another build to compare with")
    ap.add_argument("--script", type=Path, default=HERE / "figure.sculta")
    ap.add_argument("--reps", type=int, default=5)
    args = ap.parse_args()

    ms, parts = run(args.bin, args.script, args.reps)
    print("\n".join(p.split(" bbox=")[0] for p in parts))
    print(f"{args.script.name}: {ms:.0f} ms (median of {args.reps})")
    if args.baseline:
        base, _ = run(args.baseline, args.script, args.reps)
        print(f"baseline: {base:.0f} ms, speed-up {base / ms:.1f}x")


if __name__ == "__main__":
    main()
