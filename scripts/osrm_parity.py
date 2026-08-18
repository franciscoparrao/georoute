#!/usr/bin/env python3
"""Numerical parity of georoute against OSRM on the same OSM extract.

Runs both comparisons in one pass over one sample:

  time      — both engines minimize travel time under their own speed profile.
              Distance agreement here mixes network topology with the profile.
  distance  — both engines minimize metres (georoute `--metric distance`, OSRM
              served from a distance-weighted profile). The profile drops out,
              so the residual gap is pure network + snapping: the cleanest
              correctness check.

Design notes, because this output is what the engine's validation rests on:

  * Every run writes a JSON record with the full per-pair table *and* the
    provenance needed to tie the numbers to a build (git commit, file digests,
    OSRM image digest, sample parameters). Summary statistics are derived from
    that table, never transcribed by hand.
  * Distances come from the exact values in georoute's GeoJSON output, not from
    the rounded human-readable line on stderr.
  * A pair is only dropped for a *stated* reason, each counted separately. A
    georoute crash or an output format change raises instead of silently
    shrinking the sample — the failure mode that would otherwise quietly change
    the published statistics.

Usage:
  scripts/osrm_setup.sh                       # bring the reference servers up
  python3 scripts/osrm_parity.py --graph data/santiago-car.grt \\
      --pbf data/santiago.osm.pbf --pairs 60 --out docs/parity-run.json
"""

from __future__ import annotations

import argparse
import hashlib
import json
import random
import statistics
import subprocess
import sys
import urllib.error
import urllib.request
from dataclasses import dataclass, asdict
from datetime import datetime, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent


class ParityError(RuntimeError):
    """A failure that must stop the run rather than shrink the sample."""


# --- engines -----------------------------------------------------------------


def osrm_route(base_url: str, a, b, timeout: float):
    """Return (metres, seconds), or None when OSRM reports no route."""
    url = f"{base_url}/{a[0]},{a[1]};{b[0]},{b[1]}?overview=false"
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            d = json.load(r)
    except urllib.error.URLError as e:
        raise ParityError(f"OSRM at {base_url} unreachable: {e}") from e
    code = d.get("code")
    if code == "NoRoute":
        return None
    if code != "Ok":
        raise ParityError(f"OSRM returned code={code!r} for {a}->{b}")
    rt = d["routes"][0]
    return rt["distance"], rt["duration"]


def georoute_route(binary: Path, graph: Path, a, b, metric: str, timeout: float):
    """Return (metres, seconds), or None when georoute finds no route.

    Reads the GeoJSON on stdout (exact values) rather than the rounded summary
    on stderr, so a change to the human-readable line cannot corrupt the numbers.
    """
    cmd = [
        str(binary), "route", "-g", str(graph),
        f"--from={a[0]},{a[1]}", f"--to={b[0]},{b[1]}",
        "--algo=astar", f"--metric={metric}",
    ]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    if p.returncode != 0:
        err = p.stderr.strip().splitlines()[-1] if p.stderr.strip() else ""
        # "no route" is a legitimate answer; anything else is a broken run.
        if "no route" in err.lower() or "not near any road" in err.lower():
            return None
        raise ParityError(f"georoute failed ({p.returncode}) for {a}->{b}: {err}")
    try:
        feat = json.loads(p.stdout)
        props = feat["properties"]
        return float(props["length_m"]), float(props["time_s"])
    except (json.JSONDecodeError, KeyError, TypeError, ValueError) as e:
        raise ParityError(
            f"could not read georoute output for {a}->{b} ({e}). "
            "The CLI's GeoJSON properties may have changed; this script must be "
            "updated rather than allowed to drop pairs."
        ) from e


# --- statistics --------------------------------------------------------------


def quantile(xs, q: float) -> float:
    """Linearly interpolated quantile, so the reported p90 is reproducible
    across sample sizes (the old nearest-rank index was not)."""
    if not xs:
        return float("nan")
    s = sorted(xs)
    if len(s) == 1:
        return s[0]
    pos = q * (len(s) - 1)
    lo = int(pos)
    frac = pos - lo
    return s[lo] if lo + 1 >= len(s) else s[lo] * (1 - frac) + s[lo + 1] * frac


@dataclass
class Summary:
    pairs: int
    median_abs_pct: float
    mean_abs_pct: float
    p90_abs_pct: float
    max_abs_pct: float
    within_1pct: int
    within_2pct: int
    within_5pct: int
    time_ratio_median: float | None = None
    time_ratio_mean: float | None = None


def summarize(rows, key_geo, key_osrm, ratios=None) -> Summary:
    errs = [abs(r[key_geo] - r[key_osrm]) / r[key_osrm] for r in rows]
    pct = [e * 100 for e in errs]
    return Summary(
        pairs=len(rows),
        median_abs_pct=statistics.median(pct),
        mean_abs_pct=statistics.mean(pct),
        p90_abs_pct=quantile(pct, 0.90),
        max_abs_pct=max(pct),
        within_1pct=sum(1 for e in errs if e <= 0.01),
        within_2pct=sum(1 for e in errs if e <= 0.02),
        within_5pct=sum(1 for e in errs if e <= 0.05),
        time_ratio_median=statistics.median(ratios) if ratios else None,
        time_ratio_mean=statistics.mean(ratios) if ratios else None,
    )


# --- provenance --------------------------------------------------------------


def sha256(path: Path) -> str | None:
    if not path.exists():
        return None
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def git_state() -> dict:
    def run(*args):
        try:
            return subprocess.run(
                ["git", *args], cwd=REPO, capture_output=True, text=True, check=True
            ).stdout.strip()
        except (subprocess.CalledProcessError, FileNotFoundError):
            return None

    return {
        "commit": run("rev-parse", "HEAD"),
        "branch": run("rev-parse", "--abbrev-ref", "HEAD"),
        # Numbers produced from a dirty tree cannot be reproduced from the commit.
        "dirty": bool(run("status", "--porcelain")),
    }


def docker_image_digest(image: str) -> str | None:
    try:
        out = subprocess.run(
            ["docker", "image", "inspect", image, "--format", "{{index .RepoDigests 0}}"],
            capture_output=True, text=True, check=True,
        ).stdout.strip()
        return out or None
    except (subprocess.CalledProcessError, FileNotFoundError):
        return None


# --- reporting ---------------------------------------------------------------


def markdown_table(res: dict) -> str:
    t = res["summary"].get("time")
    d = res["summary"].get("distance")

    def cell(s, field, fmt="{:.2f} %"):
        return fmt.format(s[field]) if s else "—"

    def frac(s, field):
        return f"{s[field]} / {s['pairs']}" if s else "—"

    lines = [
        "| Metric (\\|geo − OSRM\\| / OSRM) | time-weighted | distance-weighted |",
        "|---|---|---|",
        f"| Distance — median abs error | {cell(t,'median_abs_pct','{:.3f} %')} | {cell(d,'median_abs_pct','{:.3f} %')} |",
        f"| Distance — mean abs error | {cell(t,'mean_abs_pct')} | {cell(d,'mean_abs_pct')} |",
        f"| Distance — p90 abs | {cell(t,'p90_abs_pct')} | {cell(d,'p90_abs_pct')} |",
        f"| Distance — max abs | {cell(t,'max_abs_pct')} | {cell(d,'max_abs_pct')} |",
        f"| Distance — within ±1 % | {frac(t,'within_1pct')} | {frac(d,'within_1pct')} |",
        f"| Distance — within ±2 % | {frac(t,'within_2pct')} | {frac(d,'within_2pct')} |",
        f"| Distance — within ±5 % | {frac(t,'within_5pct')} | {frac(d,'within_5pct')} |",
    ]
    if t and t.get("time_ratio_median") is not None:
        lines.append(
            f"| Time ratio geo/OSRM — median | {t['time_ratio_median']:.3f} | — |"
        )
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(
        description="georoute vs OSRM parity", formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )
    ap.add_argument("--graph", type=Path, default=REPO / "data/santiago-car.grt")
    ap.add_argument("--pbf", type=Path, default=REPO / "data/santiago.osm.pbf",
                    help="extract both engines were built from (hashed for provenance)")
    ap.add_argument("--binary", type=Path, default=REPO / "target/release/georoute")
    ap.add_argument("--osrm-time", default="http://localhost:5000/route/v1/driving")
    ap.add_argument("--osrm-distance", default="http://localhost:5001/route/v1/driving")
    ap.add_argument("--osrm-image", default="ghcr.io/project-osrm/osrm-backend:latest")
    ap.add_argument("--pairs", type=int, default=60)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--bbox", default="-70.78,-33.62,-70.52,-33.38",
                    help="lon_min,lat_min,lon_max,lat_max sampling window")
    ap.add_argument("--min-distance", type=float, default=500.0,
                    help="skip pairs shorter than this (metres, per OSRM)")
    ap.add_argument("--metrics", default="time,distance")
    ap.add_argument("--timeout", type=float, default=30.0)
    ap.add_argument("--out", type=Path, help="write the full JSON record here")
    args = ap.parse_args()

    metrics = [m.strip() for m in args.metrics.split(",") if m.strip()]
    for m in metrics:
        if m not in ("time", "distance"):
            ap.error(f"unknown metric {m!r} (use time and/or distance)")
    if not args.binary.exists():
        ap.error(f"{args.binary} not found — run `cargo build --release`")
    if not args.graph.exists():
        ap.error(f"{args.graph} not found — run `georoute build`")

    lon_min, lat_min, lon_max, lat_max = (float(x) for x in args.bbox.split(","))
    urls = {"time": args.osrm_time, "distance": args.osrm_distance}

    rng = random.Random(args.seed)
    rows: dict[str, list] = {m: [] for m in metrics}
    dropped = {"osrm_no_route": 0, "georoute_no_route": 0, "below_min_distance": 0}

    for _ in range(args.pairs):
        a = (round(rng.uniform(lon_min, lon_max), 5), round(rng.uniform(lat_min, lat_max), 5))
        b = (round(rng.uniform(lon_min, lon_max), 5), round(rng.uniform(lat_min, lat_max), 5))
        for m in metrics:
            o = osrm_route(urls[m], a, b, args.timeout)
            if o is None:
                dropped["osrm_no_route"] += 1
                continue
            od, ot = o
            if od < args.min_distance:
                dropped["below_min_distance"] += 1
                continue
            g = georoute_route(args.binary, args.graph, a, b, m, args.timeout)
            if g is None:
                dropped["georoute_no_route"] += 1
                continue
            gd, gt = g
            rows[m].append({
                "from": list(a), "to": list(b),
                "osrm_m": od, "geo_m": gd,
                "osrm_s": ot, "geo_s": gt,
                "rel_err_pct": (gd - od) / od * 100,
            })

    summary = {}
    for m in metrics:
        if not rows[m]:
            raise ParityError(f"no comparable pairs for metric {m!r}")
        ratios = [r["geo_s"] / r["osrm_s"] for r in rows[m] if r["osrm_s"] > 0] if m == "time" else None
        summary[m] = asdict(summarize(rows[m], "geo_m", "osrm_m", ratios))

    result = {
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "provenance": {
            "git": git_state(),
            "graph": {"path": str(args.graph), "sha256": sha256(args.graph)},
            "extract": {"path": str(args.pbf), "sha256": sha256(args.pbf)},
            "osrm_image": args.osrm_image,
            "osrm_image_digest": docker_image_digest(args.osrm_image),
            "python": sys.version.split()[0],
        },
        "sample": {
            "pairs_requested": args.pairs,
            "seed": args.seed,
            "bbox": args.bbox,
            "min_distance_m": args.min_distance,
            "dropped": dropped,
        },
        "summary": summary,
        "pairs": rows,
    }

    print(f"Sample: {args.pairs} requested, seed {args.seed}, bbox {args.bbox}")
    for m in metrics:
        print(f"  {m:9s}: {summary[m]['pairs']} comparable pairs")
    print(f"  dropped  : {dropped}")
    if result["provenance"]["git"]["dirty"]:
        print("  WARNING  : working tree is dirty; these numbers are not reproducible "
              "from the recorded commit alone.")
    print()
    print(markdown_table(result))

    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, indent=2))
        print(f"\nFull record written to {args.out}")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except ParityError as e:
        print(f"parity run aborted: {e}", file=sys.stderr)
        sys.exit(1)
