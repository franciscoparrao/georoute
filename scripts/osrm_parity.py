#!/usr/bin/env python3
"""Numerical parity check: georoute vs OSRM on the same Santiago extract.

For N random origin-destination pairs, compare shortest-path *distance* (the
topology/correctness check) and *duration* (profile-dependent). OSRM runs via
the local Docker server on :5000; georoute via its CLI on the prebuilt graph.
"""
import json, random, subprocess, statistics, urllib.request, sys

GRAPH = "data/santiago-car.grt"
BIN = "target/release/georoute"
OSRM = "http://localhost:5000/route/v1/driving"
# Dense urban bbox (lon/lat) to keep both routers on connected network.
LON = (-70.78, -70.52)
LAT = (-33.62, -33.38)
N = int(sys.argv[1]) if len(sys.argv) > 1 else 60
random.seed(42)


def osrm(a, b):
    url = f"{OSRM}/{a[0]},{a[1]};{b[0]},{b[1]}?overview=false"
    with urllib.request.urlopen(url, timeout=10) as r:
        d = json.load(r)
    if d.get("code") != "Ok":
        return None
    rt = d["routes"][0]
    return rt["distance"], rt["duration"]  # meters, seconds


def georoute(a, b):
    p = subprocess.run(
        [BIN, "route", "-g", GRAPH, f"--from={a[0]},{a[1]}",
         f"--to={b[0]},{b[1]}", "--algo=astar"],
        capture_output=True, text=True,
    )
    # stderr: "23.9 min, 29360 m"
    line = p.stderr.strip().splitlines()[-1] if p.stderr.strip() else ""
    if "min," not in line:
        return None
    mins = float(line.split("min")[0])
    meters = float(line.split(",")[1].strip().split(" ")[0])
    return meters, mins * 60.0


def rnd():
    return (round(random.uniform(*LON), 5), round(random.uniform(*LAT), 5))


dist_err, time_ratio, rows = [], [], []
ok = 0
for _ in range(N):
    a, b = rnd(), rnd()
    o, g = osrm(a, b), georoute(a, b)
    if not o or not g:
        continue
    od, ot = o
    gd, gt = g
    if od < 500:  # skip trivially short pairs
        continue
    ok += 1
    rel = (gd - od) / od
    dist_err.append(rel)
    time_ratio.append(gt / ot if ot > 0 else float("nan"))
    rows.append((od / 1000, gd / 1000, rel * 100, ot / 60, gt / 60))

print(f"Pares comparados: {ok}/{N}\n")
print(f"{'OSRM km':>9}{'geo km':>9}{'Δdist %':>9}{'OSRM min':>10}{'geo min':>9}")
for od, gd, re, ot, gt in sorted(rows, key=lambda r: -abs(r[2]))[:12]:
    print(f"{od:>9.2f}{gd:>9.2f}{re:>9.2f}{ot:>10.1f}{gt:>9.1f}")

ae = [abs(x) for x in dist_err]
print("\n--- Paridad de DISTANCIA (georoute vs OSRM) ---")
print(f"  error medio absoluto : {statistics.mean(ae)*100:.2f} %")
print(f"  mediana abs          : {statistics.median(ae)*100:.2f} %")
print(f"  p90 abs              : {sorted(ae)[int(0.9*len(ae))]*100:.2f} %")
print(f"  max abs              : {max(ae)*100:.2f} %")
print(f"  dentro de ±2%        : {sum(1 for x in ae if x<=0.02)}/{len(ae)}")
print(f"  dentro de ±5%        : {sum(1 for x in ae if x<=0.05)}/{len(ae)}")
print("\n--- Razón de TIEMPO (geo/OSRM, refleja perfil de velocidad) ---")
print(f"  media  : {statistics.mean(time_ratio):.3f}")
print(f"  mediana: {statistics.median(time_ratio):.3f}")
