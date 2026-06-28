#!/usr/bin/env python3
"""Pure-topology parity: georoute vs OSRM, both minimizing DISTANCE.

The time-weighted comparison (osrm_parity.py) mixes two effects: network
topology and the speed profile. By making *both* engines minimize distance
(OSRM via a distance-weighted profile on :5001, georoute via --metric distance),
the speed profile drops out and any remaining gap is pure network/snapping
difference — the cleanest possible correctness check.
"""
import json, random, subprocess, statistics, urllib.request, sys

GRAPH = "data/santiago-car.grt"
BIN = "target/release/georoute"
OSRM = "http://localhost:5001/route/v1/driving"  # distance-weighted
LON = (-70.78, -70.52)
LAT = (-33.62, -33.38)
N = int(sys.argv[1]) if len(sys.argv) > 1 else 60
random.seed(42)


def osrm(a, b):
    url = f"{OSRM}/{a[0]},{a[1]};{b[0]},{b[1]}?overview=false"
    with urllib.request.urlopen(url, timeout=10) as r:
        d = json.load(r)
    return d["routes"][0]["distance"] if d.get("code") == "Ok" else None


def georoute(a, b):
    p = subprocess.run(
        [BIN, "route", "-g", GRAPH, f"--from={a[0]},{a[1]}", f"--to={b[0]},{b[1]}",
         "--algo=astar", "--metric=distance"],
        capture_output=True, text=True,
    )
    line = next((x for x in p.stderr.strip().splitlines() if "min," in x), "")
    if "min," not in line:
        return None
    return float(line.split(",")[1].strip().split(" ")[0])  # meters


def rnd():
    return (round(random.uniform(*LON), 5), round(random.uniform(*LAT), 5))


errs, rows, ok = [], [], 0
for _ in range(N):
    a, b = rnd(), rnd()
    od, gd = osrm(a, b), georoute(a, b)
    if not od or not gd or od < 500:
        continue
    ok += 1
    rel = (gd - od) / od
    errs.append(abs(rel))
    rows.append((od / 1000, gd / 1000, rel * 100))

print(f"Pares comparados (distance-optimal): {ok}/{N}\n")
print(f"{'OSRM km':>9}{'geo km':>9}{'Δ %':>8}")
for od, gd, re in sorted(rows, key=lambda r: -abs(r[2]))[:10]:
    print(f"{od:>9.2f}{gd:>9.2f}{re:>8.2f}")

print("\n--- Paridad de TOPOLOGÍA PURA (ambos minimizan distancia) ---")
print(f"  error medio absoluto : {statistics.mean(errs)*100:.2f} %")
print(f"  mediana abs          : {statistics.median(errs)*100:.3f} %")
print(f"  p90 abs              : {sorted(errs)[int(0.9*len(errs))]*100:.2f} %")
print(f"  max abs              : {max(errs)*100:.2f} %")
print(f"  dentro de ±1%        : {sum(1 for x in errs if x<=0.01)}/{len(errs)}")
print(f"  dentro de ±2%        : {sum(1 for x in errs if x<=0.02)}/{len(errs)}")
