#!/usr/bin/env bash
# Offline checks of the link-survey library (tools/linksurvey.py): ping-log parsing, RSSI assignment, log-distance fit, decorrelation distance,
# RSSI bands, calibration/validation split, survey file round trip. Synthetic data only; no Docker, no ROS, no simulator: seconds.
#   tests/link_calibration_offline.sh
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
python3 - "$ROOT" <<'PY'
import math, os, sys, tempfile
import numpy as np
root = sys.argv[1]
sys.path.insert(0, root + "/tools")
import linksurvey as ls
ok = True
def check(name, cond, detail=""):
    global ok
    ok &= bool(cond)
    print(("PASS  " if cond else "FAIL  ") + name + (f"  ({detail})" if detail else ""))

# ------------------------------------------------------------------ ping log
print("-- ping log")
r = ls.parse_ping_log(["[1000.500000] 64 bytes from 10.10.0.2: icmp_seq=1 ttl=64 time=5.00 ms"], 0.2)
check("ping log: answered", len(r) == 1 and r[0]["seq"] == 1 and r[0]["lost"] == 0 and r[0]["rtt_ms"] == 5.0
      and abs(r[0]["t_send_unix"] - 1000.495) < 1e-6, str(r))
r = ls.parse_ping_log(["[1000.700000] no answer yet for icmp_seq=2"], 0.2)
check("ping log: lost", len(r) == 1 and r[0]["lost"] == 1 and r[0]["rtt_ms"] is None
      and abs(r[0]["t_send_unix"] - 1000.5) < 1e-6, str(r))
r = ls.parse_ping_log(["[1000.900000] no answer yet for icmp_seq=3",
                       "[1001.500000] 64 bytes from 10.10.0.2: icmp_seq=3 ttl=64 time=900 ms"], 0.2)
check("ping log: late reply", len(r) == 1 and r[0]["lost"] == 0 and r[0]["rtt_ms"] == 900.0
      and abs(r[0]["t_send_unix"] - 1000.6) < 1e-6, str(r))
r = ls.parse_ping_log(["[1000.500000] 64 bytes from 10.10.0.2: icmp_seq=1 ttl=64 time=5.00 ms",
                       "[1000.600000] 64 bytes from 10.10.0.2: icmp_seq=1 ttl=64 time=9.00 ms (DUP!)"], 0.2)
check("ping log: DUP ignored", len(r) == 1 and r[0]["rtt_ms"] == 5.0, str(r))
r = ls.parse_ping_log(["[1000.9] 64 bytes from x: icmp_seq=5 ttl=64 time=1.0 ms",
                       "[1000.7] no answer yet for icmp_seq=2", "garbage line"], 0.2)
check("ping log: sorted by seq, other lines skipped", [p["seq"] for p in r] == [2, 5])

# ------------------------------------------------------------------ rssi assignment
pings = [{"t_s": 0.5}, {"t_s": 1.0}, {"t_s": -0.1}]
ls.assign_rssi(pings, [{"t_s": 0.0, "rssi_dbm": -50.0}, {"t_s": 1.0, "rssi_dbm": -70.0}])
check("assign_rssi", [p["rssi_dbm"] for p in pings] == [-50.0, -70.0, None], str([p["rssi_dbm"] for p in pings]))

# ------------------------------------------------------------------ fit
print("-- fit")
rng = np.random.default_rng(1)
d = np.logspace(0, math.log10(50), 2000)
d = np.concatenate([d, [0.3, 0.5]])           # below min_dist_m: must be excluded
rs = -20 - 36 * np.log10(d) + rng.normal(0, 6, d.size)
polls = [{"dist_m": float(a), "rssi_dbm": float(b)} for a, b in zip(d, rs)]
f = ls.fit_log_distance(polls)
check("fit recovers parameters", abs(f["a_dbm"] + 20) < 0.6 and abs(f["n"] - 3.6) < 0.1 and abs(f["sigma_db"] - 6) < 0.3,
      f"a={f['a_dbm']:.2f} n={f['n']:.3f} sigma={f['sigma_db']:.2f}")
check("fit excludes d < 1 m from count", f["count"] == 2000, f"count={f['count']}")

# ------------------------------------------------------------------ decorrelation
x = np.arange(1, 20001) * 0.1                 # straight track, 0.1 m spacing, 2000 m
rho = math.exp(-0.1 / 5)
rng = np.random.default_rng(2)
e = np.zeros(x.size); e[0] = rng.normal(0, 6)
for i in range(1, x.size):
    e[i] = rho * e[i - 1] + math.sqrt(1 - rho * rho) * 6 * rng.normal()
polls = [{"t_s": float(i), "x_m": float(xi), "y_m": 0.0, "dist_m": float(xi),
          "rssi_dbm": float(-20 - 36 * math.log10(xi) + ei)} for i, (xi, ei) in enumerate(zip(x, e))]
dc = ls.decorrelation_m(polls, ls.fit_log_distance(polls))
check("decorrelation recovers distance", dc is not None and abs(dc - 5) < 1.5, f"{dc}")

# ------------------------------------------------------------------ bands
print("-- bands")
def mk(n, lost, rssi):
    return [{"rssi_dbm": float(rssi), "lost": int(i < lost), "rtt_ms": None if i < lost else 2.0 + i % 5} for i in range(n)]
t = ls.band_table(mk(100, 0, -62) + mk(60, 30, -72) + mk(20, 20, -87))
check("bands: bins and loss", [b["bin_dbm"] for b in t] == [-90, -75, -65], str([b["bin_dbm"] for b in t]))
by = {b["bin_dbm"]: b for b in t}
check("bands: loss_pct", by[-65]["loss_pct"] == 0 and by[-75]["loss_pct"] == 50 and by[-90]["loss_pct"] == 100)
check("bands: scored", by[-65]["scored"] and by[-75]["scored"] and not by[-90]["scored"])
check("bands: empty answered gives None rtt", all(by[-90][k] is None for k in ("rtt_p50_ms", "rtt_p90_ms", "rtt_p95_ms")) and not by[-90]["rtt_scored"])
check("bands: sorted by bin", [b["bin_dbm"] for b in t] == sorted(by))
check("bands: rtt percentiles", by[-65]["rtt_p50_ms"] == float(np.percentile([2.0 + i % 5 for i in range(100)], 50)) and by[-65]["rtt_scored"])
tt = ls.targets({"track": [], "polls": [{"t_s": float(d), "x_m": float(d), "y_m": 0.0, "dist_m": float(d), "rssi_dbm": -40.0 - 3.0 * d} for d in (2, 5, 9)], "pings": mk(100, 0, -62), "meta": {"duration_s": 10.0}}, min_pings=200)
check("targets: min_pings passed to band_table", not tt["bands"][0]["scored"])

# ------------------------------------------------------------------ split
print("-- survey files")
sv = {"track": [], "polls": [{"t_s": 10.0}, {"t_s": 60.0}], "pings": [{"t_s": 10.0}, {"t_s": 60.0}], "meta": {"duration_s": 100.0}}
c, v, a = ls.split(sv, "calib"), ls.split(sv, "valid"), ls.split(sv, "all")
check("split", [p["t_s"] for p in c["polls"]] == [10.0] and [p["t_s"] for p in v["polls"]] == [60.0]
      and [p["t_s"] for p in c["pings"]] == [10.0] and len(a["polls"]) == 2)

# ------------------------------------------------------------------ round trip
sv = {"track": [{"t_s": 0.0, "x_m": 1.5, "y_m": -2.0}, {"t_s": 1.0, "x_m": 2.5, "y_m": -2.0}],
      "polls": [{"t_s": 0.0, "x_m": 1.5, "y_m": -2.0, "dist_m": 2.5, "rssi_dbm": -55.0, "tx_bitrate_mbps": 54.0,
                 "rx_bitrate_mbps": None, "tx_mcs": None, "expected_tput_mbps": 20.5, "batman_tq": 255.0}],
      "pings": [{"seq": 1, "t_s": 0.2, "x_m": 1.5, "y_m": -2.0, "dist_m": 2.5, "lost": 0, "rtt_ms": 4.5, "rssi_dbm": -55.0},
                {"seq": 2, "t_s": 0.4, "x_m": 1.6, "y_m": -2.0, "dist_m": 2.6, "lost": 1, "rtt_ms": None, "rssi_dbm": None}],
      "meta": {"kind": "measured", "source": "bag", "source_sha256": None, "start_local": "2026-12-01T10:00:00",
               "duration_s": 100.0, "ping_interval_s": 0.2, "ping_payload_b": 56, "node_b_marked_xy": None}}
with tempfile.TemporaryDirectory() as td:
    p = os.path.join(td, "s")
    ls.write_survey(p, sv)
    back = ls.load_survey(p)
check("survey round trip", back == sv, "" if back == sv else str(back))
# numpy floats (numpy >= 2 reprs them as np.float64(...)) must still write parseable cells. F mimics that repr so the
# check also bites on numpy 1.x.
class F(np.float64):
    def __repr__(self):
        return "np.float64(%s)" % float.__repr__(self)
with tempfile.TemporaryDirectory() as td:
    p = os.path.join(td, "s")
    nsv = {"track": [{"t_s": F(0.5), "x_m": np.float64(1.5), "y_m": F(-2.0)}], "polls": [], "pings": [],
           "meta": {"duration_s": 1.0}}
    ls.write_survey(p, nsv)
    try:
        nb = ls.load_survey(p)
        good = nb["track"] == [{"t_s": 0.5, "x_m": 1.5, "y_m": -2.0}]
    except ValueError as e:
        good = False
check("survey round trip with numpy floats", good)

# ------------------------------------------------------------------ fit with too few polls
try:
    ls.fit_log_distance([{"dist_m": 2.0, "rssi_dbm": -50.0}, {"dist_m": 5.0, "rssi_dbm": -60.0}, {"dist_m": 0.5, "rssi_dbm": -40.0}])
    msg = None
except ValueError as e:
    msg = str(e)
check("fit rejects too few polls", msg == "fit_log_distance needs at least 3 polls at or beyond min_dist_m, got 2", str(msg))

# ------------------------------------------------------------------ targets CLI
print("-- targets CLI")
import json, subprocess
cli = root + "/tools/link_targets.py"
# 100 s walk: calib (t < 50 s) holds 83 pings (seq 0..82) and 4 polls at >= 1 m; valid holds the rest.
tsv = {"track": [{"t_s": float(i), "x_m": float(i), "y_m": 0.0} for i in range(0, 100, 5)],
       "polls": [{"t_s": t, "x_m": dd, "y_m": 0.0, "dist_m": dd, "rssi_dbm": -40.0 - 3.0 * dd}
                 for t, dd in ((5.0, 2.0), (15.0, 5.0), (25.0, 9.0), (35.0, 20.0), (70.0, 30.0))],
       "pings": [{"seq": i, "t_s": 0.5 + 0.6 * i, "x_m": 2.0, "y_m": 0.0, "dist_m": 2.0, "lost": int(i % 10 == 0),
                  "rtt_ms": None if i % 10 == 0 else 3.0 + i % 4, "rssi_dbm": -62.0 if i < 60 else -80.0} for i in range(100)],
       "meta": {"kind": "measured", "duration_s": 100.0}}
with tempfile.TemporaryDirectory() as td:
    sd = os.path.join(td, "s")
    ls.write_survey(sd, tsv)
    def run_cli(*extra):
        return subprocess.run([sys.executable, cli, sd, *extra], capture_output=True, text=True)
    r = run_cli("--half", "calib")
    try:
        js = json.loads(r.stdout)
    except ValueError:
        js = None
    need = {"fit", "decorrelation_m", "bands", "overall", "duration_s", "half"}
    check("targets CLI: keys and half", r.returncode == 0 and js is not None and need <= set(js) and js["half"] == "calib",
          r.stderr.strip()[-200:])
    check("targets CLI: calib half only", js is not None and js["overall"]["pings"] == 83, str(js and js["overall"]))
    r2 = run_cli("--half", "calib", "--min-pings", "1000")
    try:
        js2 = json.loads(r2.stdout)
    except ValueError:
        js2 = None
    check("targets CLI: --min-pings passed to targets", js2 is not None and not any(b["scored"] for b in js2["bands"]),
          r2.stderr.strip()[-200:])
sys.exit(0 if ok else 1)
PY
