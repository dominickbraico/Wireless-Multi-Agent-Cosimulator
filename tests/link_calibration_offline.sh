#!/usr/bin/env bash
# Offline checks of the link-survey library (tools/linksurvey.py): ping-log parsing, RSSI assignment, log-distance fit, decorrelation distance,
# RSSI bands, calibration/validation split, survey file round trip, the Python link model's handling of random loss terms.
# compare_link.py with a config stored outside config/experiments (relative survey_dir resolves against the repo).
# Synthetic data only; no Docker, no ROS, no simulator: seconds. Last, if the native ns-3 scenario binary is built, it is
# started on three invalid YAML variants and must refuse each one by key name (SKIP when the binary is absent).
#   tests/link_calibration_offline.sh            (NS3_DIR overrides the ns-3 tree)
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
NS3_DIR="${NS3_DIR:-$HOME/dev/ns-3-build/ns-allinone-3.48/ns-3.48}"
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

# ------------------------------------------------------------------ Python link model
print("-- link model")
sys.path.insert(0, root + "/orchestrator")
import linkmodel as lm
ld = {"type": "LogDistance", "exponent": 3.6, "ref_distance_m": 1.0, "ref_loss_db": 42.4}
def lcfg(*loss):
    return {"network": {"wifi": {"tx_power_dbm": 23.0}, "channel": {"loss": list(loss)}}}
try:
    a = lm.rx_power_dbm(lcfg(ld), 10.0)
    b = lm.rx_power_dbm(lcfg(ld, {"type": "CorrelatedShadowing", "sigma_db": 6.0, "decorrelation_m": 7.36, "stream": 1},
                             {"type": "Nakagami", "m": 1.5}), 10.0)
    check("linkmodel ignores zero-mean types", a == b, f"{a} vs {b}")
except BaseException as e:
    check("linkmodel ignores zero-mean types", False, repr(e))
try:
    lm.rx_power_dbm(lcfg(ld, {"type": "Friis"}), 10.0)
    check("linkmodel rejects unknown types", False, "no error")
except SystemExit:
    check("linkmodel rejects unknown types", True)
try:
    sg = lm.shadowing_sigma_db(lcfg(ld, {"type": "CorrelatedShadowing", "sigma_db": 3.0, "decorrelation_m": 5.0, "stream": 1},
                                    {"type": "CorrelatedShadowing", "sigma_db": 4.0, "decorrelation_m": 5.0, "stream": 2}))
    s0 = lm.shadowing_sigma_db(lcfg(ld))
    check("shadowing sigma", abs(sg - 5.0) < 1e-9 and s0 == 0.0, f"{sg}, {s0}")
except BaseException as e:
    check("shadowing sigma", False, repr(e))

# ------------------------------------------------------------------ pose replay
print("-- pose replay")
import json, socket, subprocess, time
try:
    d = tempfile.mkdtemp()
    with open(d + "/track.csv", "w") as f:
        f.write("t_s,x_m,y_m\n0,0,0\n1,10,0\n2,10,10\n")
    srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    srv.bind(("127.0.0.1", 0)); srv.settimeout(1.0)
    port = srv.getsockname()[1]
    p = subprocess.Popen([sys.executable, root + "/tools/replay_pose_feed.py", "--track", d + "/track.csv",
                          "--addr", "127.0.0.1", "--port", str(port), "--from", "0", "--to", "2", "--hold", "0.5",
                          "--rate", "50", "--log", d + "/replay_log.csv"])
    msgs = []
    while True:
        try:
            msgs.append(json.loads(srv.recv(65536)))
        except socket.timeout:
            if p.poll() is not None:
                break
    p.wait()
    rows = open(d + "/replay_log.csv").read().strip().splitlines()[1:] if os.path.exists(d + "/replay_log.csv") else []
    tt = [float(r.split(",")[1]) for r in rows]
    check("replay sends the track: count", len(msgs) >= 110, str(len(msgs)))
    check("replay: both agents", msgs and all(set(m["agents"]) == {"agent1", "agent2"} and m["agents"]["agent2"][:2] == [0, 0] for m in msgs))
    m0 = msgs[0]["agents"]["agent1"]
    check("replay: first position is track at --from", abs(m0[0]) < 1e-6 and abs(m0[1]) < 1e-6 and m0[2] == 1.0, str(m0))
    check("replay: t_track monotonic", all(b >= a for a, b in zip(tt, tt[1:])) and len(tt) > 0)
    check("replay: last t_track within 0.05 s of --to", tt and abs(tt[-1] - 2.0) < 0.05, str(tt[-1:] ))
    check("replay: log rows == datagrams", len(rows) == len(msgs), f"{len(rows)} vs {len(msgs)}")
except BaseException as e:
    check("replay sends the track", False, repr(e))

# ------------------------------------------------------------------ comparison and simulated-run conversion
print("-- compare")
tol = {"overall_loss_pp": 5, "band_loss_pp": 15, "band_rtt_p50_factor": 2, "band_rtt_p95_factor": 3, "fit_a_db": 3,
       "fit_n": 0.5, "fit_sigma_db": 2, "min_band_pings": 50, "min_band_answered": 10}
def csurvey(loss_a=0, loss_b=30, rssi_b=-72.0):
    pl = [{"t_s": float(t), "x_m": float(dd), "y_m": 0.0, "dist_m": float(dd), "rssi_dbm": -40.0 - 3.0 * dd + (t % 2)}
          for t, dd in ((1, 2), (2, 5), (3, 9), (4, 20), (5, 30))]
    pg = mk(100, loss_a, -62) + mk(100, loss_b, rssi_b)
    return {"track": [], "polls": pl, "pings": pg, "meta": {"duration_s": 10.0}}
def ctargets(sv):
    return ls.targets(sv, min_pings=tol["min_band_pings"], min_answered=tol["min_band_answered"])
def failed(res):
    return [c["name"] for c in res["checks"] if not c["passed"]]
m = ctargets(csurvey())
s = ctargets(csurvey()); s["max_lag_ms"] = 0.0
res = ls.compare(m, s, tol, 10.0)
check("identical surveys pass", res["valid"] and res["passed"] and not failed(res) and ls.score(m, s) == 0.0,
      f"failed={failed(res)} score={ls.score(m, s)}")
s = ctargets(csurvey(loss_b=50)); s["max_lag_ms"] = 0.0
res = ls.compare(m, s, tol, 10.0)
check("loss off by 20 pp fails", not res["passed"] and "band -75: loss" in failed(res) and "band -65: loss" not in failed(res),
      str(failed(res)))
check("score counts the loss difference", abs(ls.score(m, s) - 10.0) < 1e-9, str(ls.score(m, s)))
s = ctargets(csurvey(rssi_b=-82.0)); s["max_lag_ms"] = 0.0     # band -75 absent from the simulation
res = ls.compare(m, s, tol, 10.0)
check("missing simulated band fails", not res["passed"] and "band -75: no simulated pings" in failed(res), str(failed(res)))
check("missing simulated band scores 100 pp", ls.score(m, s) >= 50.0, str(ls.score(m, s)))
s = ctargets(csurvey()); s["max_lag_ms"] = 50.0
res = ls.compare(m, s, tol, 10.0)
check("lagging run is invalid", not res["valid"] and not res["passed"], f"valid={res['valid']} passed={res['passed']}")
# compare_link resolves a relative calibration.survey_dir against the repository, wherever the config is stored (runs
# copy their config into logs/). The survey sits under logs/ (gitignored); the config in an unrelated temp directory.
import shutil
try:
    os.makedirs(root + "/logs", exist_ok=True)
    sdir = tempfile.mkdtemp(prefix="compare_link_check_", dir=root + "/logs")
    cdir = tempfile.mkdtemp()
    sv = csurvey(); sv["meta"] = {"kind": "measured", "duration_s": 100.0, "max_lag_ms": 0.0}   # every row in the calib half
    for i, pg in enumerate(sv["pings"]):
        pg.update(seq=i, t_s=0.1 * i, x_m=2.0, y_m=0.0, dist_m=2.0)
    ls.write_survey(sdir + "/meas", sv)
    ls.write_survey(sdir + "/sim", sv)
    with open(cdir + "/cfg.yaml", "w") as f:
        json.dump({"time": {"max_lag_ms": 10}, "calibration": {"survey_dir": os.path.relpath(sdir + "/meas", root),
                                                               "tolerances": tol}}, f)      # JSON is valid YAML
    r = subprocess.run([sys.executable, root + "/tools/compare_link.py", "--config", cdir + "/cfg.yaml", "--half", "calib",
                        "--sim", sdir + "/sim", "--out", cdir + "/out"], capture_output=True, text=True)
    check("compare_link with a config outside config/experiments", r.returncode == 0 and "score 0.000" in r.stdout,
          (r.stdout + r.stderr).strip()[-300:])
    shutil.rmtree(sdir); shutil.rmtree(cdir)
except BaseException as e:
    check("compare_link with a config outside config/experiments", False, repr(e))

# ------------------------------------------------------------------ sweep tool (stubbed runner: no container run)
print("-- sweep")
import copy, csv, yaml
try:
    import link_sweep as sw
    base = {"network": {"wifi": {"phy": {"preamble_detection_min_rssi_dbm": -82, "rx_noise_figure_db": 7}, "retry_limit": 7,
                                 "error_rate_model": "TableBased"},
                        "channel": {"loss": [{"type": "LogDistance", "exponent": 3.0}, {"type": "Nakagami", "m": 1.5}]}},
            "time": {"max_lag_ms": 10}}
    grid = {"network.wifi.phy.preamble_detection_min_rssi_dbm": [-82, -85], "network.wifi.retry_limit": [None, 4, 10]}
    combos = sw.expand_grid(base, grid)
    sets = [c[0] for c in combos]
    good = len(combos) == 6 and len({json.dumps(s_, sort_keys=True) for s_ in sets}) == 6
    for assign, cfg in combos:
        w = cfg["network"]["wifi"]
        good &= w["phy"]["preamble_detection_min_rssi_dbm"] == assign["network.wifi.phy.preamble_detection_min_rssi_dbm"]
        good &= w["retry_limit"] == assign["network.wifi.retry_limit"]
        good &= w["phy"]["rx_noise_figure_db"] == 7 and w["error_rate_model"] == "TableBased" and cfg["time"] == base["time"]
        good &= cfg["network"]["channel"] == base["network"]["channel"]
    good &= any(a["network.wifi.retry_limit"] is None for a in sets)
    good &= base["network"]["wifi"]["retry_limit"] == 7           # the base is not modified
    c2 = sw.expand_grid(base, {"network.channel.loss.0.exponent": [3.5]})[0][1]
    good &= c2["network"]["channel"]["loss"][0]["exponent"] == 3.5 and c2["network"]["channel"]["loss"][1] == {"type": "Nakagami", "m": 1.5}
    check("sweep grid expansion", good, f"{len(combos)} combinations")
except BaseException as e:
    check("sweep grid expansion", False, repr(e))
try:
    d = tempfile.mkdtemp()
    with open(d + "/base.yaml", "w") as f:
        yaml.safe_dump(base, f, sort_keys=False)
    with open(d + "/grid.yaml", "w") as f:
        yaml.safe_dump({"network.wifi.retry_limit": [4, 10]}, f, sort_keys=False)
    seqs = {4: [1.0, 3.0, 3.0], 10: [1.5, 1.6, 1.4]}      # A = retry 4, B = retry 10
    calls = []
    def stub(cfg_path, out_dir):
        rl = yaml.safe_load(open(cfg_path))["network"]["wifi"]["retry_limit"]
        calls.append(rl)
        sc = seqs[rl][calls.count(rl) - 1]
        return {"score": sc, "valid": True, "passed": False}
    sw.run_one = stub
    sw.sweep(d + "/base.yaml", d + "/grid.yaml", d + "/out", resume=False, confirm_top=3, repeats=2)
    conf = list(csv.DictReader(open(d + "/out/confirm.csv")))
    best = yaml.safe_load(open(d + "/out/best.yaml"))
    byrl = {r["network.wifi.retry_limit"]: r for r in conf}
    a_, b_ = byrl["4"], byrl["10"]
    check("confirmation picks by mean", best["network"]["wifi"]["retry_limit"] == 10 and abs(float(b_["mean"]) - 1.5) < 1e-9
          and abs(float(a_["mean"]) - 7 / 3) < 1e-9 and abs(float(a_["spread"]) - 2.0) < 1e-9 and len(calls) == 6
          and os.path.isdir(d + "/out/0_r1") and os.path.isfile(d + "/out/0/experiment.yaml"),
          f"best retry {best['network']['wifi']['retry_limit']}, A {a_['mean']}/{a_['spread']}, B {b_['mean']}, runs {len(calls)}")
    # resume: nothing is rerun when sweep.csv already holds every run
    calls.clear()
    sw.sweep(d + "/base.yaml", d + "/grid.yaml", d + "/out", resume=True, confirm_top=3, repeats=2)
    check("sweep --resume skips finished runs", not calls, f"{len(calls)} reruns")
except BaseException as e:
    check("confirmation picks by mean", False, repr(e))

print("-- sweep protections")
def code_of(fn):
    try:
        fn()
        return 0
    except sw.SweepExit as e:
        return e.code
try:
    # invalid run excluded from the winner; missing compare.json = None/invalid and retried on resume
    d = tempfile.mkdtemp()
    with open(d + "/base.yaml", "w") as f:
        yaml.safe_dump(base, f, sort_keys=False)
    with open(d + "/g.yaml", "w") as f:
        yaml.safe_dump({"network.wifi.retry_limit": [4, 10]}, f)
    st = {"fail10": True}
    def stub2(cfg_path, out_dir):
        rl = yaml.safe_load(open(cfg_path))["network"]["wifi"]["retry_limit"]
        if rl == 4:
            return {"score": 0.5, "valid": False, "passed": False}      # best score but lag-invalid
        if st["fail10"]:
            return {"score": None, "valid": False, "passed": False}
        return {"score": 2.0, "valid": True, "passed": False}
    sw.run_one = stub2
    sw.sweep(d + "/base.yaml", d + "/g.yaml", d + "/o", False, 3, 1)
    check("sweep: no compare.json is not eligible, no best.yaml", not os.path.exists(d + "/o/best.yaml"))
    st["fail10"] = False
    sw.sweep(d + "/base.yaml", d + "/g.yaml", d + "/o", True, 3, 1)
    best = yaml.safe_load(open(d + "/o/best.yaml"))
    rows = list(csv.DictReader(open(d + "/o/confirm.csv")))
    check("sweep: invalid run excluded from winner; empty-score row retried on resume",
          best["network"]["wifi"]["retry_limit"] == 10 and [r["index"] for r in rows] == ["1"], str(rows))
    # lag-invalid row with a score is kept (not rerun) on resume
    n = []
    sw.run_one = lambda c, o: n.append(1) or {"score": 2.0, "valid": True, "passed": False}
    sw.sweep(d + "/base.yaml", d + "/g.yaml", d + "/o", True, 3, 1)
    check("sweep: resume keeps lag-invalid scored rows", not n, f"{len(n)} reruns")
    # refused rerun without --resume, csv untouched
    before = open(d + "/o/sweep.csv").read()
    c = code_of(lambda: sw.sweep(d + "/base.yaml", d + "/g.yaml", d + "/o", False, 3, 1))
    check("sweep: rerun without --resume refused", c == 2 and open(d + "/o/sweep.csv").read() == before, f"code {c}")
    # changed grid refused on resume
    with open(d + "/g2.yaml", "w") as f:
        yaml.safe_dump({"network.wifi.retry_limit": [4, 11]}, f)
    c = code_of(lambda: sw.sweep(d + "/base.yaml", d + "/g2.yaml", d + "/o", True, 3, 1))
    with open(d + "/g3.yaml", "w") as f:
        yaml.safe_dump({"network.wifi.retry_limit": [4, 10], "time.max_lag_ms": [10]}, f)
    c3 = code_of(lambda: sw.sweep(d + "/base.yaml", d + "/g3.yaml", d + "/o", True, 3, 1))
    check("sweep: resume with a changed grid refused", c == 2 and c3 == 2, f"codes {c}, {c3}")
    # 3 consecutive failures stop the sweep
    with open(d + "/g4.yaml", "w") as f:
        yaml.safe_dump({"network.wifi.retry_limit": [1, 2, 3, 4, 5, 6]}, f)
    n = []
    sw.run_one = lambda c, o: n.append(1) or {"score": None, "valid": False, "passed": False}
    c = code_of(lambda: sw.sweep(d + "/base.yaml", d + "/g4.yaml", d + "/o4", False, 3, 1))
    check("sweep: stops after 3 consecutive failures", c == 3 and len(n) == 3 and os.path.exists(d + "/o4/sweep.csv"), f"code {c}, {len(n)} runs")
    # run_one itself: stale compare.json removed, malformed one gives None (fake test script)
    fr = tempfile.mkdtemp(); os.makedirs(fr + "/tests")
    sw.ROOT = fr
    out = fr + "/run"; os.makedirs(out)
    json.dump({"score": 0.1, "result": {"valid": True, "passed": True}}, open(out + "/compare.json", "w"))
    with open(fr + "/tests/containers_link_calibration.sh", "w") as f:
        f.write("#!/bin/sh\nexit 1\n")
    os.chmod(fr + "/tests/containers_link_calibration.sh", 0o755)
    r1 = sw.run_one(d + "/base.yaml", out)
    with open(fr + "/tests/containers_link_calibration.sh", "w") as f:
        f.write('#!/bin/sh\necho \'{"score": 1.0}\' > "$OUT/compare.json"\nexit 0\n')
    r2 = sw.run_one(d + "/base.yaml", out)
    check("sweep: run_one ignores stale and malformed compare.json", r1["score"] is None and not r1["valid"] and r2["score"] is None and not r2["valid"], f"{r1} {r2}")
except BaseException as e:
    check("sweep protections", False, repr(e))

print("-- simulated run conversion")
try:
    d = tempfile.mkdtemp()
    W = 1_700_000_000.0
    rows = [(W + 0.02 * i, 0.0, 0.0, 0.0) for i in range(50)]                 # 1 s hold at --from 0
    rows += [(W + 1.0 + 0.02 * j, 0.02 * j, 0.02 * j, 0.0) for j in range(1, 501)]   # 10 s of play, x = t_track
    with open(d + "/replay_log.csv", "w") as f:
        f.write("t_wall,t_track,x_m,y_m\n")
        for tw, tt_, x, y in rows:
            f.write(f"{tw:.6f},{tt_:.6f},{x:.6f},{y:.6f}\n")
    os.makedirs(d + "/ns3")
    with open(d + "/ns3/rssi.csv", "w") as f:
        f.write("t_s,rx_node,signal_dbm,noise_dbm,bytes,mode,t_wall_s\n")
        for k in range(0, 130):
            tw = W + 0.1 * k
            f.write(f"{0.1 * k:.1f},0,{-40 - (tw - W - 1.0):.3f},-95,100,OfdmRate6Mbps,{tw:.6f}\n")
            f.write(f"{0.1 * k:.1f},1,-20,-95,100,OfdmRate6Mbps,{tw:.6f}\n")      # other rx node: must be ignored
    with open(d + "/ns3/lag.csv", "w") as f:
        f.write("t_s,lag_ms\n0,1.5\n5,7.25\n10,3.0\n")
    with open(d + "/ping.txt", "w") as f:
        for i in range(55):
            send = W + 1.0 + 0.02 + 0.18 * i            # first ping at the first playing row; the last is still inside the play
            if i % 10 == 0 and i > 0:
                f.write(f"[{send + 0.2:.6f}] no answer yet for icmp_seq={i}\n")
            else:
                f.write(f"[{send + 0.004:.6f}] 64 bytes from 10.10.0.2: icmp_seq={i} ttl=64 time=4.00 ms\n")
    out = d + "/survey"
    r = subprocess.run([sys.executable, root + "/tools/link_sim_survey.py", d, "--ns3-log", d + "/ns3", "--rx-node", "0",
                        "--out", out], capture_output=True, text=True)
    check("sim survey: tool runs", r.returncode == 0, r.stderr.strip()[-300:])
    sv = ls.load_survey(out)
    check("sim survey: kind, lag", sv["meta"]["kind"] == "simulated" and sv["meta"]["max_lag_ms"] == 7.25, str(sv["meta"]))
    check("sim survey: window drops the hold", abs(sv["meta"]["duration_s"] - 9.98) < 0.01 and sv["track"][0]["t_s"] == 0.0,
          str(sv["meta"]["duration_s"]))
    check("sim survey: 10 polls", len(sv["polls"]) == 10, str(len(sv["polls"])))
    check("sim survey: 55 pings, 5 lost", len(sv["pings"]) == 55 and sum(p["lost"] for p in sv["pings"]) == 5,
          f"{len(sv['pings'])} pings")
    near = min(sv["pings"], key=lambda p: abs(p["t_s"] - (5.0 - 0.02)))
    check("sim survey: ping at 5 s has x ~ 5 m and RSSI -45", abs(near["x_m"] - 5.0) < 0.15 and near["rssi_dbm"] is not None
          and abs(near["rssi_dbm"] + 45.0) < 1.0, str(near))
    check("sim survey: poll rssi is the rx_node row", all(p["rssi_dbm"] < -40 for p in sv["polls"]),
          str([p["rssi_dbm"] for p in sv["polls"]]))
except BaseException as e:
    check("sim run conversion", False, repr(e))
sys.exit(0 if ok else 1)
PY
fail=$?

# ------------------------------------------------------------------ bad YAML rejected by the ns-3 scenario
echo "-- ns-3 scenario config checks"
BIN="$NS3_DIR/build/scratch/wifi_adhoc_tap/ns3.48-wifi_adhoc_tap-optimized"
if [ ! -x "$BIN" ]; then
    echo "SKIP  bad YAML rejected  (no binary at $BIN; run ns3/build_ns3.sh)"
else
    TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
    # each case: name | sed edit applied to two_agent_wifi.yaml (80211a) | key the abort message must name
    while IFS='|' read -r name edit key; do
        sed "$edit" "$ROOT/config/experiments/two_agent_wifi.yaml" > "$TMP/bad.yaml"
        { timeout 20 "$BIN" --config "$TMP/bad.yaml" --log-dir "$TMP/log" --duration 1 >/dev/null 2>"$TMP/err"; rc=$?; } 2>/dev/null
        if [ "$rc" -ne 0 ] && [ "$rc" -ne 124 ] && grep -q "$key" "$TMP/err"; then
            echo "PASS  bad YAML rejected: $name  ($(grep -m1 -o "msg=\"[^\"]*" "$TMP/err" | cut -c6-))"
        else
            echo "FAIL  bad YAML rejected: $name  (exit $rc, stderr: $(head -c 300 "$TMP/err" | tr '\n' ' '))"; fail=1
        fi
    done <<'CASES'
MinstrelHt with 80211a|s/rate_manager: ConstantRate/rate_manager: MinstrelHt/|network.wifi.rate_manager
spatial_streams 2 with 80211a|s/^    mac: adhoc/    mac: adhoc\n    spatial_streams: 2/|network.wifi.spatial_streams
short_guard_interval with 80211a|s/^    mac: adhoc/    mac: adhoc\n    short_guard_interval: true/|network.wifi.short_guard_interval
CASES
fi
exit $fail
