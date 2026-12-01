#!/usr/bin/env python3
"""Link-survey library: one format and one set of targets for a measured Wi-Fi walk and for a simulated run.

A survey is {"track": [...], "polls": [...], "pings": [...], "meta": {...}} (a directory of track.csv, polls.csv,
pings.csv, survey.json). Positions are metres, times seconds from survey start, RSSI dBm, RTT ms.
Modelling note: the RSSI fit is the log-distance law rssi = a - 10 n log10(d) on whatever the receiver reported;
it makes no claim about the physical environment.
"""
import csv
import json
import math
import os
import re
from collections import defaultdict

import numpy as np

TRACK_COLS = ["t_s", "x_m", "y_m"]
POLL_COLS = ["t_s", "x_m", "y_m", "dist_m", "rssi_dbm"]
POLL_OPT_COLS = ["tx_bitrate_mbps", "rx_bitrate_mbps", "tx_mcs", "expected_tput_mbps", "batman_tq"]
PING_COLS = ["seq", "t_s", "x_m", "y_m", "dist_m", "lost", "rtt_ms", "rssi_dbm"]
INT_COLS = {"seq", "lost"}

_REPLY = re.compile(r"^\[(\d+\.\d+)\] \d+ bytes from .*icmp_seq=(\d+) .*time=([\d.]+) ms(.*)$")
_NOANS = re.compile(r"^\[(\d+\.\d+)\] no answer yet for icmp_seq=(\d+)")


def _cell(col, text):
    if text == "":
        return None
    return int(text) if col in INT_COLS else float(text)


def _read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return [{k: _cell(k, v) for k, v in row.items()} for row in csv.DictReader(f)]


def _write_csv(path, cols, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for r in rows:
            w.writerow(["" if r.get(c) is None else repr(float(r[c])) if isinstance(r[c], float) else r[c] for c in cols])


def load_survey(path):
    with open(os.path.join(path, "survey.json")) as f:
        meta = json.load(f)
    return {"track": _read_csv(os.path.join(path, "track.csv")), "polls": _read_csv(os.path.join(path, "polls.csv")),
            "pings": _read_csv(os.path.join(path, "pings.csv")), "meta": meta}


def write_survey(path, survey):
    os.makedirs(path, exist_ok=True)
    # Optional poll columns are always written so a row round-trips with the same keys (empty cell = unknown).
    _write_csv(os.path.join(path, "track.csv"), TRACK_COLS, survey["track"])
    _write_csv(os.path.join(path, "polls.csv"), POLL_COLS + POLL_OPT_COLS, survey["polls"])
    _write_csv(os.path.join(path, "pings.csv"), PING_COLS, survey["pings"])
    with open(os.path.join(path, "survey.json"), "w") as f:
        json.dump(survey["meta"], f, indent=2)


def split(survey, half):
    """Rows by time: calib = first half of the walk (t_s < duration/2), valid = second half, all = everything."""
    if half not in ("calib", "valid", "all"):
        raise ValueError("half must be calib, valid or all")
    mid = survey["meta"]["duration_s"] / 2.0
    keep = {"calib": lambda t: t < mid, "valid": lambda t: t >= mid, "all": lambda t: True}[half]
    out = {k: [r for r in survey[k] if keep(r["t_s"])] for k in ("track", "polls", "pings")}
    out["meta"] = dict(survey["meta"])
    return out


def parse_ping_log(lines, interval_s):
    """Parse `ping -D -O` output. A seq is lost only if it has a no-answer line and never a reply (late replies count as
    answered; DUP! replies are ignored). Send time: reply time minus RTT, or for a lost ping the no-answer time minus one
    interval (ping -O reports a missing reply one interval after sending)."""
    reply, noans = {}, {}
    for line in lines:
        m = _REPLY.match(line.strip())
        if m:
            if "DUP!" in m.group(4):
                continue
            reply.setdefault(int(m.group(2)), (float(m.group(1)), float(m.group(3))))
            continue
        m = _NOANS.match(line.strip())
        if m:
            noans.setdefault(int(m.group(2)), float(m.group(1)))
    out = []
    for seq in sorted(set(reply) | set(noans)):
        if seq in reply:
            t, rtt = reply[seq]
            out.append({"seq": seq, "t_send_unix": t - rtt / 1000.0, "lost": 0, "rtt_ms": rtt})
        else:
            out.append({"seq": seq, "t_send_unix": noans[seq] - interval_s, "lost": 1, "rtt_ms": None})
    return out


def assign_rssi(pings, samples):
    """Set rssi_dbm on each ping from the latest sample with t_s <= the ping's t_s (None if none)."""
    s = sorted(samples, key=lambda r: r["t_s"])
    ts = [r["t_s"] for r in s]
    from bisect import bisect_right
    for p in pings:
        i = bisect_right(ts, p["t_s"]) - 1
        p["rssi_dbm"] = s[i]["rssi_dbm"] if i >= 0 else None


def _usable(polls, min_dist_m):
    return [p for p in polls if p.get("dist_m") is not None and p.get("rssi_dbm") is not None and p["dist_m"] >= min_dist_m]


def fit_log_distance(polls, min_dist_m=1.0):
    """Least squares of rssi = a - 10 n log10(d); sigma uses count-2 degrees of freedom."""
    u = _usable(polls, min_dist_m)
    if len(u) < 3:
        raise ValueError(f"fit_log_distance needs at least 3 polls at or beyond min_dist_m, got {len(u)}")
    lg = np.array([10 * math.log10(p["dist_m"]) for p in u])
    y = np.array([p["rssi_dbm"] for p in u])
    A = np.column_stack([np.ones(len(u)), -lg])
    (a, n), *_ = np.linalg.lstsq(A, y, rcond=None)
    ssr = float(np.sum((y - A @ np.array([a, n])) ** 2))
    return {"a_dbm": float(a), "n": float(n), "sigma_db": math.sqrt(ssr / (len(u) - 2)), "count": len(u)}


def decorrelation_m(polls, fit, step_m=0.5):
    """Distance along the track at which the fit residual's autocorrelation first drops below 1/e (None if never).
    Residuals are resampled onto a uniform arc-length grid first, so walking speed does not matter."""
    u = sorted(_usable(polls, 1.0), key=lambda p: p["t_s"])
    if len(u) < 3:
        return None
    r = np.array([p["rssi_dbm"] - (fit["a_dbm"] - 10 * fit["n"] * math.log10(p["dist_m"])) for p in u])
    xy = np.array([[p["x_m"], p["y_m"]] for p in u])
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])
    keep = np.concatenate([[True], np.diff(s) > 0])      # np.interp needs strictly increasing s
    s, r = s[keep], r[keep]
    if s[-1] < 2 * step_m:
        return None
    r0 = np.interp(np.arange(0, s[-1], step_m), s, r)
    r0 = r0 - r0.mean()
    var = float(np.mean(r0 * r0))
    if var == 0:
        return None
    prev = 1.0
    for k in range(1, len(r0)):
        rho = float(np.mean(r0[:-k] * r0[k:])) / var
        if rho < 1 / math.e:
            return (k - 1 + (prev - 1 / math.e) / (prev - rho)) * step_m
        prev = rho
    return None


def _pct(vals, q):
    return float(np.percentile(vals, q)) if vals else None


def band_table(pings, width_db=5, min_pings=50, min_answered=10):
    """Per-RSSI-band ping statistics; band lower edge = floor(rssi/width)*width. Pings without RSSI are skipped.
    scored: >= min_pings pings in the band; rtt_scored: >= min_answered answered pings."""
    groups = defaultdict(list)
    for p in pings:
        if p.get("rssi_dbm") is not None:
            groups[int(math.floor(p["rssi_dbm"] / width_db) * width_db)].append(p)
    rows = []
    for b in sorted(groups):
        g = groups[b]
        rtts = [p["rtt_ms"] for p in g if not p["lost"] and p["rtt_ms"] is not None]
        lost = sum(1 for p in g if p["lost"])
        rows.append({"bin_dbm": b, "pings": len(g), "lost": lost, "loss_pct": 100.0 * lost / len(g), "answered": len(rtts),
                     "rtt_p50_ms": _pct(rtts, 50), "rtt_p90_ms": _pct(rtts, 90), "rtt_p95_ms": _pct(rtts, 95),
                     "scored": len(g) >= min_pings, "rtt_scored": len(rtts) >= min_answered})
    return rows


def targets(survey, min_pings=50, min_answered=10):
    """The numbers a simulated run is compared against: RSSI fit, decorrelation distance, per-band ping stats, overall."""
    fit = fit_log_distance(survey["polls"])
    pings = survey["pings"]
    rtts = [p["rtt_ms"] for p in pings if not p["lost"] and p["rtt_ms"] is not None]
    lost = sum(1 for p in pings if p["lost"])
    return {"fit": fit, "decorrelation_m": decorrelation_m(survey["polls"], fit),
            "bands": band_table(pings, min_pings=min_pings, min_answered=min_answered),
            "overall": {"pings": len(pings), "lost": lost, "loss_pct": 100.0 * lost / len(pings) if pings else None,
                        "rtt_p50_ms": _pct(rtts, 50), "rtt_p95_ms": _pct(rtts, 95)},
            "duration_s": survey["meta"].get("duration_s")}


def _check(name, measured, simulated, limit, passed):
    return {"name": name, "measured": measured, "simulated": simulated, "limit": limit, "passed": bool(passed)}


def _ratio_ok(meas, sim, factor):
    return meas is not None and sim is not None and meas > 0 and sim > 0 and 1.0 / factor <= sim / meas <= factor


def compare(measured, simulated, tol, max_lag_ms):
    """Measured vs simulated targets (both from targets(), with the same min_pings/min_answered) against the fixed tolerances.
    max_lag_ms is the run-validity limit (time.max_lag_ms); the observed lag is simulated["max_lag_ms"] (from the
    simulated survey.json). A run with no recorded lag is invalid, not assumed fine. Ratio limits are symmetric:
    1/factor <= sim/meas <= factor. Only bands scored on the measured side are checked; an RTT check needs the measured
    band to be rtt_scored and fails if the simulated band has no answered pings."""
    checks = []
    mo, so = measured["overall"], simulated["overall"]
    checks.append(_check("overall loss", mo["loss_pct"], so["loss_pct"], tol["overall_loss_pp"],
                         mo["loss_pct"] is not None and so["loss_pct"] is not None
                         and abs(so["loss_pct"] - mo["loss_pct"]) <= tol["overall_loss_pp"]))
    sim_bands = {b["bin_dbm"]: b for b in simulated["bands"]}
    for mb in measured["bands"]:
        if not mb["scored"]:
            continue
        b = mb["bin_dbm"]
        sb = sim_bands.get(b)
        if sb is None or sb["pings"] == 0:
            checks.append(_check(f"band {b}: no simulated pings", mb["pings"], 0, None, False))
            continue
        checks.append(_check(f"band {b}: loss", mb["loss_pct"], sb["loss_pct"], tol["band_loss_pp"],
                             abs(sb["loss_pct"] - mb["loss_pct"]) <= tol["band_loss_pp"]))
        if mb["rtt_scored"]:
            for key, fkey in (("rtt_p50_ms", "band_rtt_p50_factor"), ("rtt_p95_ms", "band_rtt_p95_factor")):
                checks.append(_check(f"band {b}: {key[:-3].replace('_', ' ')}", mb[key], sb[key], tol[fkey],
                                     _ratio_ok(mb[key], sb[key], tol[fkey])))
    mf, sf = measured["fit"], simulated["fit"]
    for name, key, tkey in (("fit a", "a_dbm", "fit_a_db"), ("fit n", "n", "fit_n"), ("fit sigma", "sigma_db", "fit_sigma_db")):
        checks.append(_check(name, mf[key], sf[key], tol[tkey], abs(sf[key] - mf[key]) <= tol[tkey]))
    lag = simulated.get("max_lag_ms")
    valid = lag is not None and lag <= max_lag_ms
    return {"checks": checks, "valid": bool(valid), "observed_lag_ms": lag, "lag_limit_ms": max_lag_ms,
            "passed": bool(valid and all(c["passed"] for c in checks))}


def score(measured, simulated):
    """Single calibration objective (lower is better): mean |loss difference| in percentage points over the measured scored
    bands (a band missing from the simulation counts as 100 pp), plus the mean |ln(sim/meas)| over the RTT p50 and p95 pairs
    of the rtt_scored bands present in the simulation (0 if there are none)."""
    sim_bands = {b["bin_dbm"]: b for b in simulated["bands"]}
    loss, rtt = [], []
    for mb in measured["bands"]:
        if not mb["scored"]:
            continue
        sb = sim_bands.get(mb["bin_dbm"])
        if sb is None or sb["pings"] == 0:
            loss.append(100.0)
            continue
        loss.append(abs(sb["loss_pct"] - mb["loss_pct"]))
        if mb["rtt_scored"]:
            for k in ("rtt_p50_ms", "rtt_p95_ms"):
                if mb[k] and sb[k]:
                    rtt.append(abs(math.log(sb[k] / mb[k])))
    return (sum(loss) / len(loss) if loss else 0.0) + (sum(rtt) / len(rtt) if rtt else 0.0)
