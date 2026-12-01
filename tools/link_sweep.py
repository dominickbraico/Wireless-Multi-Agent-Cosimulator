#!/usr/bin/env python3
"""Grid sweep over experiment-YAML keys with the link calibration test, then a confirmation round.

    link_sweep.py --config YAML --grid GRID.yaml --out DIR [--resume] [--confirm-top K] [--repeats R]

GRID.yaml maps dotted YAML keys to value lists, e.g. network.wifi.phy.preamble_detection_min_rssi_dbm: [-82, -85, -88].
An integer segment indexes a list (network.channel.loss.0.exponent). A YAML null in a list sets the key to null.
For every combination of the Cartesian product (key order as in the grid file):
  DIR/<i>/experiment.yaml is written, `OUT=DIR/<i> tests/containers_link_calibration.sh --config ... --half calib`
  runs (real time, about window + 90 s), and DIR/sweep.csv gets one row (index, repeat, key values, score, valid, passed).
Confirmation: the K valid combinations with the lowest single-run scores are rerun R more times each (DIR/<i>_r<j>/,
rows with repeat j). A combination's score is the mean over its 1 + R runs, its spread the max - min. DIR/confirm.csv
lists them and DIR/best.yaml is the config with the lowest mean. A single run never picks the winner: batman-adv timing,
Minstrel-HT probing and real-time scheduling vary between runs even with seeded propagation. A confirmed combination
with any invalid run (ns-3 lag above time.max_lag_ms) or a missing result is not eligible.
--resume skips runs already in sweep.csv, after checking that its key columns and recorded values match the current
grid expansion (exit 2 otherwise); rows with no score (no compare.json) are rerun, rows with a score and valid=0 (lag-
invalid) are kept. Without --resume an existing sweep.csv is never overwritten (exit 2). After 3 consecutive runs with
no compare.json the sweep stops (exit 3, CSV kept); Ctrl-C exits 130 with the rows written so far kept.
Only the calibration half is ever swept; never tune on the validation half.
"""
import argparse
import copy
import csv
import itertools
import json
import os
import subprocess
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OVERHEAD_S = 90          # stack start-up, hold, teardown and conversion around the replayed window (observed, not exact)


class SweepExit(Exception):
    def __init__(self, code, msg):
        super().__init__(msg)
        self.code = code


MAX_CONSECUTIVE_FAILURES = 3


def set_key(cfg, dotted, value):
    """Set a dotted key in nested mappings; an integer segment indexes a list. Missing mapping parents are created; list indexes must exist."""
    parts = dotted.split(".")
    node = cfg
    for p in parts[:-1]:
        node = node[int(p)] if isinstance(node, list) else node.setdefault(p, {})
    last = parts[-1]
    if isinstance(node, list):
        node[int(last)] = value
    else:
        node[last] = value


def expand_grid(base, grid):
    """-> list of (assignment {dotted key: value}, config) over the Cartesian product; base is not modified."""
    keys = list(grid)
    out = []
    for vals in itertools.product(*(grid[k] for k in keys)):
        cfg = copy.deepcopy(base)
        for k, v in zip(keys, vals):
            set_key(cfg, k, v)
        out.append((dict(zip(keys, vals)), cfg))
    return out


def run_one(cfg_path, out_dir):
    """One real-time calibration run; returns {score, valid, passed} (score None, valid False if no compare.json).
    The test exits non-zero when a check fails, which is a result, not an error."""
    os.makedirs(out_dir, exist_ok=True)
    stale = os.path.join(out_dir, "compare.json")
    if os.path.exists(stale):
        os.remove(stale)         # a run that dies before the compare step must not inherit an old result
    env = dict(os.environ, OUT=os.path.abspath(out_dir))
    with open(os.path.join(out_dir, "sweep_run.log"), "w") as log:
        subprocess.run([os.path.join(ROOT, "tests/containers_link_calibration.sh"), "--config", os.path.abspath(cfg_path),
                        "--half", "calib"], env=env, stdout=log, stderr=subprocess.STDOUT)
    try:
        with open(stale) as f:
            c = json.load(f)
        return {"score": float(c["score"]), "valid": bool(c["result"]["valid"]), "passed": bool(c["result"]["passed"])}
    except (OSError, ValueError, KeyError, TypeError):      # missing, partial or malformed compare.json
        return {"score": None, "valid": False, "passed": False}


def _enc(v):
    return json.dumps(v)         # null -> "null", round-trips through csv


def _window_s(cfg):
    try:
        sd = cfg["calibration"]["survey_dir"]
        sd = sd if os.path.isabs(sd) else os.path.join(ROOT, sd)
        with open(os.path.join(sd, "survey.json")) as f:
            return json.load(f)["duration_s"] / 2.0
    except (KeyError, OSError, ValueError):
        return 450.0          # fallback: half of the 900 s walk


def sweep(config, grid_path, out, resume=False, confirm_top=3, repeats=2):
    with open(config) as f:
        base = yaml.safe_load(f)
    with open(grid_path) as f:
        grid = yaml.safe_load(f)
    combos = expand_grid(base, grid)
    keys = list(grid)
    os.makedirs(out, exist_ok=True)
    csv_path = os.path.join(out, "sweep.csv")
    cols = ["index", "repeat"] + keys + ["score", "valid", "passed"]
    done = {}                  # (index, repeat) -> row; a later row for the same run replaces an earlier one
    if os.path.exists(csv_path) and not resume:
        raise SweepExit(2, f"{csv_path} exists: use --resume to continue it, or pick a new --out (it is the only record of earlier runs)")
    if os.path.exists(csv_path):
        with open(csv_path, newline="") as f:
            rd = csv.DictReader(f)
            if rd.fieldnames != cols:
                raise SweepExit(2, f"--resume: sweep.csv columns {rd.fieldnames} differ from the grid's {cols}")
            for r in rd:
                i = int(r["index"])
                if i >= len(combos) or any(r[k] != _enc(combos[i][0][k]) for k in keys):
                    raise SweepExit(2, f"--resume: sweep.csv row for combination {i} does not match the current grid/config")
                if r["score"] != "":          # no score = no compare.json: rerun it
                    done[(i, int(r["repeat"]))] = r
            # a changed base config is not detectable here beyond the grid keys; use a new --out when it changes
    if not os.path.exists(csv_path):
        with open(csv_path, "w", newline="") as f:
            csv.writer(f).writerow(cols)

    n_conf = min(confirm_top, len(combos))
    est = (len(combos) + n_conf * repeats) * (_window_s(base) + OVERHEAD_S)
    print(f"{len(combos)} combinations + {n_conf} x {repeats} confirmation runs, estimated {est / 3600:.1f} h "
          f"(= (combinations + K*R) x (window {_window_s(base):.0f} s + {OVERHEAD_S} s))", flush=True)

    fails = [0]

    def do(i, rep, cfg, assign):
        if (i, rep) in done:
            return done[(i, rep)]
        d = os.path.join(out, str(i) if rep == 0 else f"{i}_r{rep}")
        os.makedirs(d, exist_ok=True)
        cp = os.path.join(d, "experiment.yaml")
        with open(cp, "w") as f:
            yaml.safe_dump(cfg, f, sort_keys=False)
        res = run_one(cp, d)
        fails[0] = fails[0] + 1 if res.get("score") is None else 0
        row = {"index": i, "repeat": rep, **{k: _enc(assign[k]) for k in keys},
               "score": "" if res.get("score") is None else repr(float(res["score"])),
               "valid": int(bool(res.get("valid"))), "passed": int(bool(res.get("passed")))}
        with open(csv_path, "a", newline="") as f:
            csv.DictWriter(f, cols).writerow(row)
        done[(i, rep)] = {k: str(v) for k, v in row.items()}
        print(f"run {i}" + (f" r{rep}" if rep else "") + f": score {row['score'] or '-'} valid {row['valid']} passed {row['passed']}", flush=True)
        if fails[0] >= MAX_CONSECUTIVE_FAILURES:
            raise SweepExit(3, f"{fails[0]} consecutive runs produced no compare.json (see {d}/sweep_run.log); stopping, sweep.csv kept")
        return done[(i, rep)]

    for i, (assign, cfg) in enumerate(combos):
        do(i, 0, cfg, assign)
    ranked = sorted((i for i in range(len(combos)) if done[(i, 0)]["valid"] == "1" and done[(i, 0)]["score"] != ""),
                    key=lambda i: float(done[(i, 0)]["score"]))
    top = ranked[:confirm_top]
    conf = []
    for i in top:
        assign, cfg = combos[i]
        for rep in range(1, repeats + 1):
            do(i, rep, cfg, assign)
        runs = [done[(i, r)] for r in range(repeats + 1)]
        ok = all(r["valid"] == "1" and r["score"] != "" for r in runs)
        sc = [float(r["score"]) for r in runs if r["score"] != ""]
        conf.append({"index": i, **{k: _enc(assign[k]) for k in keys}, "runs": len(runs),
                     "scores": ";".join(repr(s) for s in sc), "mean": repr(sum(sc) / len(sc)) if sc else "",
                     "spread": repr(max(sc) - min(sc)) if sc else "", "eligible": int(ok)})
    ccols = ["index"] + keys + ["runs", "scores", "mean", "spread", "eligible"]
    with open(os.path.join(out, "confirm.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, ccols)
        w.writeheader()
        w.writerows(conf)
    elig = [c for c in conf if c["eligible"]]
    if not elig:
        print("no confirmed combination with all runs valid: no best.yaml", file=sys.stderr)
        return None
    best = min(elig, key=lambda c: float(c["mean"]))
    with open(os.path.join(out, "best.yaml"), "w") as f:
        yaml.safe_dump(combos[best["index"]][1], f, sort_keys=False)
    print(f"best: combination {best['index']}, mean {float(best['mean']):.3f} over {best['runs']} runs, "
          f"spread {float(best['spread']):.3f} -> {out}/best.yaml")
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True)
    ap.add_argument("--grid", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--resume", action="store_true", help="skip runs already in sweep.csv")
    ap.add_argument("--confirm-top", type=int, default=3, help="valid combinations to rerun (default 3)")
    ap.add_argument("--repeats", type=int, default=2, help="reruns per confirmed combination (default 2)")
    a = ap.parse_args()
    try:
        return 0 if sweep(a.config, a.grid, a.out, a.resume, a.confirm_top, a.repeats) else 1
    except SweepExit as e:
        print(str(e), file=sys.stderr)
        return e.code
    except KeyboardInterrupt:
        print("interrupted; rows written so far are in sweep.csv (rerun with --resume)", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
