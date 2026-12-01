#!/usr/bin/env python3
"""Compare a simulated survey with the measured one against the fixed tolerances (calibration.tolerances in the YAML).

    compare_link.py --config YAML --half calib|valid --sim SURVEY_DIR --out DIR

The measured survey is calibration.survey_dir (a relative path is relative to the repository root), cut to --half
(tools/linksurvey.split). Targets for both sides use the same min_band_pings / min_band_answered. Run validity: the simulated survey.json "max_lag_ms" must be <= time.max_lag_ms.
Prints PASS/FAIL per check and `score X`; writes compare.json and compare.png; exit 0 only if every check passed.
Never use --half valid to tune: the validation half is for one final comparison.
"""
import argparse
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml

import linksurvey as ls


def _fmt(v):
    return "-" if v is None else f"{v:.2f}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True)
    ap.add_argument("--half", required=True, choices=["calib", "valid"])
    ap.add_argument("--sim", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    with open(a.config) as f:
        cfg = yaml.safe_load(f)
    cal = cfg["calibration"]
    tol = cal["tolerances"]
    limit = float(cfg["time"]["max_lag_ms"])
    # Relative survey_dir is relative to the repository (parent of tools/), not to the config: run directories under
    # logs/ hold copies of the config.
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    sdir = cal["survey_dir"] if os.path.isabs(cal["survey_dir"]) else os.path.join(root, cal["survey_dir"])
    kw = {"min_pings": tol["min_band_pings"], "min_answered": tol["min_band_answered"]}
    meas_sv = ls.split(ls.load_survey(sdir), a.half)
    sim_sv = ls.load_survey(a.sim)
    meas, sim = ls.targets(meas_sv, **kw), ls.targets(sim_sv, **kw)
    sim["max_lag_ms"] = sim_sv["meta"].get("max_lag_ms")
    res = ls.compare(meas, sim, tol, limit)
    sc = ls.score(meas, sim)

    for c in res["checks"]:
        print(f"{'PASS' if c['passed'] else 'FAIL'}  {c['name']}  measured {_fmt(c['measured'])}  simulated {_fmt(c['simulated'])}"
              f"  limit {c['limit']}")
    if not res["valid"]:
        lag = res["observed_lag_ms"]
        print("FAIL  run invalid: " + ("no ns-3 lag recorded" if lag is None else f"ns-3 lag {lag:.2f} ms > {limit:g} ms"))
    print(f"score {sc:.3f}")
    print("PASS  all checks" if res["passed"] else "FAIL  comparison")

    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "compare.json"), "w") as f:
        json.dump({"half": a.half, "config": a.config, "sim": a.sim, "score": sc, "result": res,
                   "measured": meas, "simulated": sim}, f, indent=2, default=str)

    fig, ax = plt.subplots(1, 3, figsize=(16, 4.5))
    for k, (title, key) in enumerate((("loss (%)", "loss_pct"), ("RTT p50 (ms)", "rtt_p50_ms"))):
        for off, (lab, t) in enumerate((("measured", meas), ("simulated", sim))):
            bs = [b for b in t["bands"] if b[key] is not None]
            ax[k].bar([b["bin_dbm"] + 1.2 + 2.4 * off for b in bs], [b[key] for b in bs], width=2.2, label=lab)
        ax[k].set_xlabel("RSSI band lower edge (dBm)")
        ax[k].set_title(title)
        ax[k].legend()
    for lab, sv, col in (("measured", meas_sv, "C0"), ("simulated", sim_sv, "C1")):
        pts = [(p["dist_m"], p["rssi_dbm"]) for p in sv["polls"] if p["rssi_dbm"] is not None and p["dist_m"] > 0]
        ax[2].scatter(*zip(*pts), s=6, alpha=0.4, color=col, label=lab) if pts else None
    ax[2].set_xscale("log")
    ax[2].set_xlabel("distance (m)")
    ax[2].set_ylabel("RSSI (dBm)")
    ax[2].set_title("RSSI vs distance")
    ax[2].legend()
    fig.suptitle(f"{os.path.basename(a.config)}  half={a.half}  score {sc:.2f}  {'PASS' if res['passed'] else 'FAIL'}")
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "compare.png"), dpi=110)
    sys.exit(0 if res["passed"] else 1)


if __name__ == "__main__":
    main()
