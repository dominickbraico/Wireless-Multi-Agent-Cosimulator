#!/usr/bin/env python3
"""Targets JSON for one half of a link survey: the numbers a simulated run is compared against.

Thin wrapper over tools/linksurvey.py (load_survey, split, targets). The survey directory is a measured walk
(track.csv, polls.csv, pings.csv, survey.json). --half selects calib (t < duration/2), valid (the rest) or all.
Output is JSON with the targets plus a "half" key; default is stdout.

  python3 tools/link_targets.py logs/link_survey/<name> --half calib [--out FILE] [--min-pings 50] [--min-answered 10]
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import linksurvey as ls  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description="Targets JSON for one half of a link survey.")
    ap.add_argument("survey_dir", help="survey directory written by the survey extraction")
    ap.add_argument("--half", required=True, choices=["calib", "valid", "all"],
                    help="calib = first half of the walk by time, valid = second half, all = everything")
    ap.add_argument("--out", help="write JSON to this file instead of stdout")
    # Defaults: a band is scored with >= 50 pings, and its RTT criteria need >= 10 answered pings. Fixed before any
    # run (calibration plan, 2026-12-01); change them only with a recorded reason.
    ap.add_argument("--min-pings", type=int, default=50, help="pings a band needs to be scored (default 50)")
    ap.add_argument("--min-answered", type=int, default=10,
                    help="answered pings a band needs for its RTT criteria (default 10)")
    a = ap.parse_args(argv)

    survey = ls.split(ls.load_survey(a.survey_dir), a.half)
    t = ls.targets(survey, min_pings=a.min_pings, min_answered=a.min_answered)
    t["half"] = a.half
    if a.out:
        with open(a.out, "w") as f:
            json.dump(t, f, indent=1)
            f.write("\n")
    else:
        json.dump(t, sys.stdout, indent=1)
        sys.stdout.write("\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
