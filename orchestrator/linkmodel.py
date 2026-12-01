#!/usr/bin/env python3
"""The signal model the experiment YAML describes, evaluated in Python: the same arithmetic ns-3 does for the channel.

Used by the map (tools/plot_comm_map.py) when a run has no ns-3 pair log, and by the mesh-dropout planner
(orchestrator/mesh_plan.py) to place waypoints where a link is predicted to drop. Derivation: docs/SIGNAL_MODEL.md.

    rx_power_dbm(cfg, d)      mean received power in dBm at antenna distance d (m): tx power minus the chained LogDistance losses
    shadowing_sigma_db(cfg)   standard deviation (dB) of the random shadowing ns-3 adds around that mean (0 if none)
    floor_dbm(cfg)            receiver preamble-detection RSSI floor: a frame weaker than this is never detected
    dropout_range_m(cfg)      distance at which the modelled signal reaches the floor
"""
import math

# Loss types ns-3 applies as zero-mean random terms in dB around the LogDistance mean. The Python model returns the mean
# only, so it skips them. Nakagami fading is zero-mean in linear power (mean of a Gamma(m, P/m) variate is P), not in dB;
# its dB mean is slightly negative (about -2.5 dB for m = 1, smaller for larger m), which this model ignores.
ZERO_MEAN_TYPES = ("CorrelatedShadowing", "Nakagami")


def tx_power_dbm(cfg):
    return float(cfg["network"]["wifi"]["tx_power_dbm"])


def rx_power_dbm(cfg, d):
    """Mean received power at distance d (m) after the configured chain of LogDistance losses, as ns-3 computes it.
    Random terms (ZERO_MEAN_TYPES) are left out: ns-3's value for a given pair differs from this by its shadowing draw."""
    p = tx_power_dbm(cfg)
    for m in cfg["network"]["channel"]["loss"]:
        if m["type"] in ZERO_MEAN_TYPES:
            continue
        if m["type"] != "LogDistance":
            raise SystemExit(f"loss model {m['type']} is not supported by the Python link model "
                             f"(LogDistance; {', '.join(ZERO_MEAN_TYPES)} are skipped as zero-mean)")
        # ns-3 3.48 LogDistancePropagationLossModel::DoCalcRxPower: inside the reference distance only the reference loss applies
        p -= m["ref_loss_db"]
        if d > m["ref_distance_m"]:
            p -= 10.0 * m["exponent"] * math.log10(d / m["ref_distance_m"])
    return p


def shadowing_sigma_db(cfg):
    """Total standard deviation (dB) of the CorrelatedShadowing entries: root-sum-square, as independent normal terms
    in dB add in variance. 0.0 when there are none. Nakagami fading is not included."""
    return math.sqrt(sum(float(m["sigma_db"]) ** 2 for m in cfg["network"]["channel"]["loss"]
                         if m["type"] == "CorrelatedShadowing"))


def floor_dbm(cfg):
    return float(cfg["network"]["wifi"].get("phy", {}).get("preamble_detection_min_rssi_dbm", -82.0))


def dropout_range_m(cfg, floor=None):
    """Distance (m) at which the modelled signal falls to the dropout floor, by bisection over the same chain of losses
    (received power only decreases with distance for LogDistance). None if it does not reach the floor within 100 km."""
    floor = floor_dbm(cfg) if floor is None else floor
    lo, hi = 1e-3, 1e5
    if rx_power_dbm(cfg, hi) >= floor:
        return None
    for _ in range(80):
        mid = (lo * hi) ** 0.5
        lo, hi = (mid, hi) if rx_power_dbm(cfg, mid) >= floor else (lo, mid)
    return hi
