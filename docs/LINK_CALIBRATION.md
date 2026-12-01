# Link calibration

How the emulated radio link is calibrated against a measured 802.11 survey, so that simulated ping loss and latency
follow the measured ones as a function of signal strength. The method transfers to other worlds because it matches
loss and latency per RSSI band and RSSI per distance, not the spots of one building. Results are not in this document
yet; the pass criteria are in [EXPERIMENTS.md](EXPERIMENTS.md), "Link calibration".

## Contents

- [Requirements](#requirements)
- [Data](#data)
- [Survey directory format](#survey-directory-format)
- [Metrics](#metrics)
- [Procedure](#procedure)
- [Hardware](#hardware)
- [Knobs](#knobs)
- [Recalibrating on your own survey](#recalibrating-on-your-own-survey)
- [Limitations](#limitations)

## Requirements

- The Docker deployment ([CONTAINERS.md](CONTAINERS.md)) with its images built, and the `batman_adv` kernel module
  loaded on the host (`sudo modprobe batman_adv`).
- ns-3 3.48 with the patches in `ns3/patches/`, as built into the `cosim-ns3` image.
- ROS 2 Jazzy (`rosbag2_py`) on the host, only to extract a survey from a bag.
- Python 3 with `numpy`, `pyyaml` and `matplotlib` on the host for the analysis tools.

## Data

The reference survey is one walk with a cart through floor 3 of the FMRB building:

| Item | Value |
|---|---|
| Bag | `floor3-one-node-3-trimmed`, recorded 2026-11-14 |
| SHA-256 of the bag's `.mcap` file | `1b8d2d40413f80bed06a45cd5e3e4a0221e8038130e44d81aa4948938d2444a9` |
| Link | Cart mesh node to fixed node B, one hop, batman-adv over 802.11s, 2.4 GHz channel 1, 20 MHz, 23 dBm |
| Duration | 650.9 s; calibration half 0 s to 325.45 s, validation half 325.45 s to 650.9 s |
| Pings | 5 per second, 56-byte payload, from a laptop on the cart node's Ethernet port |
| Radio poll | 1 per second, `iw station dump` signal of the last received frame |
| Position | RTAB-Map pose, 2-D; node B at the position of its `/marks` event |

The extracted survey is not in the repository. Extract it from the bag into `logs/` (gitignored):

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/extract_link_survey.py <bags>/floor3-one-node-3-trimmed --node B --out logs/link_survey/floor3-one-node-3-trimmed
```

The tool prints the SHA-256 of the `.mcap` file; compare it with the table above.
`config/experiments/fmrb_floor3_link.yaml` points `calibration.survey_dir` at this directory.

## Survey directory format

A measured survey and a simulated run use the same format, so both are scored by the same code
(`tools/linksurvey.py`). Positions are metres in a frame with node B at the origin. Times are seconds from the start of
the survey or of the simulated window.

| File | Columns or keys |
|---|---|
| `track.csv` | `t_s,x_m,y_m` |
| `polls.csv` | `t_s,x_m,y_m,dist_m,rssi_dbm`, plus `tx_bitrate_mbps,rx_bitrate_mbps,tx_mcs,expected_tput_mbps,batman_tq` when known (empty cell = unknown) |
| `pings.csv` | `seq,t_s,x_m,y_m,dist_m,lost,rtt_ms,rssi_dbm`; `lost` is 0 or 1, `rtt_ms` is empty when lost |
| `survey.json` | `kind` (`measured` or `simulated`), `source`, `source_sha256`, `start_local`, `duration_s`, `ping_interval_s`, `ping_payload_b`, `node_b_marked_xy`; a simulated survey adds `max_lag_ms` |

## Metrics

The same definitions apply to the measured survey and to a simulated run:

| Term | Definition |
|---|---|
| Lost ping | No RTT is ever logged for its sequence number. A late reply counts as answered |
| Send time | Reply time minus RTT for an answered ping; for a lost ping, the time ping reported no answer minus one interval (0.2 s) |
| Ping RSSI | The most recent RSSI sample at or before the ping's send time |
| RSSI band | 5 dB wide, lower edge `floor(rssi / 5) * 5` dBm |
| Scored band | The measured half has at least 50 pings in it |
| RTT-scored band | A scored band with at least 10 answered pings in the measured half |
| RSSI-vs-distance fit | Least squares of `rssi = A - 10 n log10(d)` over polls with `d` >= 1 m; residual σ with count - 2 degrees of freedom |
| Split | Calibration half: `t_s < duration_s / 2`. Validation half: the rest |
| Score | Mean absolute loss difference in percentage points over the scored bands, plus the mean absolute `ln(sim / meas)` over the RTT p50 and p95 pairs of the RTT-scored bands |

Notes on these definitions:

- In a simulated run, RSSI samples are one per whole second of the window: the last RSSI ns-3 reported at agent1
  (node 0) at or before that second. Pings sent before the first sample of the window have no RSSI. They count in the
  overall loss only, not in any band.
- The score leaves out an RTT pair when the simulated band has no answered pings, while the pass/fail check still fails
  that pair. A scored band absent from the simulation adds 100 percentage points to the loss term.
- The score ranks settings on the calibration half. It is not a pass criterion.

## Procedure

Each stage uses the calibration half only. The validation half is run once, at the end, with the chosen settings.

1. Fit path loss and shadowing offline from the calibration half. The output holds the fit (A, n, σ), the
   decorrelation distance and the per-band targets:

   ```bash
   python3 tools/link_targets.py logs/link_survey/floor3-one-node-3-trimmed --half calib
   ```

2. Write the fit into the loss chain of the configuration (`LogDistance` with `ref_loss_db = tx_power_dbm - A`,
   `CorrelatedShadowing` with `sigma_db` and `decorrelation_m`).
3. Replay the calibration half once and check RSSI against distance (the `fit` checks):

   ```bash
   tests/containers_link_calibration.sh --half calib
   ```

4. Sweep the receiver and retry settings (`phy.preamble_detection_min_rssi_dbm`, `phy.preamble_detection_snr_db`,
   `phy.rx_noise_figure_db`, `error_rate_model`, `retry_limit`), then the MAC queue settings
   (`mac_queue.max_delay_ms`, `mac_queue.max_packets`) with the receiver settings fixed. Each point is one run of
   step 3 with a modified configuration. A sweep tool is not implemented yet.
5. Keep the setting with the lowest score on the calibration half and write it into the configuration.
6. Run the validation half once and report PASS or FAIL:

   ```bash
   tests/containers_link_calibration.sh --half valid
   ```

What one run of `tests/containers_link_calibration.sh` does:

1. Copies the configuration, `tools/replay_pose_feed.py` and the survey's `track.csv` into the run directory, which is
   mounted at `/logs` in every container.
2. Starts ns-3 and the two agent containers with batman-adv, network only (`cosim.py up --mode net`).
3. In the ns-3 container, replays the track into the ns-3 pose port at 50 Hz: 30 s at the window's start position, then
   the window in real time. agent1 follows the track; agent2 stays at the origin. Both antennas are at
   `calibration.antenna_height_m`.
4. During the 30 s hold, pings agent2 from agent1 once a second until one answers, at most 25 s. Without an answer the
   run stops with `FAIL  no route before the window`.
5. When the hold ends, runs `ping -D -O -i 0.2 -s 56 -w <window + 2 s>` from agent1 to agent2's radio address.
6. Stops the stack, converts the run with `tools/link_sim_survey.py` into `<run dir>/sim_survey/` and compares it with
   the measured half with `tools/compare_link.py`, which writes `compare.json` and `compare.png`.

The run directory defaults to `logs/link_calibration_<half>_<timestamp>/`. ns-3 writes `rssi.csv`, `lag.csv` and the
other scenario logs to its `ns3/` subdirectory. `--window-s S` shortens the window to S seconds and `--no-compare`
skips step 6's comparison; both are for smoke runs only, and a shortened run is not a calibration result.

## Hardware

The surveyed nodes are GL.iNet GL-AR300M16-Ext. Per the product's published specifications, not verified on the
nodes: Qualcomm Atheros QCA9531, 2.4 GHz only, two-stream 802.11n, two detachable external antennas, OpenWrt with the
`ath9k` driver and Linux Minstrel-HT. The 802.11n configuration is inferred from the rate table in the polls, not read
from the radio configuration.

Measurements on a node would narrow the sweep ranges. None of them is collected:

| Measurement | Narrows | Status |
|---|---|---|
| Receive sensitivity per MCS (datasheet) | `phy.preamble_detection_min_rssi_dbm`, `phy.preamble_detection_snr_db` | Not collected |
| Noise floor, `iw dev <mesh if> survey dump` | `phy.rx_noise_figure_db` | Not collected |
| Retry limits, `iw phy` | `retry_limit` | Not collected |

## Knobs

Every key that changes simulated loss or latency. The effects listed are what the model is expected to do; none is
measured yet. [CONFIGURATION.md](CONFIGURATION.md) gives units, defaults and ns-3 attributes.

| Key | Raising it: expected effect on loss | Raising it: expected effect on latency |
|---|---|---|
| `network.wifi.phy.preamble_detection_min_rssi_dbm` | Higher at weak signal: frames below the threshold are never received | Higher: more retransmissions |
| `network.wifi.phy.preamble_detection_snr_db` | Higher at low SNR | Higher: more retransmissions |
| `network.wifi.phy.rx_noise_figure_db` | Higher: lower SNR at every distance | Higher: Minstrel-HT picks slower rates and retransmits more |
| `network.wifi.error_rate_model` | Categorical (`TableBased`, `Nist`): shifts the frame-error curve against SNR | Through retransmissions and rate choice |
| `network.wifi.retry_limit` | Lower: a frame gets more attempts | Higher tail: retried frames arrive later |
| `network.wifi.mac_queue.max_delay_ms` | Lower when frames wait long in the queue | Higher tail: older frames are still delivered |
| `network.wifi.mac_queue.max_packets` | Lower when the queue fills | Higher under load: longer queues |
| `network.channel.loss` `LogDistance` `exponent`, `ref_loss_db` | Higher at a given distance (lower RSSI); fitted offline, not swept | Through rate choice |
| `network.channel.loss` `CorrelatedShadowing` `sigma_db` | Wider spread of RSSI at a given distance; fitted offline, not swept | Through rate choice |
| `network.processing_delay_ms` | Unchanged | Every RTT rises by twice the value (one fixed delay per frame sent toward ns-3, each way) |

Fitting `network.processing_delay_ms` (procedure, Task 9 Stage 2; no value has been fitted yet):
X = (median of the measured RTT p50 over the scored bands that lose less than 1 %) minus (the same median simulated at
`processing_delay_ms: 0`), divided by 2, rounded to 0.1 ms, using the calibration half only.

## Recalibrating on your own survey

1. Record a walk with pings and radio polls, and extract it into the survey directory format above. For a bag with
   the same topic layout (`/net/radio_raw`, `/net/pings_raw`, `/rtabmap/pose`, `/marks`), use
   `tools/extract_link_survey.py`; otherwise write the four files with your own tool.
2. Copy `config/experiments/fmrb_floor3_link.yaml`. Set the radio keys to your hardware (standard, band, channel,
   width, streams, guard interval, transmit power), `calibration.survey_dir`, `calibration.survey_bag` and
   `calibration.antenna_height_m`.
3. Fix the tolerances in `calibration.tolerances` before the first run, and record the date.
4. Follow the procedure above with `--config <your yaml>`.

## Limitations

- One run, one link, one hop, one building. Nothing here is a statistic.
- RSSI is the signal of the last received frame of any type, including 1 Mbit/s batman-adv broadcasts.
- The real node's driver queues and airtime fairness are not modelled. The source of the multi-second late replies in
  the survey is unknown.
- Antenna heights and orientation were not recorded; both nodes are assumed at `calibration.antenna_height_m` (1 m).
  Distance is 2-D.
- The simulated MAC is ad hoc; the real one is 802.11s. Both carry batman-adv.
- The calibration and validation halves come from the same walk, so the validation is a weak hold-out.
- The nodes are GL.iNet GL-AR300M16-Ext (QCA9531, OpenWrt `ath9k`), per the product's published specifications, not
  verified on the nodes.
- ath9k's Adaptive Noise Immunity (ANI) adapts the detection thresholds at run time, while ns-3 uses one fixed
  threshold. The calibrated `preamble_detection_min_rssi_dbm`, `preamble_detection_snr_db` and `rx_noise_figure_db`
  are therefore effective averages.
- ath9k's Minstrel-HT can fall back to 802.11b rates (seen in 17 % of the survey's polls); ns-3's Minstrel-HT cannot for
  an HT peer.
- ath9k uses a multi-rate retry chain, which does not map one-to-one onto ns-3's single `retry_limit`.
- The external antennas' gain is absorbed in the fitted path loss rather than modelled separately.
- `network.processing_delay_ms` is one fixed delay. The real router CPU, driver and wired-hop time vary with CPU load and
  traffic; the model has no jitter and no load dependence.
- A sweep tool is not implemented. Calibrated values and results are not available yet.
