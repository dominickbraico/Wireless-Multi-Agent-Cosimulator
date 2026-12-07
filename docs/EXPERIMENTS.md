# Experiments and tests

The test scripts, their outputs, their pass criteria and the results measured with them. Every result names its date,
configuration and command. All results are single runs on one machine unless stated; they are not statistics.

## Contents

- [Usage](#usage)
- [Test scripts](#test-scripts)
- [Leader-follower flight](#leader-follower-flight)
- [Rover drive test](#rover-drive-test)
- [Custom controller](#custom-controller)
- [batman-adv mesh](#batman-adv-mesh)
- [Isaac Sim stages](#isaac-sim-stages)
- [Demo with the Gazebo GUI](#demo-with-the-gazebo-gui)
- [Reference results](#reference-results)
- [Limitations](#limitations)

## Usage

Each script prints PASS and FAIL lines and takes `--config <yaml>`. The default configuration is
`config/experiments/two_agent_wifi.yaml` unless the table below names another.

Run a native script without sudo. The wrapper creates private user, network and mount namespaces and leaves the host
network untouched:

```bash
tests/run_rootless.sh tests/static_link.sh
```

Run a native script as root:

```bash
sudo tests/static_link.sh
```

Run a container script directly. It needs only Docker:

```bash
tests/containers_static_link.sh
```

## Test scripts

| Script | Deployment | Checks |
|---|---|---|
| `tests/static_link.sh` | Native | Ping and 2 Mbit/s UDP cross ns-3 with negligible loss; nothing flows with ns-3 stopped |
| `tests/ros2_isolation.sh` | Native | A ROS 2 talker and listener work through ns-3; no messages and no discovery with ns-3 stopped |
| `tests/swarm_qos.sh` | Loopback | `LeaderState` QoS: matching profiles deliver, mismatched profiles do not, invalid values are rejected |
| `tests/swarm_leader_follower.sh` | Native | The swarm node with a synthetic leader: loss, latency, tracking; nothing without ns-3 |
| `tests/pose_feed.sh` | Native | Positions applied in ns-3 match Gazebo within one update period |
| `tests/distance_sweep.sh` | Native | Moves one agent from 1 m to 200 m and back under traffic; plots RSSI, loss and latency |
| `tests/two_vehicles_fly.sh` | Native | Two PX4 vehicles each fly a square on the local domain |
| `tests/leader_follower_fly.sh` | Native | Leader-follower flight with every agent in the YAML |
| `tests/containers_static_link.sh` | Docker | Ping, UDP, isolation, pcap, lag, and that ns-3 runs the configured Wi-Fi standard |
| `tests/containers_leader_follower.sh` | Docker | The leader-follower flight with the same analysis and criteria |
| `tests/containers_rover.sh` | Docker | Two rovers each drive a square |
| `tests/containers_escort.sh` | Docker | Rover escort: rovers drive straight legs, a drone follows each over the radio |
| `tests/mesh_plan.sh` | Offline | The mesh-dropout flight plans, both modes, 40 seeds each |
| `tests/containers_mesh_dropout.sh` | Docker | The mesh-dropout flight; criteria in [MESH_DROPOUT.md](MESH_DROPOUT.md) |
| `tests/custom_relay.sh` | Loopback | The radio relay, YAML validation of the custom scenario, the radio analyzer, the template controller |
| `tests/containers_custom_template.sh` | Docker | The custom scenario with the template controller |
| `tests/containers_batman_static.sh` | Docker | batman-adv relays between two agents out of range of each other (network only) |
| `tests/containers_batman_transition.sh` | Docker | batman-adv reroutes while a drone flies out of range and back |
| `tests/px4_mavlink_link.sh` and four more | Docker | Isaac Sim stages A to F, below |

- `tests/static_link.sh` also checks the ns-3 lag and that the pcap holds 802.11 frames.
- `tests/distance_sweep.sh` takes about 3 minutes and compares against the prediction of `tools/link_budget.py`, which
  uses ns-3's table-based error model.
- All tests except the leader-follower flights and the mesh-dropout flight address `agent1` and `agent2` by name. A
  configuration used with them must contain those agents.

## Leader-follower flight

Fly every agent of the experiment, natively or in containers:

```bash
tests/run_rootless.sh tests/leader_follower_fly.sh --config config/experiments/five_agent_wifi.yaml
tests/containers_leader_follower.sh --config config/experiments/five_agent_wifi.yaml
```

The leader flies a square and publishes its position. Each follower receives it over the emulated link and flies to
`leader position + offset`. At the end, the leader's swarm node stops, and every follower must detect the link loss and
land.

| Environment variable | Meaning |
|---|---|
| `PX4_WORLD` | Gazebo world in `worlds/` |
| `SIDE`, `ALT`, `SPEED` | Square side (m), altitude (m), speed (m/s) |
| `OFFSET` | One offset forced on every follower |
| `OUT` | Log directory |

Outputs in the log directory:

| File | Contents |
|---|---|
| `formation_report.json` | All numbers, per follower |
| `formation.png` | Paths and formation error per follower |
| `comm_map.png` | Signal strength of every agent pair at mid-flight. See [SIGNAL_MODEL.md](SIGNAL_MODEL.md) |
| `link_vs_distance.png` | Swarm latency and loss against mean distance to the leader (more than one follower) |
| `swarm_follower_<agent>.csv` | Sequence number, latency and gap per message |
| `<agent>_flight.log`, `swarm_<agent>.log` | Node logs |
| `ns3/` | ns-3 summary, applied poses, `pair_rssi.csv`, lag and pcap files |
| `firewall_counters.txt` | What the radio firewall blocked, per agent |

Pass criteria:

| Criterion | Threshold |
|---|---|
| Flight | Every vehicle reaches altitude; the leader lands |
| Formation | Horizontal error p95 at most 5 m while the leader moves, against Gazebo ground truth |
| Stream | Sequence loss below 5 % per follower |
| Link loss | Every follower lands when the link goes away |
| Isolation | Only domain-42 traffic on the channel; no domain-0, XRCE or PX4-topic traffic |
| Validity | ns-3 lag within `time.max_lag_ms`; real-time factor at least `time.min_rtf` |

The formation threshold was fixed before the first run. "Run validity" in [ARCHITECTURE.md](ARCHITECTURE.md) defines
the validity window.

## Rover drive test

Start the Docker deployment with two Aion R1 rovers. The default configuration is
`config/experiments/rover_two_agent.yaml`:

```bash
tests/containers_rover.sh
```

Each rover arms in offboard mode, drives a 6 m square from its spawn point at 1 m/s and disarms. The two squares are
6 m apart. The test checks the vehicle in Gazebo, not the radio: no swarm traffic is sent, and ns-3 only receives the
poses.

| Item | Value |
|---|---|
| Vehicle | `agents[].vehicle: r1_rover`, PX4 airframe `4009_gz_r1_rover`, Gazebo model `r1_rover`, in the pinned PX4 commit |
| Scenario | `scenario.type: rover_drive`, driven by `orchestrator/scenario_rover.py` |
| Node | `rover_drive` in `ros2_ws/src/px4_offboard_control`; its docstring explains the choice of setpoint |
| Setpoint | PX4's generic offboard position setpoint, a target that moves at the set speed |
| Analyzer | `tools/analyze_rover.py` |

Pass criteria per rover, fixed before the first run:

| Criterion | Threshold |
|---|---|
| Sequence | Arms in offboard mode, reaches all four corners, disarms |
| PX4 position | Passes within 0.75 m of every corner |
| Ground truth | Passes within 1.0 m of every corner and ends within 1.5 m of the spawn point |
| Attitude | Ground-truth z varies by at most 0.35 m while driving |
| Validity | As for the leader-follower flight, measured from the go signal |

Outputs: `rover/rover_<agent>.csv` (PX4 local position), `<agent>_flight.log`, `rover_report.json`.

To drive the square again without restarting the containers, set `REPEAT=1`. After each drive the test waits: `touch
<log dir>/again` drives again from where the rovers stopped, and `touch <log dir>/stop` ends the run. With rovers,
`demo/run_container_demo.sh` does this with a prompt. `tools/rover_drive_again.sh <log dir>` starts one more drive in any
rover stack that is still up. Later drives write `<agent>_flight_run<N>.log` and `rover/rover_<agent>_run<N>.csv`. The
PX4 checks judge the first drive only; the ground-truth and validity checks cover every drive.

## Custom controller

The scenario and its contract are described in [CUSTOM_CONTROLLERS.md](CUSTOM_CONTROLLERS.md). The criteria below were
fixed on 2026-11-17 before the first run.

### Loopback test

Two or three relays stand in for agents, each bridging its own local domain to a shared radio domain. The test needs no
Docker, PX4 or ns-3, only ROS 2 Jazzy with the workspaces built and sourced:

```bash
(cd ros2_ws && colcon build --symlink-install)
(cd examples/template_ws && colcon build)
source ros2_ws/install/setup.bash
source examples/template_ws/install/setup.bash
tests/custom_relay.sh
```

| Check | Criterion |
|---|---|
| R1 | 100 distinct messages on a listed topic in agent A's local domain arrive in agent B's local domain, unchanged |
| R2 | No echo: 100 messages published in A are received exactly 100 times in A and in B; relay A logs 100 `tx` and 0 `rx` rows |
| R2b | 50 identical payloads published on each side at once: each side receives exactly 100 |
| R3 | A topic that is not listed does not cross |
| R4 | The radio-side QoS equals the topics file (reliable, transient_local, depth 3) |
| R4b | Reliable and transient_local: restarting relay B does not make relay A send again |
| E1 | An unknown message type makes the relay exit with code 2 and a message naming the type |
| R5 | 12 invalid `scenario.custom` sections are refused, each naming the key; a valid one with a space in its workspace path is accepted |
| A1 | `tools/analyze_radio.py` matches 9 of 10 hand-written messages by payload, reports 4 ms latency, and exits 1 below `--min-delivery` |
| C1 | The template controller without vehicles: three agents starting at 4 m, 6 m and 8 m agree within 0.1 m after 20 s through three relays |

The count checks use a reliable topic. They test the relay's forwarding, not loss.

| Date | Run | Outcome |
|---|---|---|
| 2026-11-17 | Single run, Cyclone DDS | All 23 checks PASS. C1: final spread 0.000 m, mean 5.65 m; delivery 1.000 on all 6 pairs |

### Template flight

Fly the template controller (`examples/template_ws`, altitude consensus) with
`config/experiments/custom_consensus.yaml`: four x500 on `px4_flat`, a 10 m triangle with its centroid, default radio
(16 dBm, range about 51 m), radio firewall on, start altitudes 4.0 m, 5.5 m, 7.0 m and 8.5 m, gain 0.3, 40 s of
consensus at 5 Hz:

```bash
python3 orchestrator/cosim.py build --config config/experiments/custom_consensus.yaml
tests/containers_custom_template.sh
```

`tools/analyze_custom.py` applies the criteria:

| Criterion | Threshold |
|---|---|
| Finished | Every agent's launch ends and no agent reports a failed launch or relay |
| Flight | Every agent takes off, lands and disarms |
| Start | Start altitudes span at least 3.0 m |
| Consensus | Over the last 5 s of the consensus phase, the measured altitudes (PX4 local position) are within 0.5 m of each other |
| Radio | Every ordered pair delivers at least 0.95 of `/swarm/state` |
| Isolation | No local-domain (0) RTPS, XRCE-DDS or PX4 topic names on the channel; radio-domain (42) RTPS present |
| Validity | ns-3 lag within `time.max_lag_ms`; Gazebo real-time factor at least `time.min_rtf` from the go signal |

Three variants check the cases the main run does not reach:

| Variant | Criterion |
|---|---|
| `CONTROL=1` | The relay carries `/swarm/unused` instead of `/swarm/state`: the final spread stays above 2.0 m |
| `BROKEN=launch` | The launch file is removed from the running containers: every agent reports `launch failed` and still finishes |
| `BROKEN=type` | A radio topic names a message type that does not exist: every agent reports `relay failed` naming the type, before the go signal |

Results, single runs on the development machine (16 cores, 31 GB), Docker, 2026-11-17:

| Run | Outcome | Measurements |
|---|---|---|
| Template, run 1 | FAIL: agent1's launch failed | `ros2 launch` refused `px4_ns:=` (an empty value, PX4 instance 0). Fixed by leaving empty arguments out; criteria unchanged |
| Template, run 2 | All checks PASS | Final altitudes 6.00 m for all four agents, spread 0.03 m; delivery 1.000 on all 12 pairs (194 to 196 messages each); latency p50 0.49 ms to 1.15 ms, p99 1.04 ms to 1.82 ms; ns-3 lag at most 0.088 ms; worst real-time-factor window 0.982 |
| `CONTROL=1` | All checks PASS | Final altitudes 4.00 m, 5.50 m, 7.00 m, 8.50 m, spread 4.52 m |
| `BROKEN=launch` | PASS | |
| `BROKEN=type`, run 1 | FAIL | Every relay refused the type and every agent stopped before the go signal, but the agent quoted `ros2 run`'s last line instead of the relay's reason, so the type was not named. The message was fixed; criteria unchanged |
| `BROKEN=type`, run 2 | PASS | |

Regression after the change: `tests/containers_leader_follower.sh` (default configuration, single run, 2026-11-17)
passed all checks, with formation error p95 1.74 m, swarm loss 0 %, ns-3 lag at most 0.103 ms and a worst
real-time-factor window of 0.992.

The relay latency figures cover relay to relay: the loopback hops between the controller nodes and the relays are not
included. The agents are 5.8 m to 10 m apart, far inside the range, so the run does not test delivery near the range
edge.

## batman-adv mesh

batman-adv runs in every agent over the emulated channel ([CONTAINERS.md](CONTAINERS.md), "Mesh routing"). Both tests
need the `batman_adv` kernel module on the host. The criteria were fixed on 2026-11-17 before the first scripted run;
the changes are listed below.

### Static line

`config/experiments/batman_line_static.yaml`: three agents at x = 0 m, 15 m and 30 m, 5 m up, transmit power 4 dBm
(range to the receiver floor about 20.5 m). The outer agents cannot hear each other. Network only:

```bash
tests/containers_batman_static.sh
```

| Check | Criterion |
|---|---|
| S1 | The same layout without batman-adv: agent1 -> agent3 answers 0 of 20 pings |
| S2 | With batman-adv: agent1 -> agent3 answers at least 19 of 20 pings |
| S3 | `batctl tr` from agent1 to agent3 lists agent2, then agent3 |
| S4 | agent2's `mesh0` capture holds the pings arriving from agent1 and leaving to agent3, and the replies back, with a batman-adv TTL one lower when leaving |
| S5 | Every frame an agent sends on `mesh0` is a batman-adv frame; the `mesh0` IP firewall counters are 0 |
| S6 | 10 pings of 3000 bytes agent1 -> agent3, at least 9 answered |
| S7 | Within 30 s of batman-adv starting, every ordered pair answers at least 4 of 5 pings |

### Transition flight

`config/experiments/batman_transition.yaml`: three x500 on `px4_flat`, agent1 at x = 0 m and agent2 at x = 14 m hover;
agent3 starts at x = 7 m and flies east to x = 27 m (27.7 m from agent1, beyond range; 13.3 m from agent2, in range),
holds 15 s and returns. Transmit power 4 dBm; mesh-dropout planner in excursion mode, seed 7. agent1 pings agent3 at 5
Hz throughout; the radio firewall admits ICMP echo for this (`allow_icmp_echo`):

```bash
tests/containers_batman_transition.sh
```

`tools/analyze_batman.py` applies the criteria:

| Check | Criterion |
|---|---|
| T1 | agent1's next hop toward agent3 is agent3 before the modelled drop of their link, agent2 during it for at least 5 s, agent3 after recovery |
| T2 | Ping agent1 -> agent3: at least 90 % answered; total outage at most 10 s |
| T3 | Heartbeats: the longest LOST-to-UP interval between agent1 and agent3 is at most 10 s |
| T4 | ns-3 lag and real-time factor as in the other scenarios; no local-domain RTPS, XRCE or PX4 topic names on `radio0`; domain-42 RTPS present; only batman-adv frames sent on `mesh0` |
| T5 | agent2's `mesh0` capture holds agent1's pings to agent3 and the replies, at least 20 frames in each of the four directions |

Definitions: the modelled drop is where ns-3's `pair_rssi.csv` has agent1-agent3 below the receiver floor, mapped to
wall time with `pose_applied.csv`. The ping outage is the sum of (gap - 0.2 s) over consecutive replies more than 0.5 s
apart.

| Date | Criterion change | Reason |
|---|---|---|
| 2026-11-17 | S5 restated: the agents' frames on `mesh0`, instead of PX4 and DDS isolation | The static test is network only, so there is no PX4 or DDS traffic; T4 checks that isolation |
| 2026-11-17 | S6, S7 and T5 added | Before their first runs |
| 2026-11-17 | S5 and T4 count only frames whose source is the agent's own `mesh0` MAC | Transition run 1: the captures also held frames arriving from the host's Docker bridge, which never enter ns-3. The criterion always said "frames the agents send"; the measurement now matches it |

### Results

Single runs on the development machine (16 cores, 31 GB), Docker, batman-adv 2024.0 on Linux 6.8.0-149, 2026-11-17:

| Run | Outcome | Measurements |
|---|---|---|
| Static, run 1 | S5 FAIL, others PASS | The `mesh0` firewall was installed only with the radio firewall, which network-only runs leave off. Fixed: it is installed whenever batman-adv runs |
| Static, run 2 | All 7 PASS | S2: 20 of 20, round trip 1.1 ms to 3.1 ms. S4: 20 frames in each direction, TTL 50 arriving, 49 leaving. S6: 10 of 10. S7: neighbours answered after 0.1 s to 2.8 s, agent1 and agent3 after 27.6 s and 27.7 s |
| Transition, run 1 | T1, T3 and validity PASS; T2, T4 (`mesh0`) and T5 FAIL | The radio firewall dropped ICMP: 0 of 411 pings. The `mesh0` count included 85 frames from the host's Docker bridge. Fixed by `allow_icmp_echo` and the measurement change above |
| Transition, run 2 | All 9 PASS | Route via agent2 from 27 s to 44 s after take-off; modelled drop 20.5 s. Ping 397 of 420 (94.5 %), outage 4.8 s. Longest heartbeat loss 3.7 s. agent2 relayed 83 to 84 frames each way. ns-3 lag at most 0.4 ms; worst real-time-factor window 0.999 |
| Transition, `demo/run_container_demo.sh --no-gui --no-map --no-prompt` | All 9 PASS | Route via agent2 from 28 s to 43 s. Ping 392 of 421 (93.1 %), outage 6.0 s. Longest heartbeat loss 4.6 s. agent2 relayed 81 to 82 frames each way |

Observations, not tested explanations:

- A two-hop route took about 28 s to form after batman-adv started (S7), against 0.1 s to 2.8 s for neighbours. It is
  consistent with batman-adv IV building up its route quality from originator messages, one per second at the default
  interval.
- At each switch from direct to relayed, the pings stopped for 4.8 s to 6.2 s, while batman-adv waited for the direct
  route's quality to decay. A shorter `orig_interval_ms` should shorten this; it was not tested.

## Isaac Sim stages

The stages belong to the experimental Isaac Sim driver described in [CONTAINERS.md](CONTAINERS.md). The criteria of
each stage were fixed before its first run. Stages C to F need `COSIM_ACCEPT_ISAAC_EULA=Y` and images built with
`python3 orchestrator/cosim.py build --config config/experiments/isaac_one_agent.yaml`.

Results come from two setups. Both use PX4 commit `2fc441493eb887199c279e2eff990f3f4cd0deef`.

| Setup | Dates | Hardware | Isaac Sim | Pegasus Simulator |
|---|---|---|---|---|
| 5.1 | 2026-11-03 to 2026-11-10 | Ubuntu 24.04, RTX 5060 Ti, driver 580.178.04, 16 cores | 5.1.0 | v5.1.0 |
| 6.2 | 2026-12-06 | Ubuntu 24.04 (kernel 7.0), RTX 5070 Ti, driver 595.112.07, Core Ultra 7 265K (20 cores), 31 GB | 6.2.0 | v5.1.0 with `adapters/isaac_sim/patches/pegasus-isaac-6.2.patch` |

The repository now builds the 6.2 setup. Stages A and B were not re-run on it: stage A uses no Isaac Sim, and stage B
runs outside the project's stack.

### Stage A: PX4 attaches to an external MAVLink simulator

The test needs no GPU and no Isaac Sim. It starts a stub TCP server (`tools/mavlink_sim_stub.py`) and PX4 from the
`cosim-px4-runtime` image with `PX4_SIM_MODEL=none_iris` and `PX4_SIM_HOST_ADDR` set to the stub:

```bash
tests/px4_mavlink_link.sh [--instance N]
```

| Criterion | Threshold |
|---|---|
| Connection | The PX4 log contains `Simulator connected on TCP port <4560+N>.` |
| Traffic | The stub receives at least 1 byte from PX4 |
| Environment | The PX4 environment has no `PX4_GZ_*` variable |

| Date | Run | Outcome |
|---|---|---|
| 2026-11-03 | Instance 0 (port 4560), single run | PASS |
| 2026-11-03 | Instance 1 (port 4561), single run | PASS |

The stage shows the connection only. The stub sends no sensor data and does not parse MAVLink.

### Stage B: Isaac Sim, Pegasus and the pinned PX4, outside the project's stack

Criterion: one Iris is armed and taken off by command. Within 60 s of the take-off command, both PX4's local position
and the vehicle's height in Isaac Sim rise by at least 2.0 m.

| Date | Run | Outcome |
|---|---|---|
| 2026-11-03 | Single run, headless, container `nvcr.io/nvidia/isaac-sim:5.1.0` | PASS |

Measured in that run:

| Quantity | Value |
|---|---|
| Height in Isaac Sim | From 0.07 m to 2.0 m within 10 s; settled at about 2.58 m |
| PX4 local z | -2.52 m (NED) |
| Simulated time over wall time, 10 s windows, whole run | Minimum 0.55, median 0.85, maximum 1.31 (n = 193) |
| PX4 `poll timeout` errors during start-up | 32 |

Conditions: Pegasus listened on TCP 4560 with `connection_ip` set to `0.0.0.0` and `px4_autolaunch` false. PX4 ran in a
second container and was commanded with `px4-commander`. The scene was Isaac's default ground plane, loaded from
NVIDIA's asset server; this run's container had internet access. Pegasus documents PX4 1.14.3 as its pairing; the
pinned PX4 is `v1.18.0-beta1-706-g2fc441493e`.

Not tested in this stage: flight beyond take-off, several vehicles, ns-3, a rendered scene, sensors.

### Stage C: the `isaac` simulator driver

Run the driver checks with `config/experiments/isaac_one_agent.yaml`:

```bash
COSIM_ACCEPT_ISAAC_EULA=Y tests/containers_isaac_ready.sh
```

| Check | Criterion |
|---|---|
| 1 | A vehicle with no Isaac definition (`r1_rover`) is refused by name |
| 2 | Without an `nvidia` runtime, the generator stops with a message that names the NVIDIA Container Toolkit |
| 3 | Without `COSIM_ACCEPT_ISAAC_EULA=Y`, it stops with a message that names the variable |
| 4 | The Compose file reserves a GPU for the simulator service only, and that service has no `GZ_` variable |
| 5 | `cosim up` brings the simulator, ns-3 and agent1 up healthy, and agent1 reports PX4 ready |
| 6a, 6b | The running `px4` process has `PX4_SIM_MODEL=none_iris` and no `PX4_GZ_*` variable |
| 7 | A `camera` block without a positive `width`, `height` or `rate_hz` is refused with a message that names the key |

| Date | Criterion change | Reason |
|---|---|---|
| 2026-11-04 | Check 6 reads the environment of the running `px4` process from `/proc` (6a, 6b) | As first written it read PX4's log, which never prints the environment, so it could not fail |
| 2026-11-04 | Check 7 added | Review of the camera configuration |

| Date | Run | Outcome |
|---|---|---|
| 2026-11-03 | Single run, checks 1 to 6 in their first form | All PASS; check 6 rested on the form that could not fail |
| 2026-11-04 | Single run, checks 1 to 7 | All PASS |
| 2026-12-06 | Setup 6.2, single run, checks 1 to 7 | All PASS |

The stage shows start-up only. The Gazebo path was re-run after the change: `tests/containers_leader_follower.sh`
(default configuration, single run) passed all checks, with formation error p95 1.79 m, swarm loss 0 % and a worst
real-time-factor window of 1.000.

### Stage D: pose feed to ns-3

Run the pose-feed checks with `config/experiments/isaac_one_agent.yaml`:

```bash
COSIM_ACCEPT_ISAAC_EULA=Y tests/isaac_pose_feed.sh
```

Part A tests `adapters/isaac_sim/pose_feed.py` against the pose feed contract without Docker. Part B runs the stack,
arms agent1's PX4 and sends `takeoff`.

| Check | Criterion |
|---|---|
| A1 | Datagrams are JSON with exactly the keys `seq`, `t_sim`, `t_wall`, `agents`; positions equal the stored position plus `antenna_offset` |
| A2 | The rate is the configured one within 30 %; `seq` rises by 1; `t_wall` does not decrease |
| A3 | After 1.5 s without an update, the last pose is still sent at the same rate and `t_wall` advances |
| A4 | A new position is sent after the next update |
| B1 | The antenna z in `ns3/pose_applied.csv` rises by `MIS_TAKEOFF_ALT` within 0.5 m |
| B2 | No gap longer than 1.0 s between applied samples after arming |

| Date | Run | Outcome |
|---|---|---|
| 2026-11-03 | First full run | B1 FAIL from a test defect: the test read `MIS_TAKEOFF_ALT` with `param show`, which prints nothing for an unused parameter. The criterion was not changed. |
| 2026-11-03 | Single run after the fix (`param show -q`) | All PASS. B1: rise 2.52 m for 2.50 m, resting antenna z 0.16 m. B2: longest gap 0.02 s over 2272 samples |
| 2026-12-06 | Setup 6.2, single run | All PASS. B1: rise 2.52 m for 2.50 m, resting antenna z 0.16 m. B2: longest gap 0.02 s over 2265 samples |

The stage shows that the vehicle position in Isaac Sim reaches ns-3 and follows a take-off.

### Stage E: real-time factor of an Isaac Sim run

Isaac Sim has no equivalent of Gazebo's `/stats` topic. `rtf_from_poses` in `tools/timehealth.py` takes the factor from
the pose feed: simulated seconds (`t_sim`) over wall seconds (`t_wall_apply_s`) across 5 consecutive applied samples.
The feed repeats the last pose while the simulator is blocked, so a stall counts as a factor of 0.

`tools/analyze_isaac.py <log dir> <yaml>` judges a run. The criterion is the `time.rtf_window_s` sliding mean against
`time.min_rtf` over the flight window. The flight window runs from the first sample whose antenna z is 0.3 m above the
median z of the first 10 s, to the last sample. A run with no pose samples or no flight is "run not certified".

Test the function on synthetic streams and the analyzer on a run directory:

```bash
tests/timehealth_isaac.sh [--logs DIR]
```

| Synthetic stream | Expected |
|---|---|
| Real time | Factor 1.0 |
| Half speed | Factor 0.5 |
| A 2 s stall | Factor 0 in the stall; the sliding mean fails |
| Too few samples | No value |

The criteria test that a number is produced correctly, not that Isaac Sim meets `min_rtf`.

| Date | Run | Outcome |
|---|---|---|
| 2026-11-03 | `tests/timehealth_isaac.sh --logs <stage D run>`, single run | All PASS |
| 2026-11-03 | The stage D run: one Iris, empty scene, no sensors, take-off to 2.5 m | Flight window (40.3 s): worst 5 s mean 0.975, worst sample 0.68. Whole stream: worst 5 s mean 0.731. ns-3 lag at most 1.687 ms |
| 2026-11-03 | Cross-check on a Gazebo run of `tests/containers_leader_follower.sh` | Pose-derived: median 1.000, worst 5 s mean 0.997, samples 0.80 to 1.20. Gazebo `/stats`: median 1.000, worst 5 s mean 1.000 |
| 2026-12-06 | Setup 6.2, `tests/timehealth_isaac.sh --logs <stage D run>`, single run | All PASS |
| 2026-12-06 | Setup 6.2, the stage D run | Flight window (43.0 s): worst 5 s mean 2.391, mean 2.408, worst sample 2.18. Whole stream: worst 5 s mean 2.236. ns-3 lag at most 2.884 ms. `WARN  not paced to wall time` |

- The pose-derived value agrees with Gazebo's own on the sliding mean and is noisier per sample.
- The stage B figures were measured over a whole run that includes the wait for PX4. They are not comparable with the
  flight-window figure.
- The flight-window mean of the stage E run was above 1. A later version of the analyzer printed 1.158 for that log.
  The log directory was not kept, so that number is not reproducible.

### Stage F: camera path

One Isaac Sim camera on the vehicle (`agents[].camera`) streams over the management network to the agent container,
never over the emulated radio. Run it with `config/experiments/isaac_camera.yaml` (320 x 240 at 15 Hz):

```bash
COSIM_ACCEPT_ISAAC_EULA=Y tests/isaac_camera_path.sh
```

| Check | Criterion |
|---|---|
| Part A | The frame protocol and the receiver `orchestrator/camera_sink.py` work without Docker (A1 to A6) |
| F1 | The average frame rate at the receiver, from arming to the end of the flight window, is at least 10 frames/s |
| F2 | Each frame has `width x height x 3` bytes, and at least 90 % of frames are not constant |
| F3a | The receiver's recorded sender address equals the simulator's management address |
| F3b | The ns-3 pcap holds frames, and none to or from TCP port 5700 + `px4_instance` |
| F4 | The flight-window real-time factor stays at or above `time.min_rtf` (0.95) with the camera on |

A frame is not constant when the standard deviation of a byte sample exceeds 1.0.

| Date | Criterion change | Reason |
|---|---|---|
| 2026-11-04 | F3a added; the former F3 becomes F3b | The pcap check alone is weak: the stream is on the management network by construction and the radio was nearly idle |
| 2026-11-04 | Part A checks A5 and A6 added | The receiver now binds the agent's management address only and keeps partial frames across receive timeouts |

| Date | Run | F1 (frames/s) | F2 | F3 | F4 worst 5 s mean | Flight-window mean | Outcome |
|---|---|---|---|---|---|---|---|
| 2026-11-03 | 1 | 16.9 (766 frames in 45.2 s) | Pass | Pass, 9 frames in the pcap | 0.986 | 1.12 | All PASS |
| 2026-11-03 | 2, with `save_every: 100` | 15.6 (706 frames in 45.2 s) | Pass | Pass | 0.952 | 1.03 | All PASS |
| 2026-11-04 | 3, after the review fixes | 16.2 | Pass | F3a and F3b pass | 0.900 | 1.062 | F4 FAIL |
| 2026-11-04 | 4, after the review fixes | Not recorded here | Pass | F3a and F3b pass | 1.021 | 1.111 | All PASS |
| 2026-12-06 | 5, setup 6.2 | 27.1 (1223 frames in 45.2 s) | Pass | F3a and F3b pass, 9 frames in the pcap | 1.712 | 1.807 | All PASS |

Observations:

- Each frame is 230 400 bytes, so the stream is about 3.6 MB/s. All frames were 320 x 240 x 3 bytes and none was
  constant.
- Frames rendered before the receiver connects are dropped. In run 1, sequence numbers 1 to 74 were missing.
- Saved frames of run 2 show the lit scene: a red post, grey ground, horizon and sky.
- The offline simulator container logs material compile errors for materials on NVIDIA's asset server (`Linen_Blue`,
  `Carpet_Gray`). The saved frames show no sign of them.
- The highest 5 s window mean was 1.219 in run 3 and 1.236 in run 4.
- F4 is met in three of four runs. The margin is small, and the run-to-run variation exceeds any difference between
  runs with and without the camera (stage E, no camera, one run: 0.975). The cause of the 0.900 run is not
  investigated. The threshold is unchanged.

Finding: Isaac Sim's simulation is not paced to wall time. A frame rate above the configured 15 Hz follows from
simulated time running faster than wall time. Gazebo holds its factor at 1.000 by its own setting. A factor above 1
means that vehicle dynamics advance faster than the wall-clock ROS 2 nodes and ns-3 expect, and the validity check,
a lower bound, does not catch it. `tools/analyze_isaac.py` prints the flight-window mean and the highest 5 s window
mean, and a `WARN  not paced to wall time` line when the flight-window mean exceeds 1.05. The value 1.05 was chosen on
2026-11-04 without reference to a result. It is a warning, not a criterion.

### Four multirotors in the mesh-dropout scenario

Run the mesh-dropout scenario with four Pegasus Iris vehicles in Isaac Sim. The configuration uses the scenario and
radio settings of `four_agent_mesh_dropout.yaml` (seed 7, transmit power 4 dBm, *D* = 20.5 m):

```bash
COSIM_ACCEPT_ISAAC_EULA=Y tests/containers_mesh_dropout.sh --config config/experiments/isaac_four_agent_mesh_dropout.yaml
```

The criteria are those of [MESH_DROPOUT.md](MESH_DROPOUT.md), fixed before the first run on 2026-11-10, with one
substitution. The real-time factor comes from the pose feed of the first agent (`rtf_from_poses`), judged over the same
window against the same `time.min_rtf` (0.95) with the same 5 s sliding mean. A run without a real-time-factor source
fails that check.

| Date | Run | Outcome |
|---|---|---|
| 2026-11-10 | Setup 5.1, single run, headless, no camera | Not valid: the real-time-factor check FAILED. Every other check passed. |
| 2026-12-06 | Setup 6.2, single run, headless, no camera | Not valid: the real-time-factor check FAILED. The no-unexplained-loss check FAILED (2 of 8 `LOST` events). Every other check passed. |

| Quantity | Setup 5.1 | Setup 6.2 |
|---|---|---|
| Real-time factor, worst 5 s window mean | 0.291 | 0.721 |
| Real-time factor, flight-window mean; highest 5 s window mean | 0.594; 0.666 | 0.778; 0.803 |
| Real-time factor, 10 s means over the whole run | 0.26 to 0.32 for the first 40 s of the pose stream, then 0.58 to 0.65 | Not computed |
| Distance from spawn after touchdown | 0.03 m to 0.21 m | 0.03 m to 0.17 m |
| `LOST` after the modelled drop; `UP` relative to the modelled recovery | 1.0 s to 1.3 s; -0.4 s to +0.7 s | 0.3 s to 1.5 s; -0.2 s to +1.0 s |
| agent3 fully disconnected | 17.8 s | 17.8 s |
| ns-3 lag | At most 7.87 ms (limit 10 ms) | At most 0.218 ms (limit 10 ms) |
| Unexplained `LOST` events | 0 | 2: agent1 and agent4 lost agent2 at ns-3 t = 156.8 s, for 1.8 s and 2.2 s |

- All four vehicles armed, took off, flew their plans in offboard mode, landed and disarmed. ns-3 modelled the three
  planned drops of agent3's links, and the heartbeats showed them in both directions. No `LOST` event was unexplained.
- Simulated time ran at about 0.6 of wall time while ns-3 and the ROS 2 nodes ran at wall time. The figures show that
  the pipeline works with several Isaac vehicles. They are not valid measurements of the scenario.
- One Iris runs at or above 1.0 (stages E and F), so four vehicles do not hold real time on this machine with the scene
  script as written.
- A likely cause, read from the code and not measured: with Pegasus' default lockstep (`enable_lockstep`), each 250 Hz
  physics step waits in turn for an actuator message from each vehicle's PX4, so the waits add up.
- This is the first run with more than one Isaac vehicle, and the first Isaac flight commanded by the ROS 2 offboard
  nodes. Stages B and D use `px4-commander`.
- Setup 6.2, unexplained `LOST` events: agent2 was 4 m to 13 m from every other agent, with a modelled signal of -64 dBm
  to -76 dBm against the -82 dBm floor. ns-3's capture on agent2 holds its frames at a steady 6 per second. agent1's
  capture holds 1 to 4 of them per second in the same seconds, and agent3 also missed some of agent2's heartbeats. The
  frames were lost on the emulated channel, not at the simulator. The cause inside ns-3 is not established; collisions
  between broadcast frames, which 802.11 does not retry, are one candidate. It is a single run.

### Two rovers in the rover drive test

Run the rover drive test with two Aion R1 rovers in Isaac Sim (`adapters/isaac_sim/rover.py`, PX4 airframe
`10090_none_r1_rover`). The configuration uses the spawn points and scenario of `rover_two_agent.yaml`:

```bash
COSIM_ACCEPT_ISAAC_EULA=Y tests/containers_rover.sh --config config/experiments/isaac_rover_two_agent.yaml
```

The criteria are those of the [rover drive test](#rover-drive-test), with one substitution: the real-time factor comes
from the pose feed of the first agent (`rtf_from_poses`), as for the four multirotors.

| Date | Run | Outcome |
|---|---|---|
| 2026-12-06 | Setup 6.2, single run, with Pegasus lockstep | FAIL: the simulation stopped 3 s after arming; neither rover reached a corner |
| 2026-12-06 | Setup 6.2, single run, rover without lockstep | Not valid: the real-time-factor check FAILED. Every driving check passed. |
| 2026-12-06 | Setup 6.2, single run, `REPEAT=1` with two drives | PASS: every check, real-time factor worst window 0.958; the second drive completed on both rovers |

| Quantity | agent1 | agent2 |
|---|---|---|
| PX4 position, worst closest approach to a corner | 0.44 m | 0.37 m |
| Ground truth, worst closest approach to a corner | 0.41 m | 0.43 m |
| Ground truth, distance from spawn at the end | 0.42 m | 0.40 m |
| Ground-truth z range while driving | 0.03 m | 0.02 m |

| Quantity | Value |
|---|---|
| Real-time factor, worst 5 s window mean | 0.902 |
| Real-time factor, mean over the 35 s from the go signal | 1.038, samples 0.28 to 1.46 |
| ns-3 lag | At most 2.32 ms (limit 10 ms) |

- The worst window comes from one dip, about 15 s after the go signal, with five samples below 0.6. Its cause is not
  investigated.
- In the run with lockstep, simulated time stopped at 22.43 s and PX4 logged `simulator_mavlink` poll timeouts. See
  [CONTAINERS.md](CONTAINERS.md), Isaac Sim implementation facts.

### Rover escort on Rivermark

Two Aion R1 rovers drive at 1.5 m/s along the boulevard south of NVIDIA's Rivermark plaza, in opposite directions on
either side of the median. Runs 1 and 2 used 100 m legs starting 106 m apart; from run 3 the rovers start 33 m apart
and drive 55 m, passing each other and ending 81 m apart. An Iris escorts each rover at 8 m, following the rover's position as it
arrives over the emulated radio. Each drone listens only to its own rover (`swarm_node` `leader_id`). A rover stops
broadcasting 3 s after it disarms, and its drone then lands on the link loss. At 16 dBm the links reach about 51 m.

```bash
tools/fetch_isaac_world.sh https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/4.5/Isaac/Environments/Outdoor/Rivermark/rivermark.usd
COSIM_ACCEPT_ISAAC_EULA=Y tests/containers_escort.sh
```

The route was placed by raycasts against the environment's colliders and checked in a top-down render: the median is
straight to within 0.11 m over 120 m, neither lane has a step over 2 mm, and nothing lies above the road within 30 m.

Pass criteria, fixed before the first run (`tools/analyze_escort.py`):

| Criterion | Threshold |
|---|---|
| Rover sequence | Arms in offboard mode, completes its leg, disarms |
| Rover ground truth | Ends within 2.0 m of the planned end, never more than 1.5 m from the planned line, z range at most 0.35 m |
| Drone sequence | Reaches its altitude, lands and disarms, and lands after its rover stopped broadcasting |
| Tracking while the rover drives | Horizontal error to rover + offset: median at most 2.5 m, 95th percentile at most 5.0 m; median height within 1.0 m of the set altitude |
| Radio | The rover's state arrives while it drives with no gap over 1.0 s |
| Validity | As for the leader-follower flight, measured from the go signal |

| Date | Run | Outcome |
|---|---|---|
| 2026-12-06 | Setup 6.2, run 1, first load of the environment | Not valid: the real-time-factor check FAILED (worst window 0.463). Every other check passed. |
| 2026-12-06 | Setup 6.2, run 2 | Not valid: the real-time-factor check FAILED (worst window 0.797). Every other check passed. |
| 2026-12-06 | Setup 6.2, run 3, 55 m legs starting 33 m apart | Not valid: the real-time-factor check FAILED (worst window 0.814). Every other check passed: rover end errors 0.74 and 0.64 m, drone tracking median 1.93 and 1.98 m, longest message gap 0.12 s. |

| Quantity (run 2) | agent1 / agent2 | agent3 / agent4 |
|---|---|---|
| Rover end error, worst distance from the line | 0.68 m, 0.20 m | 0.69 m, 0.20 m |
| Rover z range (the road falls 0.21 m along the leg) | 0.20 m | 0.23 m |
| Drone tracking error, median / 95th percentile / max | 2.03 / 2.12 / 2.16 m | 2.00 / 2.08 / 2.15 m |
| Drone median height above spawn | 7.76 m | 7.77 m |
| Rover messages received while driving, longest gap | 654, 0.11 s | 653, 0.12 s |

- The tracking error is close to constant: the follower trails its moving target by about 1.4 s at 1.5 m/s.
- Real-time factor: in run 2 it held 0.78 to 0.85 in every 10 s window, as with four Iris on the ground box (0.78). In
  run 1 it rose from 0.16 to 0.48 over the first 40 s, then held about 0.75. Run 1 read the environment from disk for
  the first time; the cause of its slow start is not otherwise established.
- ns-3 lag at most 4.12 ms (run 1) and 0.30 ms (run 2).

## Demo with the Gazebo GUI

Run the leader-follower flight natively with the Gazebo GUI. The default world is Baylands, whose terrain downloads
from Gazebo Fuel on first use (about 500 MB). The demo needs sudo:

```bash
demo/run_gui_demo.sh [--config YAML] [--world NAME] [--record] [--wireshark] [--no-gui] [--no-prompt]
```

| Tool | Purpose |
|---|---|
| `demo/monitor.py <log dir>` | Live terminal dashboard |
| `demo/cleanup.sh [--config YAML]` | Stops leftover processes and removes network plumbing after an interrupted run |
| `demo/run_container_demo.sh` | The same demo on the Docker deployment, without sudo, with a live signal map. See [CONTAINERS.md](CONTAINERS.md) |

The demo flies every agent in the configuration.

With an Isaac Sim configuration, `demo/run_container_demo.sh` opens Isaac Sim's own window instead of the Gazebo GUI:

```bash
COSIM_ACCEPT_ISAAC_EULA=Y demo/run_container_demo.sh --config config/experiments/isaac_four_agent_mesh_dropout.yaml
```

The script sets `COSIM_ISAAC_GUI=1`. The simulator container then runs Isaac Sim with a window on the host's X11
display; the X11 socket and a copy of the display's cookie are mounted into the container, and its network stays
internal. The scene is the flat ground box with two lights. The window redraws 20 times per wall-clock second.
`--world` and the trail markers do not apply. The host needs an X11 session and `xauth`.

| Date | Run | Outcome |
|---|---|---|
| 2026-11-10 | Single run, `--no-prompt`, same hardware and versions as the four-multirotor run | The window opened (1440 x 900) and the live map ran. All flight, link and isolation checks passed. The real-time-factor check FAILED: worst 5 s window mean 0.465, flight-window mean 0.547 |
| 2026-12-06 | Setup 6.2 (Isaac Sim stages), single run, `--no-prompt` | The window opened and the live map ran. All flight, link and isolation checks passed, with no unexplained `LOST` event. The real-time-factor check FAILED: worst 5 s window mean 0.632, flight-window mean 0.688 |

A GUI run is a demonstration, not a valid measurement.

## Reference results

Single runs on the development machine (16 cores, 31 GB), Cyclone DDS, world `px4_flat`, a 10 m square at 5 m altitude
and 1.5 m/s. The native runs use `tests/run_rootless.sh tests/leader_follower_fly.sh`; the Docker runs use
`tests/containers_leader_follower.sh`. They show that the pipeline works.

| Configuration | Deployment | Followers | Formation error p50 / p95 (m) | Swarm loss | Swarm latency p50 / p99 (ms) | ns-3 max lag (ms) |
|---|---|---|---|---|---|---|
| `five_agent_wifi.yaml` | Native | 4, at 8 m to 32 m | 1.62 to 1.65 / 1.74 to 1.79 | 0 % | 1.15 to 1.28 / 1.74 to 2.34 | 0.11 |
| `two_agent_wifi.yaml` | Native | 1, at 3 m | 1.64 / 1.82 | 0 % | 1.06 / 1.44 | 0.09 |
| `five_agent_wifi.yaml` | Docker | 4, at 8 m to 32 m | 1.65 to 1.68 / 1.81 to 1.88 | 0 % | 1.37 to 1.56 / 2.10 to 2.67 | 0.57 |
| `two_agent_wifi.yaml` | Docker | 1, at 3 m | 1.67 / 1.84 | 0 % | 1.11 / 1.57 | 0.28 |

- The steady formation error of about 1.7 m equals roughly 1.1 s of lag at 1.5 m/s. The radio is not the cause.
- With the default receiver model, all followers are inside the range of about 51 m, so latency changes little with
  distance. Gradual degradation needs the `per_limited` receiver model with followers near 100 m.

Distance at which UDP loss reaches 1 %, 50 % and 99 % in the distance sweep:

| Configuration | Distance at 1 % / 50 % / 99 % loss |
|---|---|
| `two_agent_wifi.yaml` | 51.5 m, a hard step |
| `two_agent_wifi_snr_floor.yaml` | 95 m, a hard step |
| `two_agent_wifi_per_limited.yaml` | 101 m / 105.5 m / 110.5 m |

## Limitations

- Runs are real-time. A run is valid only if the lag and real-time-factor checks pass. A machine with too few cores for
  the number of vehicles fails them.
- Results are single runs. Repeat them and report variance before citing them.
- The distance-sweep figures come from runs that predate the current script layout. They are not repeated.
- The cause of the 1.7 m formation error is not tested. It is consistent with PX4's position-loop response combined
  with position-only setpoints (no velocity feed-forward).
- Extra gz-transport clients during a measured window, for example one `gz service` call per measurement, stall the
  Gazebo server and lower the real-time factor.
- The demo's overview camera and `demo/monitor.py` are laid out for the two-agent configuration. The dashboard shows
  only `agent1` and `agent2`.
- Custom controller: the template run 2 used the image before the `BROKEN=type` message fix; that fix changes only
  the failure path. Not tested: delivery near the range edge, more than one radio topic, C++ controller nodes.
- Isaac Sim: the agreement of its world frame with ns-3's frame is assumed, not tested. Pacing the simulation to wall
  time and an upper bound on the real-time factor are not implemented.
- Isaac Sim stage C does not fly the vehicle; stage D does not measure the real-time factor; stage E uses an empty
  scene with no sensors.
- Isaac Sim stage F: material realism offline is not established, and a camera penalty on the real-time factor cannot
  be excluded.
- Isaac Sim with several vehicles does not hold real time on the development machine, and the cause is not
  investigated. Not tested: two or three vehicles, lockstep off, a camera with several vehicles.
- The rendered picture of the Isaac Sim window (lighting, camera framing) is not inspected.
