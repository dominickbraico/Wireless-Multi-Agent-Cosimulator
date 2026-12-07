#!/usr/bin/env python3
"""Isaac Sim scene for the cosimulator: one vehicle per agent (a Pegasus multirotor or a rover), each listening for its own PX4 SITL.

    /isaac-sim/python.sh vehicle_sim.py --config <experiment_run.yaml>       (started by orchestrator/sim_main.py in the simulator container)

For every agent in the YAML (vehicle type from orchestrator/vehicles.py, `isaac` entry) it spawns the vehicle at `spawn_pose` (the Pegasus Iris, or a rover from
adapters/isaac_sim/assets/ driven by rover.py) and opens a
MAVLink server on TCP 4560 + px4_instance on all interfaces: PX4 connects out to it (PX4_SIM_HOST_ADDR, orchestrator/simulators.py). Pegasus waits
for PX4's first heartbeat inside its step, so the simulation steps from the start. /logs/.isaac_ready is written after the first steps (the container health check).
Scene: a fixed box as ground (no NVIDIA asset: the container's network has no internet), or, with simulator.isaac_world, an NVIDIA environment
fetched beforehand into the host mirror (tools/fetch_isaac_world.sh), referenced at /World/env. Its world frame is used as it is: spawn_pose z must
be on its ground (the environment's colliders), which this script does not check. Multirotors come from Pegasus; rovers from rover.py.
Camera (agents with a `camera:` block): one Isaac Sim camera on the vehicle body, rendered at its configured rate (the scene is only rendered on steps where a frame
is due) and streamed to the agent container (adapters/isaac_sim/camera_stream.py, orchestrator/camera_sink.py). The scene then gets a distant light, a dome light and four coloured
posts around the origin so the image is not black or constant.
Pose feed: adapters/isaac_sim/pose_feed.py, a thread in this process sending each vehicle's position plus `antenna_offset` to ns-3 at network.pose.rate_hz.
Modelling note: Isaac Sim's world frame is taken as East-North-Up with the origin ns-3 uses, as for Gazebo (docs/CONTAINERS.md, pose feed): the vehicles are spawned at `spawn_pose`
in that frame and Pegasus reports positions in it. Nothing here checks that frame against anything else.
GUI (COSIM_ISAAC_GUI=1, set by demo/run_container_demo.sh through orchestrator/simulators.py): Isaac Sim opens its window on the host's X11 display instead of running headless. The scene
gets the two lights and the viewport camera is placed to frame the spawn points; the window is redrawn GUI_FPS times per wall-clock second (not every physics step, which would
slow the simulation further). For demonstrations only: rendering costs simulation speed, and a GUI run was never checked for run validity.
The viewport camera can follow the vehicles (follow_cam.py): COSIM_ISAAC_CAMERA at start, /logs/camera while running (an agent name, all, top, free).
"""
import argparse
import os
import sys
import time

import yaml

ap = argparse.ArgumentParser()
ap.add_argument("--config", required=True)
args = ap.parse_args()
cfg = yaml.safe_load(open(args.config))

import vehicles                                              # orchestrator/ is on PYTHONPATH (isaac-entrypoint.sh)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import camera_sink
import camera_stream
import pose_feed

from isaacsim import SimulationApp
GUI = os.environ.get("COSIM_ISAAC_GUI") == "1"
GUI_FPS = 20.0                                               # window redraws per wall-clock second in GUI mode
simulation_app = SimulationApp({"headless": not GUI})        # must follow the import directly (Pegasus examples)

import omni.timeline
import isaac6_compat                                          # Isaac Sim 6.2.0 fixes; must be applied before the World is created
isaac6_compat.apply()
from isaacsim.core.api.world import World                     # Isaac Sim 6.x: omni.isaac.core is gone
from scipy.spatial.transform import Rotation

# Pegasus' params.py asks NVIDIA's asset server for its root path when imported and raises if it cannot be reached. The simulator container is on an
# internal network (no internet) and this scene loads no NVIDIA asset, so the lookup is answered with an empty path (observed failure: RuntimeError
# "Could not find assets root folder"). The Iris model is a local file inside Pegasus. NVIDIA environments (Hospital, Warehouse, ...) are unavailable.
import isaacsim.storage.native as _nucleus
_nucleus.get_assets_root_path = lambda *a, **k: ""

from pegasus.simulator.params import ROBOTS
from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from rover import Rover, RoverConfig                          # adapters/isaac_sim/rover.py: wheeled vehicles on Pegasus' Vehicle

LOGS = "/logs"
timeline = omni.timeline.get_timeline_interface()
pg = PegasusInterface()
pg._world = World(**pg._world_settings)
world = pg.world
# Ground: a fixed box 400 m x 400 m x 0.2 m whose top face is z = 0. `world.scene.add_default_ground_plane()` is not used: it loads its plane from NVIDIA's
# asset server (observed: RuntimeError "Could not find assets root folder" on the offline network).
from isaacsim.core.api.objects import FixedCuboid
ENV = cfg["simulator"].get("isaac_world")
if ENV:
    import omni.usd
    _t = time.time()
    omni.usd.get_context().get_stage().DefinePrim("/World/env", "Xform").GetReferences().AddReference(f"/isaac_worlds/{ENV}")
    print(f"vehicle_sim: environment /isaac_worlds/{ENV} referenced in {time.time() - _t:.1f} s", flush=True)
else:
    FixedCuboid(prim_path="/World/ground", name="ground", position=[0.0, 0.0, -0.1], scale=[400.0, 400.0, 0.2])

cam_agents = [a for a in cfg["agents"] if a.get("camera")]
import numpy as np
if cam_agents or GUI:
    import omni.usd
    from pxr import UsdLux
    stage = omni.usd.get_context().get_stage()
    UsdLux.DistantLight.Define(stage, "/World/sun").CreateIntensityAttr(3000.0)
    UsdLux.DomeLight.Define(stage, "/World/sky").CreateIntensityAttr(500.0)
if GUI:
    # Viewport camera: south-west of the centre of the spawn points, looking at a point 6 m above it (the mesh-dropout flights are at 8 m and higher).
    # With rovers only: closer and looking at the ground, 3 m north-east of the centre (the rover-drive squares go north and east). Drag in the window to adjust.
    from isaacsim.core.utils.viewports import set_camera_view
    # Spread-out fleets (more than about 25 m between spawn points): the camera backs off in proportion, so every spawn point is in view.
    _cx = sum(float(a["spawn_pose"][0]) for a in cfg["agents"]) / len(cfg["agents"])
    _cy = sum(float(a["spawn_pose"][1]) for a in cfg["agents"]) / len(cfg["agents"])
    _cz = sum(float(a["spawn_pose"][2]) for a in cfg["agents"]) / len(cfg["agents"])
    _k = max(1.0, max(abs(float(a["spawn_pose"][i]) - c) for a in cfg["agents"] for i, c in ((0, _cx), (1, _cy))) / 12.0)
    if all(vehicles.kind(a) == "rover" for a in cfg["agents"]):
        set_camera_view(eye=[_cx - 9.0 * _k, _cy - 9.0 * _k, _cz + 9.0 * _k], target=[_cx + 3.0, _cy + 3.0, _cz])
    else:
        set_camera_view(eye=[_cx - 22.0 * _k, _cy - 22.0 * _k, _cz + 18.0 * _k], target=[_cx, _cy, _cz + 6.0])
if cam_agents:
    from isaacsim.sensors.camera import Camera
    for i, (px, py, col) in enumerate([(6.0, 0.0, (1.0, 0.1, 0.1)), (0.0, 6.0, (0.1, 0.1, 1.0)), (-6.0, 0.0, (0.1, 1.0, 0.1)), (0.0, -6.0, (1.0, 1.0, 0.1))]):
        FixedCuboid(prim_path=f"/World/post{i}", name=f"post{i}", position=[px, py, 1.5], scale=[0.6, 0.6, 3.0], color=np.array(col))

pose = cfg["network"]["pose"]
sender = pose_feed.PoseSender((pose["listen_addr"], int(pose["port"])), pose["rate_hz"], {a["name"]: a.get("antenna_offset", [0.0, 0.0, 0.0]) for a in cfg["agents"]})      # default as documented in docs/CONFIGURATION.md
drones = {}                                                   # agent name -> Pegasus vehicle

ASSETS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")
for a in cfg["agents"]:
    v = vehicles.for_simulator(a, "isaac")
    kind = vehicles.kind(a)
    x, y, z, yaw = (float(c) for c in a["spawn_pose"])
    link = {
        "vehicle_id": int(a["px4_instance"]),                 # added to connection_baseport: the same 4560 + instance PX4 uses
        "connection_type": "tcpin",
        "connection_ip": "0.0.0.0",                           # Pegasus' default is localhost, which another container cannot reach
        "connection_baseport": 4560,
        "px4_autolaunch": False,                              # PX4 runs in the agent container
        "px4_dir": "/tmp",
        "px4_vehicle_model": v["sim_model"],
    }
    quat = Rotation.from_euler("XYZ", [0.0, 0.0, yaw], degrees=True).as_quat()
    if kind == "multirotor":
        mc = MultirotorConfig()
        mc.backends = [PX4MavlinkBackend(PX4MavlinkBackendConfig(link))]
        drones[a["name"]] = Multirotor(f"/World/{a['name']}", ROBOTS[v["asset"]], int(a["px4_instance"]), [x, y, z], quat, config=mc)
    elif kind == "rover":
        rc = RoverConfig()
        rc.backends = [PX4MavlinkBackend(RoverConfig.px4_backend_config(**link))]
        drones[a["name"]] = Rover(f"/World/{a['name']}", os.path.join(ASSETS, v["usd"]), int(a["px4_instance"]), [x, y, z], quat, config=rc)
    else:
        sys.exit(f"vehicle_sim: agent {a['name']} is a {kind}; Isaac Sim has multirotors (Pegasus) and rovers (rover.py) only")

follow = None
if GUI:
    import follow_cam
    follow = follow_cam.FollowCam(cfg["agents"], {a["name"]: vehicles.kind(a) for a in cfg["agents"]}, f"{LOGS}/camera", os.environ.get("COSIM_ISAAC_CAMERA"))

cams = {}                                                     # agent name -> dict(camera, streamer, period, next, seq)
for a in cam_agents:
    c = a["camera"]
    cam = Camera(prim_path=f"/World/{a['name']}/{'base_link' if vehicles.kind(a) == 'rover' else 'body'}/cosim_camera", resolution=(int(c["width"]), int(c["height"])))
    cam.set_local_pose(np.array([0.2, 0.0, 0.0]), np.array([1.0, 0.0, 0.0, 0.0]), camera_axes="world")      # 0.2 m ahead of the body origin, looking along the body's x axis
    st = camera_stream.FrameStreamer((a["mgmt_ip"], camera_sink.PORT_BASE + int(a["px4_instance"])))
    cams[a["name"]] = {"camera": cam, "streamer": st, "period": 1.0 / float(c["rate_hz"]), "next": 0.0, "seq": 0, "w": int(c["width"]), "h": int(c["height"])}

world.reset()
for c in cams.values():
    c["camera"].initialize()
    c["streamer"].start()
timeline.play()
print(f"vehicle_sim: {len(cfg['agents'])} vehicle(s) spawned, waiting for PX4", flush=True)
steps = 0
sender.start()
for _ in range(10 if (cams or GUI) else 0):
    world.step(render=True)                                   # first renders compile shaders: do it before the vehicle is flying
next_gui = 0.0
while simulation_app.is_running():
    t = world.current_time
    due = [n for n, c in cams.items() if t >= c["next"]]
    gui_due = GUI and time.time() >= next_gui                 # the window is redrawn on a wall-clock schedule, so a slow simulation still shows a smooth picture
    if gui_due:
        next_gui = time.time() + 1.0 / GUI_FPS
        follow.update({n: d.state for n, d in drones.items()}, time.time())
    world.step(render=bool(due) or gui_due)
    steps += 1
    for name, drone in drones.items():
        sender.update(name, drone.state.position, world.current_time)
    for n in due:
        c = cams[n]
        c["next"] = max(c["next"] + c["period"], t + 0.5 * c["period"])        # never try to catch up after a slow frame
        rgba = c["camera"].get_rgba()
        if rgba is None or getattr(rgba, "size", 0) == 0 or rgba.shape[0] != c["h"] or rgba.shape[1] != c["w"]:
            continue                                          # no image yet (the first renders after initialize())
        rgb = rgba[:, :, :3]
        if rgb.dtype != np.uint8:
            rgb = np.clip(rgb * (255.0 if rgb.max() <= 1.0 else 1.0), 0, 255).astype(np.uint8)
        c["streamer"].push(c["seq"], world.current_time, c["w"], c["h"], np.ascontiguousarray(rgb).tobytes())
        c["seq"] += 1
    if steps == 20:
        open(f"{LOGS}/.isaac_ready", "w").close()
