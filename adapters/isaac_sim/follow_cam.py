"""Viewport camera that follows the vehicles in Isaac Sim's GUI (vehicle_sim.py, COSIM_ISAAC_GUI=1), for watching and screen recording.

Mode, from COSIM_ISAAC_CAMERA at start and from the file /logs/camera at any time (the run's log directory on the host; write one word to it,
e.g. `echo agent3 > logs/container_demo_<time>/camera`):
    <agent name>  chase that vehicle from behind and above, turning with its direction of travel (horizontal velocity; spawn yaw at rest)
    all           keep every vehicle in view, looking across the line they are spread along
    top           look straight down on every vehicle
    free          do not move the camera (drag in the window as usual); the default
The camera eases towards its goal (time constant SMOOTH_S of wall time), so the picture does not jump with each physics step.
Only the viewport camera moves; nothing in the simulation depends on it.
"""
import math
import os

import numpy as np
from isaacsim.core.utils.viewports import set_camera_view

SMOOTH_S = 0.4
CHASE = {"rover": (7.0, 3.5), "multirotor": (9.0, 3.0)}       # metres behind, metres above the vehicle


class FollowCam:
    def __init__(self, agents, kinds, path="/logs/camera", mode=None):
        self.kinds = kinds                                       # agent name -> vehicle kind
        self.path = path
        self.mode = (mode or "free").strip()
        self.mtime = None
        self.heading = {a["name"]: math.radians(float(a["spawn_pose"][3])) for a in agents}
        self.side = None                                         # unit vector the "all" view looks from, kept between frames
        self.eye = self.target = None
        self.t = None
        self.warned = set()

    def _read_mode(self):
        try:
            m = os.path.getmtime(self.path)
        except OSError:
            return
        if m != self.mtime:
            self.mtime = m
            word = open(self.path).read().strip()
            if word:
                self.mode = word
                self.eye = self.target = None                    # jump to the new view, then ease from there
                print(f"vehicle_sim: camera mode {word}", flush=True)

    def update(self, states, now):
        """states: agent name -> Pegasus State; now: wall time (s). Call when the window is redrawn."""
        self._read_mode()
        for n, st in states.items():                             # direction of travel, kept while the vehicle is still
            v = st.linear_velocity
            if math.hypot(v[0], v[1]) > 0.3:
                self.heading[n] = math.atan2(v[1], v[0])
        goal = self._goal(states)
        if goal is None:
            return
        eye, target = (np.asarray(g, dtype=float) for g in goal)
        if self.eye is None or self.t is None:
            self.eye, self.target = eye, target
        else:
            a = 1.0 - math.exp(-max(now - self.t, 0.0) / SMOOTH_S)
            self.eye = self.eye + a * (eye - self.eye)
            self.target = self.target + a * (target - self.target)
        self.t = now
        set_camera_view(eye=self.eye.tolist(), target=self.target.tolist())

    def _goal(self, states):
        m = self.mode
        if m == "free":
            return None
        if m in states:
            p = np.asarray(states[m].position, dtype=float)
            back, up = CHASE.get(self.kinds.get(m), (8.0, 3.0))
            d = np.array([math.cos(self.heading[m]), math.sin(self.heading[m]), 0.0])
            return p - back * d + [0.0, 0.0, up], p + 2.0 * d
        if m in ("all", "top"):
            P = np.array([s.position for s in states.values()], dtype=float)
            c = P.mean(axis=0)
            r = max(8.0, float(np.max(np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]))))
            if m == "top":
                return c + [0.0, -0.01, 2.2 * r + 15.0], c
            xy = P[:, :2] - c[:2]
            axis = np.linalg.eigh(xy.T @ xy)[1][:, -1] if len(P) > 1 else np.array([1.0, 0.0])
            side = np.array([-axis[1], axis[0]])
            if self.side is not None and side @ self.side < 0:
                side = -side                                     # keep looking from the same side
            self.side = side
            return c + [side[0] * (1.4 * r + 10.0), side[1] * (1.4 * r + 10.0), 0.8 * r + 8.0], c
        if m not in self.warned:
            self.warned.add(m)
            print(f"vehicle_sim: camera mode {m!r} unknown (an agent name, all, top or free); camera left where it is", flush=True)
        return None
