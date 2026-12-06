"""Differential-drive rover for Isaac Sim on top of Pegasus Simulator's Vehicle (Pegasus itself has multirotors only).

The rover is a PhysX articulation (a chassis and driven wheel joints, from its USD asset). PhysX does the vehicle dynamics: wheel-ground
contact and friction, skid steering, the chassis' mass and inertia. This class only turns PX4's motor commands into wheel joint velocity
targets, the way Gazebo's JointController does for PX4's `r1_rover` model:

    PX4 (airframe 10090_none_r1_rover, px4/airframes/)  -- HIL_ACTUATOR_CONTROLS, controls[i] in [-1, 1] -->  Pegasus PX4MavlinkBackend
        input_reference()[i] = controls[i] * max_wheel_speed  (rad/s)  -->  Rover.update(): every joint driven by motor i gets that target

Motor i is PX4 output channel i + 1: output 1 is the right motor (function 101), output 2 the left (102), as in PX4's 4009_gz_r1_rover.
A positive command drives the rover forward on both sides; `wheel_joints` holds a sign per joint for assets whose axes differ.

The wheel joints get velocity drives at start: stiffness 0 and damping `drive_damping` (the torque per rad/s of speed error), overriding
whatever drive the asset has. Gazebo's JointController for the R1 uses p_gain 10 with no torque limit; the same values are the defaults.
Sensors (IMU, GPS, magnetometer, barometer) and the MAVLink link to PX4 are Pegasus' own, unchanged.
"""
import numpy as np

from pegasus.simulator.logic.vehicles.vehicle import Vehicle
from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig
from pegasus.simulator.logic.sensors import Barometer, IMU, Magnetometer, GPS


def use_convex_cylinders():
    """Collide USD cylinders (the wheels) as convex meshes, not PhysX's exact cylinder. Global; must run before physics starts.

    Measured on Isaac Sim 6.2.0 with the R1 at full command on the flat ground box: with the exact cylinder (the default) the chassis
    bounced between 0.055 m and 0.117 m with +-9 degrees of pitch, reached 1.6 to 1.8 m/s, and slid 0.16 m and turned 7 degrees while
    settling at spawn. With the convex approximation it stayed at 0.048 m with under 0.2 degrees of pitch, reached 1.93 to 2.00 m/s of
    the 2.06 m/s the wheel speed gives, and settled without moving. The Pegasus Iris collides with meshes, so it is not affected.
    """
    import carb
    carb.settings.get_settings().set("/physics/collisionApproximateCylinders", True)


class RoverConfig:
    """Configuration of a differential-drive Rover. Defaults are the Aion R1 (adapters/isaac_sim/assets/r1_rover/r1_rover_isaac.usd)."""

    def __init__(self):
        # Joint name -> (motor index, sign). Motor 0 = PX4 output 1 (right), motor 1 = PX4 output 2 (left).
        self.wheel_joints = {"motor_2": (0, 1.0), "motor_3": (0, 1.0), "motor_0": (1, 1.0), "motor_1": (1, 1.0)}
        self.state_link = "/base_link"                 # the chassis link: its pose and velocity are the vehicle state PX4 receives
        # Wheel speed at a command of 1.0 (rad/s). PX4's gz bridge sends output - 100 with SIM_GZ_WH_MIN/MAX 70/130: +-30 rad/s, which with the
        # 0.0686 m wheel radius is 2.06 m/s, close to the airframe's RO_MAX_THR_SPEED of 2.1 m/s.
        self.max_wheel_speed = 30.0
        self.drive_damping = 10.0                      # N m s/rad, Gazebo JointController p_gain of the R1 model
        self.drive_max_torque = None                   # N m; None keeps the asset's limit (the R1 asset: unlimited)
        self.sensors = [Barometer(), IMU(), Magnetometer(), GPS()]
        self.graphical_sensors = []
        self.graphs = []
        self.backends = []

    @staticmethod
    def px4_backend_config(vehicle_id, **overrides):
        """The Pegasus PX4 MAVLink backend settings for a rover: two motors, each command in [-1, 1] scaled to wheel speed."""
        c = {
            "vehicle_id": int(vehicle_id),
            "num_rotors": 2,
            "input_offset": [0.0, 0.0],
            "input_scaling": [1.0, 1.0],               # the backend hands on the raw [-1, 1] command; Rover scales it by max_wheel_speed
            "zero_position_armed": [0.0, 0.0],
            # No lockstep. With it, Pegasus blocks every physics step until PX4 sends HIL_ACTUATOR_CONTROLS, without a timeout. PX4's
            # differential-rover controller publishes motor commands only while its throttle and steering setpoints are finite
            # (DifferentialActControl), so it can skip a step; then Pegasus waits for PX4 and PX4 waits for sensor data. Observed on
            # 2026-12-06: the simulation stopped for good 3 s after two rovers armed. Without lockstep Pegasus sends sensor data every step
            # and uses the latest command; PX4 still takes its time from the sensor timestamps.
            "enable_lockstep": False,
        }
        c.update(overrides)
        return PX4MavlinkBackendConfig(c)


class Rover(Vehicle):
    """A wheeled ground vehicle driven by PX4 through wheel joint velocity targets."""

    def __init__(self, stage_prefix: str, usd_file: str, vehicle_id: int = 0, init_pos=[0.0, 0.0, 0.1],
                 init_orientation=[0.0, 0.0, 0.0, 1.0], config: RoverConfig = None):
        config = config or RoverConfig()
        self._cfg = config
        use_convex_cylinders()
        self.state_link = config.state_link            # read by Pegasus' Vehicle.update_state (pegasus-isaac-6.2.patch)
        self._drive_view = None                        # the PhysX view whose wheel drives were configured
        self._wheel_dofs = []                          # (dof index, motor index, sign)
        super().__init__(stage_prefix, usd_file, init_pos, init_orientation, config.sensors, config.graphical_sensors, config.graphs, config.backends)

    def _configure_drives(self, view):
        """Velocity drives on the wheel joints of a newly created view (PhysX drops the settings with the view when the simulation stops)."""
        self._wheel_dofs = [(self._pg_dof_index(j), m, s) for j, (m, s) in self._cfg.wheel_joints.items()]
        idx = np.array([0], dtype=np.int32)
        stiff = np.array(view.get_dof_stiffnesses(), dtype=np.float32).reshape(1, -1).copy()
        damp = np.array(view.get_dof_dampings(), dtype=np.float32).reshape(1, -1).copy()
        for d, _, _ in self._wheel_dofs:
            stiff[0, d] = 0.0
            damp[0, d] = self._cfg.drive_damping
        view.set_dof_stiffnesses(stiff, idx)
        view.set_dof_dampings(damp, idx)
        if self._cfg.drive_max_torque is not None:
            mf = np.array(view.get_dof_max_forces(), dtype=np.float32).reshape(1, -1).copy()
            for d, _, _ in self._wheel_dofs:
                mf[0, d] = self._cfg.drive_max_torque
            view.set_dof_max_forces(mf, idx)
        self._drive_view = view

    def wheel_commands(self):
        """The current motor commands in [-1, 1] from the first backend (zero without one)."""
        if self._backends:
            return [float(c) for c in self._backends[0].input_reference()]
        return [0.0, 0.0]

    def update(self, dt: float):
        """Physics-step callback: wheel velocity targets from PX4's motor commands, then the backends' own update."""
        view = self.get_physx_view()
        if view is not self._drive_view:
            self._configure_drives(view)
        cmd = self.wheel_commands()
        targets = np.zeros((1, view.max_dofs), dtype=np.float32)
        for d, m, s in self._wheel_dofs:
            targets[0, d] = s * float(np.clip(cmd[m], -1.0, 1.0)) * self._cfg.max_wheel_speed
        view.set_dof_velocity_targets(targets, np.array([0], dtype=np.int32))
        for backend in self._backends:
            backend.update(dt)
