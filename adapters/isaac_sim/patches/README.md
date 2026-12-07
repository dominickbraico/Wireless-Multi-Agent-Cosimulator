# Pegasus Simulator patches

Patches that `docker/sim-isaac.Dockerfile` applies on top of the pinned Pegasus Simulator (v5.1.0, commit
`644da37e9d5268e5f9a34e78bdcfd57a8bab82b4`). Each entry states how to remove the patch.

## pegasus-isaac-6.2.patch

| Item | Description |
|---|---|
| Applies to | Pegasus v5.1.0, `logic/vehicles/vehicle.py` and `logic/vehicles/multirotor.py` |
| Symptom | On Isaac Sim 6.2.0, importing Pegasus fails with `ModuleNotFoundError: No module named 'omni.isaac.dynamic_control'`. |
| Cause | Isaac Sim 6.x removed the `omni.isaac.dynamic_control` extension. Pegasus uses it to apply rotor forces and to read the vehicle state. Pegasus has no release for Isaac Sim 6.x (checked 2026-12-06: the newest tag is v5.1.0 and `main` still reports 5.1.0). |
| Change | One PhysX tensor-API articulation view per vehicle (`omni.physics.tensors`) replaces the dynamic control interface. See below. |
| Verified by | The Isaac Sim stages in [docs/EXPERIMENTS.md](../../../docs/EXPERIMENTS.md), run on Isaac Sim 6.2.0. |
| Remove when | Pegasus releases a version for Isaac Sim 6.x. Pin that commit in the Dockerfile, delete the patch and its stage, and re-run the Isaac Sim stages. |

What the patch changes:

| Dynamic control call | Replacement |
|---|---|
| `apply_body_force(rb, f, pos, False)` | Forces and torques are accumulated per link during a physics step. A force at `pos` adds the moment `pos x f`. `apply_pending_forces()` applies them all at the link origins, in the link frames, in one `apply_forces_and_torques_at_position` call. `Multirotor.update()` calls it once per step. |
| `apply_body_torque(rb, t, False)` | The same accumulation, as a torque in the link frame |
| `get_rigid_body_pose`, `get_rigid_body_*_velocity` | `get_link_transforms()` and `get_link_velocities()` of the state link: `body` unless the vehicle sets `state_link` (the rover in `adapters/isaac_sim/rover.py` uses `/base_link`). The attitude now comes from PhysX, not the USD prim, which PhysX does not necessarily write back to on every step. |
| `set_dof_velocity` (propeller animation) | One `set_dof_velocities` call per step with the rotor joints set |
| `get_relative_body_poses` | Rotor positions in the body frame computed from the link transforms |

The new attributes and methods carry a `_pg_` prefix or `physx` in their name. Pegasus' `Vehicle` derives from Isaac
Sim's `Robot`, which already uses `_articulation_view`; reusing that name breaks `World.reset()`.

## Isaac Sim fix outside the patch

`adapters/isaac_sim/isaac6_compat.py` fixes a defect in Isaac Sim 6.2.0 itself, not in Pegasus.
`SimulationContext._on_post_physics_ready` subscribes the physics callbacks again after `World.reset()`, but its lambda
binds late, so every subscription calls the callback registered last. With Pegasus no vehicle state was read and no
force was applied. The scene script replaces the method before it creates the World. Remove the fix when an Isaac Sim
release binds the callback per subscription.

## Limitations

- Only the code paths the cosimulator uses were exercised: the PX4 MAVLink backend, the Iris and the rover in
  `adapters/isaac_sim/rover.py`. The ArduPilot backend,
  the ROS 2 backend, people and Pegasus' graphical sensors were not run on Isaac Sim 6.2.0.
- The patch is not reported upstream.
