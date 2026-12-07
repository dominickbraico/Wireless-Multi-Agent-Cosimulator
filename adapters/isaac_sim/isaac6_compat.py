"""Fixes for Isaac Sim 6.2.0 that the scene script applies before it creates the World. Import after SimulationApp starts.

Physics callbacks after a reset: isaacsim.core.api's SimulationContext._on_post_physics_ready (6.2.0, extsDeprecated) subscribes every
physics callback again once physics is ready, but builds each subscription as `lambda step_dt, context: callback_function(step_dt)` inside
its loop. The closure binds late, so after `world.reset()` every subscription calls the callback registered last. Observed on 6.2.0 with
two Pegasus vehicles: all eight callbacks ran `/World/B/mav_state`, no vehicle state was read and no rotor force was applied, so a
vehicle with full thrust fell. The replacement below is the same loop with the function bound per subscription.
"""
from isaacsim.core.api.simulation_context.simulation_context import SimulationContext


def _on_post_physics_ready(self, event):
    for callback_name, callback_function in self._physics_functions.items():
        self._physics_callback_functions[callback_name] = (
            self._physics_context._physics_sim_interface.subscribe_physics_on_step_events(
                pre_step=True, order=0, on_update=lambda step_dt, context, fn=callback_function: fn(step_dt)
            )
        )


def apply():
    """Patch the class; World and SimulationContext objects created afterwards use the fixed method."""
    SimulationContext._on_post_physics_ready = _on_post_physics_ready
