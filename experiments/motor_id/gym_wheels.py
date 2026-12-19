"""Wheel-side Isaac Gym properties. Caller supplies fitted damping and torque cap."""
import json
from pathlib import Path
import math

DATA = json.loads(Path(__file__).with_name("mg513.json").read_text(encoding="utf-8"))


def configure_velocity(gym, gymapi, env, actor, wheel_ids, *, damping, effort_nm,
                       velocity_rad_s=None):
    """Actor-local left/right DOF indices. Do not pass global tensor indices."""
    props = gym.get_actor_dof_properties(env, actor)
    ids = tuple(wheel_ids)
    if len(ids) != 2 or len(set(ids)) != 2 or any(i < 0 or i >= len(props) for i in ids):
        raise ValueError("expected two distinct wheel DOFs")
    if velocity_rad_s is None:
        velocity_rad_s = DATA["wheel"]["no_load_rpm"] * math.pi / 30
    if any(len(x) != 2 for x in (damping, effort_nm)):
        raise ValueError("supply left and right gains and caps")
    if not all(math.isfinite(x) and x > 0 for x in (*damping, *effort_nm, velocity_rad_s)):
        raise ValueError("positive finite wheel limits and gains required")
    for i, gain, cap in zip(ids, damping, effort_nm):
        props["driveMode"][i] = gymapi.DOF_MODE_VEL
        props["stiffness"][i] = 0.0
        props["damping"][i] = gain
        props["effort"][i] = cap
        props["velocity"][i] = velocity_rad_s
    return gym.set_actor_dof_properties(env, actor, props)
