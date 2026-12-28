"""Evaluator-only reset identity shared by the physics and camera surveys."""
import hashlib
import re

import numpy as np


def physics(env):
    import mujoco as mj
    for item in (env, getattr(env, "a", None), getattr(env, "s", None), getattr(env, "_trial", None)):
        if isinstance(getattr(item, "d", None), mj.MjData) and isinstance(getattr(item, "m", None), mj.MjModel):
            return item.m, item.d
    raise ValueError(f"Missing mechanical state for {type(env)}")


def reset_identity(model, data):
    """Bind captures to the actual workpiece, robot and camera poses at reset.

    Observation dictionaries are different between proprio and RGB sessions.
    Hash the common MuJoCo data directly, without stepping or calling forward.
    """
    digest = hashlib.sha256(b"milli/physical-reset/1")
    for value in (
        model.opt.timestep, model.geom_type, model.geom_size, model.body_mass,
        model.cam_fovy, data.time, data.qpos, data.qvel, data.ctrl,
        data.geom_xpos, data.geom_xmat, data.cam_xpos, data.cam_xmat,
        data.contact.geom, data.contact.dist,
    ):
        array = np.asarray(value)
        if not np.isfinite(array).all():
            raise ValueError("Non-finite mechanical reset")
        digest.update(f"{array.dtype.str}:{array.shape}:".encode("ascii"))
        digest.update(array.tobytes())
    return digest.hexdigest()


def matched_reset(records, *, required=False):
    """Older runs can still be read as a group. Never mix the two formats."""
    key = "physical_reset_sha256"
    if not required and not any(key in record for record in records):
        return None
    digest = records[0].get(key)
    if (not isinstance(digest, str) or not re.fullmatch("[0-9a-f]{64}", digest)
            or any(record.get(key) != digest for record in records[1:])):
        raise ValueError("Missing or mismatched physical reset")
    return digest
