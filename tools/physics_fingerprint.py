"""Offline MuJoCo model and reset diagnostics for the 75 representative MILLI stations.

    bash milli python -m tools.physics_fingerprint capture first.json
    bash milli python -m tools.physics_fingerprint verify first.json --save second.json
    bash milli python -m tools.physics_fingerprint compare first.json second.json

The auxiliary files are independent of the episode formats. No rendering, forward call
or physics step is requested after the ordinary seeded reset.
"""

import argparse
import json
import re
from contextlib import redirect_stdout
from hashlib import sha256
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from milli_sim import environment
from tools.realism import catalog
from tools.realism_physics import visual
from tools.realism_state import physics, reset_identity

FORMAT = "milli.physics-fingerprint/1"
# The project pins MuJoCo 3.16.0. Prefer explicit source parameters over
# scratch spaces, cached solver factorizations, paths and display material IDs.
MODEL = {
    "kinematics": """
        body_parentid body_mocapid body_pos body_quat body_weldid tree_sleep_policy
        jnt_type jnt_bodyid jnt_pos jnt_axis jnt_qposadr jnt_dofadr qpos0
        dof_bodyid dof_jntid dof_parentid site_bodyid site_pos site_quat
    """,
    "inertia": """
        body_mass body_ipos body_iquat body_inertia body_gravcomp dof_armature
    """,
    "joints": """
        jnt_limited jnt_range jnt_margin jnt_solref jnt_solimp jnt_stiffness jnt_stiffnesspoly
        jnt_actfrclimited jnt_actfrcrange jnt_actgravcomp qpos_spring dof_solref dof_solimp
        dof_frictionloss dof_damping dof_dampingpoly
    """,
    "actuators": """
        actuator_trntype actuator_trnid actuator_dyntype actuator_gaintype actuator_biastype
        actuator_dynprm actuator_gainprm actuator_biasprm actuator_gear actuator_cranklength
        actuator_actadr actuator_actnum actuator_actlimited actuator_actrange actuator_actearly
        actuator_ctrllimited actuator_ctrlrange actuator_ctrladr actuator_ctrlnum actuator_ctrlspec
        actuator_outadr actuator_outnum actuator_forcelimited actuator_forcerange actuator_group
        actuator_lengthrange actuator_armature actuator_damping actuator_dampingpoly
        actuator_history actuator_delay
    """,
    "constraints": """
        eq_type eq_objtype eq_obj1id eq_obj2id eq_active0 eq_solref eq_solimp eq_data
        exclude_signature pair_dim pair_solref pair_solreffriction pair_solimp pair_margin
        pair_gap pair_friction pair_adhesion
    """,
    "tendons": """
        tendon_adr tendon_num tendon_limited tendon_range tendon_margin tendon_lengthspring
        tendon_stiffness tendon_stiffnesspoly tendon_damping tendon_dampingpoly tendon_armature
        tendon_frictionloss tendon_solref_lim tendon_solimp_lim tendon_solref_fri tendon_solimp_fri
        tendon_actfrclimited tendon_actfrcrange wrap_type wrap_prm
    """,
    "flex": """
        flex_contype flex_conaffinity flex_condim flex_priority flex_solmix flex_solref
        flex_solimp flex_friction flex_margin flex_gap flex_selfcollide flex_activelayers
        flex_passive flex_dim flex_interp flex_cellnum flex_nodeadr flex_nodenum flex_vertadr
        flex_vertnum flex_edgeadr flex_edgenum flex_elemadr flex_elemnum flex_elemdataadr
        flex_stiffnessadr flex_elemedgeadr flex_bendingadr flex_shellnum flex_shelldataadr
        flex_nodebodyid flex_vertbodyid flex_edge flex_edgeflap flex_elem flex_elemedge
        flex_elemlayer flex_shell flex_vert flex_vert0 flex_node flex_node0 flex_radius
        flex_size flex_stiffness flex_bending flex_damping flex_edgedamping flex_edgestiffness
        flex_edgeequality flex_rigid
    """,
}
SHAPES = "geom_type geom_bodyid geom_size geom_pos geom_quat"
CONTACT = """
    geom_contype geom_conaffinity geom_condim geom_priority geom_solmix geom_solref geom_solimp
    geom_friction geom_margin geom_gap geom_surfacevel geom_adhesion geom_fluid
"""
OPTICS = """
    cam_bodyid cam_targetbodyid cam_mode cam_pos cam_quat cam_fovy cam_ipd cam_resolution
    cam_intrinsic cam_sensorsize cam_projection site_type site_size
    sensor_type sensor_datatype sensor_objtype
    sensor_objid sensor_reftype sensor_refid sensor_intprm sensor_dim sensor_cutoff sensor_noise
    sensor_delay sensor_interval sensor_history
"""
STATE = """
    time qpos qvel act history qacc_warmstart ctrl qfrc_applied xfrc_applied eq_active
    mocap_pos mocap_quat userdata plugin_state
"""
AREAS = ("mechanics", "observations", "integration")


def encoded(value):
    return json.dumps(value, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()


def checksum(value):
    return sha256(encoded([FORMAT, value])).hexdigest()


def array_digest(value):
    """Include type and shape, normalize byte order and signed zero, never mutate MuJoCo."""
    a = np.asarray(value)
    if a.dtype.kind not in "biuf":
        raise TypeError(f"unsupported model data type {a.dtype}")
    if a.dtype.kind == "f":
        if not np.isfinite(a).all():
            raise ValueError("non-finite model or integration field")
        if np.any((a == 0) & np.signbit(a)):
            a = a.copy()
            a[a == 0] = 0.0
    a = a.astype(a.dtype.newbyteorder("<"), copy=False)
    h = sha256(encoded([a.dtype.str, a.shape]))
    h.update(a.tobytes(order="C"))
    return h.hexdigest()


def fields(obj, names, mask=None):
    result = {}
    for name in names.split():
        a = np.asarray(getattr(obj, name))
        if mask is not None:
            a = a[mask]
        if a.size:
            result[name] = array_digest(a)
    return result


def options(opt):
    # Preserve actual values so a comparison can show both solver tolerances.
    result = {}
    for name in sorted(dir(opt)):
        if name.startswith("_"):
            continue
        value = getattr(opt, name)
        if callable(value):
            continue
        a = np.array(value)
        if a.dtype.kind not in "biuf" or not np.isfinite(a).all():
            raise ValueError(f"unsupported solver option {name}")
        if a.dtype.kind == "f":
            a[a == 0] = 0.0
        result[name] = a.tolist()
    return result


def geometry(m, mask):
    """Resolve only the mesh and height field buffers these geoms actually reference."""
    result = fields(m, SHAPES, mask)
    types, ids = m.geom_type[mask], m.geom_dataid[mask].copy()
    if not ids.size:
        return result
    for kind, prefix in ((mj.mjtGeom.mjGEOM_MESH, "mesh"), (mj.mjtGeom.mjGEOM_HFIELD, "hfield")):
        select = types == kind
        if not select.any():
            continue
        # Number by first use. Reordering an asset library or moving a mesh
        # into a different temporary directory does not change a contact.
        rows, first, inverse = np.unique(ids[select], return_index=True, return_inverse=True)
        order = np.argsort(first)
        rows = rows[order]
        ids[select] = np.argsort(order)[inverse]
        if rows.min() < 0:
            raise ValueError(f"missing {prefix} asset")
        if prefix == "hfield":
            sizes = m.hfield_nrow * m.hfield_ncol
            tables = [("hfield_data", m.hfield_adr, sizes)]
            result.update(fields(m, "hfield_nrow hfield_ncol hfield_size", rows))
        else:
            tables = [
                ("mesh_vert", m.mesh_vertadr, m.mesh_vertnum),
                ("mesh_face", m.mesh_faceadr, m.mesh_facenum),
            ]
            # The convex hull can vary independently of the triangle asset.
            starts = m.mesh_graphadr
            valid = np.flatnonzero(starts >= 0)
            sizes = np.zeros_like(starts)
            sizes[valid] = np.diff(np.r_[starts[valid], len(m.mesh_graph)])
            tables.append(("mesh_graph", starts, sizes))
        for key, start, size in tables:
            data = getattr(m, key)
            parts = []
            for j in rows:
                i, n = int(start[j]), int(size[j])
                if n < 0 or (n and (i < 0 or i + n > len(data))):
                    raise ValueError(f"invalid {key} range")
                parts.append(array_digest(data[i : i + n]) if n else None)
            result[key] = checksum(parts)
    result["geom_dataid"] = array_digest(ids)
    return result


def model_fields(m):
    """Physical parameters and separately reported camera/noncontact geometry."""
    if m.nplugin:
        raise ValueError("external MuJoCo plugins require a separate physical declaration")
    groups = {name: fields(m, keys) for name, keys in MODEL.items()}
    groups["option"] = options(m.opt)
    used = (m.geom_contype | m.geom_conaffinity) != 0
    used |= m.geom_fluid[:, 0] != 0
    for pair in (m.pair_geom1, m.pair_geom2):
        used[pair] = True
    wrapped = np.isin(m.wrap_type, [mj.mjtWrap.mjWRAP_SPHERE, mj.mjtWrap.mjWRAP_CYLINDER])
    used[m.wrap_objid[wrapped]] = True
    # Reindex explicit pairs and wraps so adding a decorative geom cannot renumber them.
    index = np.cumsum(used, dtype=np.int32) - 1
    if m.npair:
        for name in ("pair_geom1", "pair_geom2"):
            groups["constraints"][name] = array_digest(index[getattr(m, name)])
    if m.nwrap:
        linked = m.wrap_objid.copy()
        linked[wrapped] = index[linked[wrapped]]
        groups["tendons"]["wrap_objid"] = array_digest(linked)
    groups["geometry"] = geometry(m, used)
    groups["contact"] = fields(m, CONTACT, used)
    # The collision monitor selects finger meshes by group. Scientific rail
    # measurements use the same field and bounding radii for beam occlusion.
    observations = {
        "sensors": fields(m, OPTICS),
        "selection": fields(m, "geom_group geom_rbound"),
        "other_geometry": geometry(m, ~used),
    }
    return groups, observations


def section(groups):
    return {"sha256": checksum(groups), "groups": groups}


def fingerprint(m, d):
    mechanics, observations = model_fields(m)
    return {
        "mechanics": section(mechanics),
        "observations": section(observations),
        "integration": section({"state": fields(d, STATE)}),
        "physical_reset_sha256": reset_identity(m, d),
    }


def capture(row):
    domain = row["domain"]
    science = domain == "scientific"
    seed = 0 if science else row["registered_seed"] if domain == "industrial" else 4
    hz = 50 if science else 20
    with (
        TemporaryDirectory() as temp,
        visual("reference"),
        redirect_stdout(StringIO()),
        environment(
            row["key"],
            observation="proprio",
            command="joint",
            horizon=3,
            hz=hz,
            **({"cycles": 0, "out": temp} if science else {}),
        ) as (case, env),
    ):
        env.reset(seed=seed)
        return {
            "case": {"key": row["key"], "domain": domain, "seed": seed, "arm": case.arm, "hz": hz},
            **fingerprint(*physics(env)),
        }


def snapshot(selection=None):
    requested = set(selection or ())
    rows = catalog()
    if missing := requested - {row["id"] for row in rows}:
        raise ValueError(f"unknown stations {sorted(missing)}")
    cells = {}
    for row in rows:
        cell = row["id"]
        if requested and cell not in requested:
            continue
        try:
            cells[cell] = capture(row)
        except Exception as error:
            raise RuntimeError(f"{cell}: {error}") from error
    return {"format": FORMAT, "mujoco": mj.__version__, "cells": cells}


def validate(report):
    """Catch incomplete or stale captures before comparing two sets of field digests."""
    if (
        not isinstance(report, dict)
        or report.get("format") != FORMAT
        or not isinstance(report.get("mujoco"), str)
        or not report["mujoco"]
        or not isinstance(report.get("cells"), dict)
        or not report["cells"]
    ):
        raise ValueError(f"expected a nonempty {FORMAT} capture")
    required = {
        "mechanics": set(MODEL) | {"option", "geometry", "contact"},
        "observations": {"sensors", "selection", "other_geometry"},
        "integration": {"state"},
    }
    for cell, record in report["cells"].items():
        try:
            case = record["case"]
            if (
                set(case) != {"key", "domain", "seed", "arm", "hz"}
                or not all(isinstance(case[k], str) and case[k] for k in ("domain", "key", "arm"))
                or type(case["seed"]) is not int
                or type(case["hz"]) is not int
                or case["hz"] < 1
            ):
                raise ValueError("invalid station description")
            if not re.fullmatch("[0-9a-f]{64}", record["physical_reset_sha256"]):
                raise ValueError("invalid reset digest")
            for area in AREAS:
                groups = record[area]["groups"]
                if set(groups) != required[area] or checksum(groups) != record[area]["sha256"]:
                    raise ValueError(f"invalid {area} fields or digest")
                for name, values in groups.items():
                    if not isinstance(values, dict):
                        raise TypeError(f"invalid {area}.{name}")
                    if name == "option":
                        if not {"timestep", "tolerance", "ccd_tolerance"} <= values.keys():
                            raise ValueError("missing solver settings")
                        for key, value in values.items():
                            if np.asarray(value).dtype.kind not in "biuf":
                                raise ValueError(f"invalid solver setting {key}")
                    elif not all(re.fullmatch("[0-9a-f]{64}", v) for v in values.values()):
                        raise ValueError(f"invalid field digest in {area}.{name}")
            if (
                "body_mass" not in record["mechanics"]["groups"]["inertia"]
                or "time" not in record["integration"]["groups"]["state"]
            ):
                raise ValueError("missing body masses or integration state")
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f"{cell}: {error}") from error
    return report


def compare(first, second):
    left, right = (validate(r)["cells"] for r in (first, second))
    changes = []

    def diff(cell, path, a, b):
        if isinstance(a, dict) and isinstance(b, dict):
            for key in sorted(a.keys() | b.keys()):
                diff(cell, f"{path}.{key}" if path else key, a.get(key), b.get(key))
        elif encoded(a) != encoded(b):
            changes.append({"cell": cell, "path": path, "before": a, "after": b})

    diff(None, "mujoco", first["mujoco"], second["mujoco"])
    for cell in sorted(left.keys() | right.keys()):
        if cell not in left or cell not in right:
            diff(cell, "present", cell in left, cell in right)
            continue
        a, b = left[cell], right[cell]
        diff(cell, "case", a["case"], b["case"])
        for area in AREAS:
            if a[area]["sha256"] != b[area]["sha256"]:
                diff(cell, area, a[area]["groups"], b[area]["groups"])
        diff(cell, "physical_reset_sha256", a["physical_reset_sha256"], b["physical_reset_sha256"])
    return {
        "match": not changes,
        "first_count": len(left),
        "second_count": len(right),
        "changed_cells": sorted({d["cell"] for d in changes if d["cell"] is not None}),
        "changes": changes,
    }


def read(path):
    with path.open(encoding="utf-8") as f:
        return validate(json.load(f))


def write(path, result):
    data = json.dumps(result, allow_nan=False, sort_keys=True, indent=2)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as f:
        f.write(data + "\n")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    commands = parser.add_subparsers(dest="command", required=True)
    create = commands.add_parser(
        "capture", help="reset the catalog representatives and record the compiled fields"
    )
    create.add_argument("out", type=Path)
    create.add_argument("--cells", nargs="+", help="restrict to exact catalog station IDs")
    check = commands.add_parser("verify", help="rebuild the same selection and compare")
    check.add_argument("--save", type=Path, help="save the fresh capture")
    offline = commands.add_parser(
        "compare", help="compare two saved captures without resetting any environment"
    )
    for sub in (check, offline):
        sub.add_argument("first", type=Path)
        sub.add_argument("--out", type=Path, help="write a machine-readable difference report")
    offline.add_argument("second", type=Path)
    args = parser.parse_args(argv)
    try:
        if args.command == "capture":
            report = validate(snapshot(args.cells))
            write(args.out, report)
            print(f"{len(report['cells'])} stations captured in {args.out}")
            return 0
        first = read(args.first)
        if args.command == "verify":
            second = validate(snapshot(first["cells"]))
            if args.save:
                write(args.save, second)
        else:
            second = read(args.second)
        delta = compare(first, second)
        if args.out:
            write(args.out, delta)
        print(
            f"{delta['first_count']} vs {delta['second_count']} stations, {len(delta['changes'])} differences"
        )
        for entry in delta["changes"]:
            print(entry["cell"] or "runtime", entry["path"], entry["before"], "->", entry["after"])
        return int(not delta["match"])
    except (OSError, ValueError, RuntimeError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
