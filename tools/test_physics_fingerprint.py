"""Regression checks for independent physical declarations, including the S08 tolerance gap."""

import os
import unittest
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from tools import physics_fingerprint as fp

RIG = """<mujoco>
 <option tolerance="1e-10"/>
 <asset>
  <hfield name="bench" nrow="2" ncol="2" size=".5 .5 .06 .02"/>
  <mesh name="solid" vertex="0 0 0 .04 0 0 0 .025 0 0 0 .032"/>
 </asset>
 <worldbody>
  <camera name="head" pos="0 0 2"/>
  <geom type="hfield" hfield="bench"/>
  <geom name="display" type="box" pos=".3 0 .2" size=".01 .01 .01" contype="0" conaffinity="0"/>
  <geom name="stop" type="sphere" pos="0 0 .1" size=".02" contype="0" conaffinity="0"/>
  <body name="load" pos="0 0 .25">
   <joint type="hinge" name="wheel" axis="0 0 1" armature=".01"/>
   <geom type="mesh" mesh="solid"/>
   <geom name="pad" type="sphere" pos="0 0 -.05" size=".01" contype="0" conaffinity="0"/>
  </body>
 </worldbody>
 <contact><pair geom1="stop" geom2="pad" friction=".3 .2"/></contact>
 <equality><joint joint1="wheel"/></equality>
 <tendon><fixed name="spring" damping=".1"><joint joint="wheel" coef=".02"/></fixed></tendon>
 <actuator><position joint="wheel" kp=".2"/></actuator>
 <sensor><jointpos joint="wheel"/></sensor>
</mujoco>"""


def model(xml=RIG):
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    return m, d


def record(m, d):
    return {
        "format": fp.FORMAT,
        "mujoco": mj.__version__,
        "cells": {
            "test": {
                "case": {"key": "fixture", "domain": "fixture", "seed": 0, "hz": 50, "arm": "test"},
                **fp.fingerprint(m, d),
            }
        },
    }


def integration_state(m, d):
    spec = mj.mjtState.mjSTATE_INTEGRATION
    a = np.empty(mj.mj_stateSize(m, spec))
    mj.mj_getState(m, d, a, spec)
    return a.tobytes()


class FieldChecks(unittest.TestCase):
    def test_canonical_arrays(self):
        raw = np.array([[-0.0, 3.0], [2.0, 4.0]])
        h = fp.array_digest(raw)
        self.assertTrue(np.signbit(raw[0, 0]))
        self.assertEqual(h, fp.array_digest(np.array(raw + 0.0, dtype=">f8", order="F")))
        self.assertNotEqual(h, fp.array_digest(raw.flatten()))
        self.assertNotEqual(h, fp.array_digest(raw.astype(np.float32)))
        with self.assertRaisesRegex(ValueError, "non-finite"):
            fp.array_digest([np.nan])

    def test_physical_fields_each_independently_located(self):
        probes = {
            "kinematics.jnt_pos": 0.03,
            "inertia.body_inertia": 0.05,
            "inertia.body_mass": 0.08,
            "inertia.dof_armature": 0.07,
            "joints.dof_damping": 0.01,
            "actuators.actuator_gear": 0.9,
            "actuators.actuator_gainprm": 0.4,
            "constraints.eq_data": 0.01,
            "constraints.pair_friction": 0.08,
            "tendons.tendon_damping": 0.2,
            "tendons.wrap_prm": 0.04,
            "geometry.mesh_vert": 0.02,
            "geometry.hfield_data": 0.3,
            "contact.geom_friction": 0.2,
            "contact.geom_solimp": 0.87,
            "contact.geom_margin": 0.003,
        }
        for path, value in probes.items():
            with self.subTest(field=path):
                m, d = model()
                before = record(m, d)
                a = getattr(m, path.split(".")[1])
                # Moving load inertia and mass are in the last body row. The
                # leading control gains and constraint coefficients are active.
                row = -1 if ".body_" in path else 0
                a[row if a.ndim == 1 else (row, 0)] = value
                after = record(m, d)
                delta = fp.compare(before, after)
                self.assertIn("mechanics." + path, [item["path"] for item in delta["changes"]])
                self.assertEqual(delta["changed_cells"], ["test"])

    def test_solver_options_do_not_require_a_change_in_pose(self):
        for key, value in (
            ("ccd_tolerance", 1e-12),
            ("ls_tolerance", 0.001),
            ("iterations", 47),
            ("disableflags", int(mj.mjtDisableBit.mjDSBL_WARMSTART)),
        ):
            with self.subTest(key=key):
                m, d = model()
                before = record(m, d)
                old = getattr(m.opt, key)
                setattr(m.opt, key, value)
                self.assertEqual(
                    fp.compare(before, record(m, d))["changes"],
                    [
                        {
                            "cell": "test",
                            "path": "mechanics.option." + key,
                            "before": old,
                            "after": value,
                        }
                    ],
                )

    def test_warm_start_and_camera_are_separate(self):
        m, d = model()
        before = record(m, d)
        d.qacc_warmstart[0] = 123
        m.cam_fovy[0] += 3
        paths = [entry["path"] for entry in fp.compare(before, record(m, d))["changes"]]
        self.assertCountEqual(
            paths,
            [
                "observations.sensors.cam_fovy",
                "integration.state.qacc_warmstart",
                "physical_reset_sha256",
            ],
        )

    def test_monitor_mesh_group_is_separate_from_physics(self):
        m, d = model()
        first = record(m, d)
        m.geom_group[0] = 2
        diff = fp.compare(first, record(m, d))
        self.assertEqual(
            [r["path"] for r in diff["changes"]], ["observations.selection.geom_group"]
        )

    def test_pairs_use_disabled_geoms_while_display_geometry_is_separate(self):
        m, d = model()
        before = record(m, d)
        moved = record(*model(RIG.replace('pos=".3 0 .2"', 'pos=".31 0 .2"')))
        self.assertEqual(
            [r["path"] for r in fp.compare(before, moved)["changes"]],
            ["observations.other_geometry.geom_pos", "physical_reset_sha256"],
        )
        m.geom("stop").size[0] += 0.01
        self.assertIn(
            "mechanics.geometry.geom_size",
            [r["path"] for r in fp.compare(before, record(m, d))["changes"]],
        )
        # Inserting a visual before the pair changes both raw geom IDs.
        extra = '<geom size=".04" pos=".4 0 .2" contype="0" conaffinity="0"/>'
        m2, d2 = model(RIG.replace("<worldbody>", "<worldbody>" + extra))
        self.assertNotEqual(m.pair_geom1[0], m2.pair_geom1[0])
        self.assertEqual(before["cells"]["test"]["mechanics"], fp.fingerprint(m2, d2)["mechanics"])

    def test_hidden_tendon_wrap_uses_the_obstacle(self):
        xml = """<mujoco>
          <worldbody>
           <site name="origin" pos="-.1 0 0"/>
           <geom type="sphere" name="guide" size=".03" contype="0" conaffinity="0"/>
           <body pos=".1 0 0">
            <joint type="slide" axis="1 0 0"/>
            <geom type="sphere" size=".01"/>
            <site name="end"/>
           </body>
          </worldbody>
          <tendon><spatial stiffness="10">
           <site site="origin"/><geom geom="guide"/><site site="end"/>
          </spatial></tendon>
        </mujoco>"""
        one, two = model(xml), model(xml.replace('size=".03"', 'size=".04"'))
        self.assertLess(one[1].ten_length[0], two[1].ten_length[0])
        changes = fp.compare(record(*one), record(*two))["changes"]
        self.assertIn("mechanics.geometry.geom_size", [r["path"] for r in changes])

    def test_unused_mesh_does_not_renumber_collision_assets(self):
        extra = '<mesh name="unused" vertex="0 0 0 .02 0 0 0 .01 0 0 0 .02"/>'
        before, after = model(), model(RIG.replace("<asset>", "<asset>" + extra))
        self.assertFalse(np.array_equal(before[0].geom_dataid, after[0].geom_dataid))
        self.assertTrue(fp.compare(record(*before), record(*after))["match"])

    def test_mesh_locations_names_material_and_light_do_not_identify_physics(self):
        obj = "v 0 0 0\nv .04 0 0\nv 0 .025 0\nv 0 0 .032\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 1 4 3\n"
        reports = []
        for name, color in [("fixture", ".1 .2 .3"), ("other", ".3 .2 .1")]:
            with TemporaryDirectory() as root:
                path = Path(root) / (name + ".obj")
                path.write_text(obj, encoding="ascii")
                xml = f"""<mujoco>
                   <asset><mesh name="{name}" file="{path}"/></asset>
                   <worldbody>
                     <light diffuse="{color}"/>
                     <geom name="{name}" type="mesh" mesh="{name}" rgba="{color} 1"/>
                   </worldbody></mujoco>"""
                reports.append(record(*model(xml)))
        self.assertTrue(fp.compare(*reports)["match"])


class OfflineChecks(unittest.TestCase):
    def test_comparison_rejects_invalid_capture(self):
        first = record(*model())
        corrupt = deepcopy(first)
        corrupt["cells"]["test"]["mechanics"]["groups"]["option"]["tolerance"] = 1e-15
        for broken in [corrupt, {}, {**first, "cells": {}}, {**first, "format": "episode/1"}]:
            with self.assertRaises(ValueError):
                fp.compare(first, broken)
        with self.assertRaisesRegex(ValueError, "unknown stations"):
            fp.snapshot(["S00"])

    def test_protocol_runtime_and_missing_stations_are_reported(self):
        first = record(*model())
        second = deepcopy(first)
        second["mujoco"] = "future"
        second["cells"]["extra"] = first["cells"]["test"]
        second["cells"]["test"]["case"]["seed"] = 8
        changes = fp.compare(first, second)["changes"]
        self.assertEqual([d["path"] for d in changes], ["mujoco", "present", "case.seed"])

    def test_cli_exit_status_and_no_overwrite(self):
        with (
            TemporaryDirectory() as folder,
            redirect_stdout(StringIO()),
            redirect_stderr(StringIO()),
        ):
            here = Path(folder)
            one, two, out = [here / (k + ".json") for k in ["one", "two", "out"]]
            m, d = model()
            fp.write(one, record(m, d))
            m.opt.tolerance = 1e-15
            fp.write(two, record(m, d))
            self.assertEqual(fp.main(["compare", str(one), str(one)]), 0)
            self.assertEqual(fp.main(["compare", str(one), str(two), "--out", str(out)]), 1)
            self.assertIn("mechanics.option.tolerance", out.read_text())
            original = one.read_bytes()
            with self.assertRaises(SystemExit) as err:
                fp.main(["compare", str(one), str(two), "--out", str(one)])
            self.assertEqual(err.exception.code, 2)
            self.assertEqual(original, one.read_bytes())

    def test_s08_single_option_after_reset_and_restore(self):
        with (
            TemporaryDirectory() as folder,
            fp.visual("reference"),
            fp.environment(
                "S08",
                observation="proprio",
                command="joint",
                horizon=3,
                hz=50,
                cycles=0,
                out=folder,
            ) as (_, env),
        ):
            from engine.milli_living.env import physics_id

            env.reset(seed=0)
            m, d = fp.physics(env)
            compiled = physics_id(m)
            state = integration_state(m, d)
            original = m.opt.tolerance
            before = record(m, d)
            self.assertNotEqual(original, 1e-15)
            try:
                m.opt.tolerance = 1e-15
                self.assertEqual(physics_id(m), compiled)
                self.assertEqual(
                    fp.compare(before, record(m, d))["changes"],
                    [
                        {
                            "cell": "test",
                            "path": "mechanics.option.tolerance",
                            "before": original,
                            "after": 1e-15,
                        }
                    ],
                )
            finally:
                m.opt.tolerance = original
            self.assertEqual(before, record(m, d))
            self.assertEqual(state, integration_state(m, d))


@unittest.skipUnless(
    os.getenv("PHYSICS_FINGERPRINT_ROOT"), "supply two offline representative captures"
)
class CompleteCampaign(unittest.TestCase):
    def test_both_captures_use_all_75_representatives(self):
        root = Path(os.environ["PHYSICS_FINGERPRINT_ROOT"])
        first, second = (fp.read(root / f"{name}.json") for name in ("first", "second"))
        self.assertTrue(fp.compare(first, second)["match"])
        catalog = fp.catalog()
        self.assertEqual(len(catalog), 75)
        self.assertEqual(set(first["cells"]), {row["id"] for row in catalog})
        for row in catalog:
            result = first["cells"][row["id"]]
            case = result["case"]
            self.assertEqual(case["key"], row["key"])
            self.assertEqual(case["domain"], row["domain"])
            self.assertEqual(
                case["seed"],
                {"industrial": row.get("registered_seed"), "everyday": 4, "scientific": 0}[
                    row["domain"]
                ],
            )
            self.assertEqual(case["hz"], 50 if row["domain"] == "scientific" else 20)
            fields = result["mechanics"]["groups"]
            for key in (
                "kinematics",
                "inertia",
                "joints",
                "actuators",
                "geometry",
                "contact",
                "option",
            ):
                self.assertTrue(fields[key])


if __name__ == "__main__":
    unittest.main()
