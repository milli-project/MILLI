"""Public regression cases for the shared instrument harness, with no P1 scoring."""

import tempfile
from pathlib import Path
import unittest

import mujoco as mj
import numpy as np

from engine.milli_scientific.evidence import Band, Window, Trace, assess
from engine.milli_scientific.monitor import Contact, Monitor, Surface
from engine.milli_scientific.recheck import RunKey, recheck
from milli_eval import domains, protocol_v2


class Recording(unittest.TestCase):
    def setUp(self):
        self.bounds = (
            Band("left", "mm", 11.95, 12.05),
            Band("right", "mm", 11.95, 12.05),
        )
        self.window = Window("touch", "inspection", self.bounds, 250_000_000)

    @staticmethod
    def report(trace, valid=True):
        return trace.bind_geometry(
            dict(
                valid=valid,
                steps=len(trace.dt_ns),
                self_contact_steps=0,
                first_violation=None,
                max_depth_mm=0.0,
                max_visual_mm=0.0,
                limit_mm=1.0,
                # Synthetic measurements are indexed per row. Exercise the same
                # evidence schema as the native checker, including the initial pose.
                mesh=dict(
                    valid=True,
                    violation=None,
                    max_depth_mm=0.0,
                    limit_mm=1.0,
                    hz=2000,
                    frames=len(trace.dt_ns) + 1,
                    robot_parts=1,
                    scene_parts=1,
                    hits=[],
                    open_crossings=0,
                ),
                instrument=[],
            )
        )

    def result(self, rows, geometry=True):
        trace = Trace(
            {"left": "mm", "right": "mm"},
            [25_000] * len(rows),
            rows,
            endpoint=rows[-1],
            run_id="fixture",
        )
        return assess(
            [self.window],
            trace,
            self.report(trace, geometry),
            25_000 * len(rows),
        )

    def test_clock_and_inclusive_edges(self):
        for n, expected in ((9999, "FAIL"), (10000, "PASS"), (10001, "PASS")):
            self.assertEqual(self.result([(11.95, 12.05)] * n)["strict"], expected)
        self.assertEqual(
            self.result([(np.nextafter(11.95, 0), 12.0)] * 10000)["strict"], "FAIL"
        )

    def test_simultaneous_not_independent(self):
        self.assertEqual(
            self.result([(12.0, 0.0)] * 10000 + [(0.0, 12.0)] * 10000)["strict"], "FAIL"
        )
        self.assertEqual(
            self.result([(12.0, 12.0)] * 9999 + [(12.0, 0.0), (12.0, 12.0)])["strict"],
            "FAIL",
        )

    def test_no_success_without_geometry(self):
        self.assertEqual(self.result([(12.0, 12.0)] * 10000, None)["strict"], "UNKNOWN")
        self.assertEqual(self.result([(12.0, 12.0)] * 10000, False)["strict"], "FAIL")

    def test_offline_rescore(self):
        trace = Trace(
            dict(left="mm", right="mm"),
            [500_000] * 500,
            [(12.0, 12.0)] * 500,
            endpoint=[12.0, 12.0],
            run_id="fixture",
        )
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "stream.npz"
            trace.save(path)
            check = Trace.read(path)
        self.assertTrue(self.window.check(check))
        self.assertFalse(
            Window("longer", "inspection", self.bounds, 250_000_001).check(check)
        )
        self.assertIsNone(
            Window("missing", "inspection", (Band("tip", "N", 0.0, 2.0),), 10).check(
                check
            )
        )
        result = assess([self.window], check, dict(valid=True, steps=500), 250_000_001)
        self.assertEqual(result["strict"], "UNKNOWN")

    def test_fractional_microseconds(self):
        trace = Trace(
            dict(left="mm", right="mm"),
            [12_500] * 20_000,
            [(12.0, 12.0)] * 20_000,
            endpoint=[12.0, 12.0],
        )
        self.assertTrue(self.window.check(trace))

    def test_primary_boundaries(self):
        for row in domains.designs():
            channel = row["primary"]
            limit = channel["upper_inclusive"]
            w = Window(
                "primary",
                "inspection",
                (Band("error", channel["unit"], 0, limit),),
                500_000,
            )
            for value, expected in [
                (np.nextafter(limit, 0), True),
                (limit, True),
                (np.nextafter(limit, np.inf), False),
            ]:
                with self.subTest(id=row["id"], value=value):
                    trace = Trace(
                        dict(error=channel["unit"]),
                        [500_000],
                        [[value]],
                        endpoint=[value],
                    )
                    self.assertEqual(w.check(trace), expected)

    def test_terminal_observation_is_required_and_does_not_add_time(self):
        rows = [[12.0, 12.0]] * 500

        def trace(endpoint):
            return Trace(
                dict(left="mm", right="mm"),
                [500_000] * 500,
                rows,
                endpoint=endpoint,
                run_id="test",
            )

        self.assertIsNone(self.window.check(trace(None)))
        self.assertFalse(self.window.check(trace([12.0, 10.0])))
        self.assertTrue(self.window.check(trace([12.0, 12.0])))

    def test_geometry_integrity(self):
        data = dict(left="mm", right="mm"), [500_000] * 500, [[12.0, 12.0]] * 500
        trace = Trace(*data, endpoint=[12.0, 12.0], run_id="fixture")

        def score(geo, stream=trace):
            return assess([self.window], stream, geo, 250_000_000)["strict"]

        geo = self.report(trace)
        self.assertEqual(score(geo), "PASS")
        self.assertEqual(score(dict(valid=True, steps=500)), "UNKNOWN")
        self.assertEqual(
            score(dict(geo, first_violation={"reason": "pair_limit"})), "FAIL"
        )
        self.assertEqual(score(dict(geo, self_contact_steps=1)), "FAIL")
        self.assertEqual(score(dict(geo, max_depth_mm=1.0001)), "FAIL")
        self.assertEqual(score(dict(geo, instrument=[{"steps": 0}])), "UNKNOWN")
        other = Trace(*data, endpoint=[12.0, 12.0], run_id="other")
        self.assertEqual(score(geo, other), "UNKNOWN")
        trace.samples[0, 0] = 12.01
        self.assertEqual(score(geo), "UNKNOWN")

    def test_missing_and_incomplete_surface_evidence(self):
        tr = Trace(
            dict(x="mm"),
            [500_000] * 40,
            [[1.0]] * 40,
            endpoint=[1.0],
            run_id="mesh-fixture",
        )
        obs = Window("hold", "inspection", (Band("x", "mm", 1, 1),), 20_000_000)
        report = self.report(tr)
        mesh = report.pop("mesh")

        def grade(**extra):
            geo = tr.bind_geometry(dict(report, **extra))
            return assess([obs], tr, geo, 20_000_000)["strict"]

        self.assertEqual(grade(), "UNKNOWN")
        self.assertEqual(grade(mesh=dict(mesh, frames=40)), "UNKNOWN")
        self.assertEqual(grade(mesh=dict(mesh, scene_parts=0)), "UNKNOWN")
        self.assertEqual(grade(mesh=dict(mesh, open_crossings=1)), "FAIL")
        self.assertEqual(grade(mesh=dict(mesh, valid=False)), "FAIL")
        self.assertEqual(grade(mesh=mesh), "PASS")

    def test_stages_consume_ordered_intervals(self):
        first = Window("open", "inspection", (Band("x", "mm", 1, 1),), 1000, False)
        second = Window(
            "close", "inspection", (Band("x", "mm", 0, 0),), 1000, False, ("open",)
        )

        def sequence(values):
            tr = Trace(
                dict(x="mm"),
                [1000] * len(values),
                [[x] for x in values],
                endpoint=values[-1:],
                run_id="fixture",
            )
            return assess([second, first], tr, self.report(tr), len(values) * 1000)

        self.assertEqual(sequence([0, 1])["strict"], "FAIL")
        result = sequence([0, 1, 0])
        self.assertEqual(result["strict"], "PASS")
        self.assertEqual(result["completed_after_steps"], {"open": 2, "close": 3})

    def test_bad_samples(self):
        with self.assertRaises(ValueError):
            Trace(dict(tip="N"), [500_000], [[float("nan")]])
        with self.assertRaises(ValueError):
            Trace(dict(tip="N"), [0], [[1.0]])


class Bench(unittest.TestCase):
    # A movable inclined support, a masked visual tip and an independent load pair.
    def setUp(self):
        self.m = mj.MjModel.from_xml_string("""
        <mujoco><option timestep="0.0005"/>
          <worldbody>
            <body pos="0 0 0.03" euler="0 20 0">
             <joint type="slide" axis="0 0 1"/>
             <geom name="pan" type="box" size=".04 .04 .01" contype="0" conaffinity="0"/>
            </body>
            <body pos="0 0 .1"><freejoint/>
             <geom name="tip" type="box" size=".001 .001 .001"/>
            </body>
            <geom name="pad" pos=".2 0 .02" type="box" size=".04 .04 .01"/>
            <body pos=".2 0 .03495"><freejoint/><geom name="probe" size=".005"/></body>
          </worldbody>
        </mujoco>""")
        self.d = mj.MjData(self.m)
        mj.mj_forward(self.m, self.d)

    def monitor(self, *, pairs=(), surfaces=()):
        return Monitor(
            self.m,
            self.d,
            (),
            contacts=pairs,
            surfaces=surfaces,
            units={"x": "m"},
            read=lambda m, d: dict(x=d.geom("tip").xpos[0]),
        )

    def test_hidden_collision(self):
        monitor = self.monitor(pairs=[Contact("tip", "pan", 0, 0, True)])
        self.d.qpos[0] = 0.07
        mj.mj_forward(self.m, self.d)
        monitor.boundary(self.m, self.d)
        self.assertEqual(monitor.violation["reason"], "forbidden_pair")
        self.assertNotIn(self.m.geom("pan").id, self.d.contact.geom)

    def test_moving_support(self):
        monitor = self.monitor(surfaces=[Surface("tip", "pan", 0.01)])
        monitor.boundary(self.m, self.d)
        self.assertTrue(monitor.valid)
        self.d.qpos[0] = 0.07
        mj.mj_forward(self.m, self.d)
        monitor.boundary(self.m, self.d)
        self.d.qpos[0] = 0.0
        mj.mj_forward(self.m, self.d)
        monitor.boundary(self.m, self.d)
        self.assertEqual(monitor.violation["reason"], "visual_inside_support")
        self.assertEqual(monitor.steps, 0)

    def test_crossing_faces_without_embedded_vertices(self):
        m = mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
            <geom type="box" name="pan" size=".01 .04 .005" contype="0" conaffinity="0"/>
            <body pos="0 0 .0055"><freejoint/>
                <geom type="box" name="tip" size=".03 .002 .001"/>
            </body>
        </worldbody></mujoco>""")
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        monitor = Monitor(
            m,
            d,
            (),
            contacts=[],
            surfaces=[Surface("tip", "pan", 0.1)],
            units={"z": "m"},
            read=lambda m, d: dict(z=d.geom("tip").xpos[2]),
        )
        monitor.boundary(m, d)
        self.assertFalse(monitor.valid)
        self.assertAlmostEqual(monitor.violation["depth_mm"], 0.5)

    def test_forward_guard_sees_release(self):
        m, d = self.m, self.d
        monitor = self.monitor(pairs=[Contact("probe", "pad", 0.25, 100)])
        monitor.substep(m, d)
        self.assertIsNone(monitor.trace().endpoint)
        d.qpos[-5] += 0.01
        mj.mj_forward(m, d)
        monitor.boundary(m, d)
        trace = monitor.trace()
        w = Window(
            "loaded", "inspection", (Band("probe|pad.normal", "N", 1e-6, 100),), 500_000
        )
        self.assertGreater(trace.samples[0, trace.index["probe|pad.normal"]], 1e-6)
        self.assertFalse(w.check(trace))
        self.assertEqual(trace.dt_ns.sum(), 500_000)

    def test_passive_force_meter(self):
        m, d = self.m, self.d
        baseline = mj.MjData(m)
        monitor = self.monitor(pairs=[Contact("probe", "pad", 0.25, 100)])
        for _ in range(40):
            mj.mj_step(m, d)
            monitor.substep(m, d)
            mj.mj_step(m, baseline)
        mj.mj_forward(m, d)
        monitor.boundary(m, d)
        np.testing.assert_array_equal(d.qpos, baseline.qpos)
        np.testing.assert_array_equal(d.qvel, baseline.qvel)
        row = monitor.report()["instrument"][0]
        self.assertGreater(row["peak_N"], 0.0)
        tr = monitor.trace()
        self.assertEqual(tr.dt_ns.sum(), 20_000_000)
        self.assertAlmostEqual(
            tr.samples[:, tr.index["probe|pad.normal"]].sum() * 0.0005,
            row["impulse_Ns"],
        )

    def test_unknown_geometry(self):
        with self.assertRaises(KeyError):
            self.monitor(pairs=[Contact("missing", "tip", 0, 0)])


class Audit(unittest.TestCase):
    def test_changes(self):
        def key(**updates):
            row = dict(
                robot="piper",
                simulator="v1",
                components={"lens": "a"},
                layout={"x": 0.01},
                actions="a",
                sensors="b",
                measurements="c",
                end_condition="d",
                scoring="e",
                appearance="f",
                presentation="g",
            )
            return RunKey(**(row | updates)).snapshot()

        for changes, complete, closed, simulate in [
            ({"scoring": "2"}, True, True, False),
            ({"appearance": "2"}, True, False, False),
            ({"appearance": "2"}, True, True, True),
            ({"layout": {"x": 0.02}}, True, False, True),
            ({"components": {"lens": "b"}}, True, False, True),
            ({}, False, False, True),
            ({"end_condition": "hold"}, True, False, True),
        ]:
            self.assertEqual(
                recheck(
                    key(),
                    key(**changes),
                    evidence_complete=complete,
                    closed_loop=closed,
                )["simulate"],
                simulate,
            )

    def test_designs_isolated(self):
        self.assertEqual(domains.catalog(), protocol_v2.catalog())
        self.assertEqual(len(domains.catalog(include_designs=True)), 93)
        self.assertEqual(domains.listing()["runnable"], 63)
        record = domains.design("S16")
        self.assertNotIn("piper", record["candidates"])
        self.assertIn("ac", record["candidates"])
        self.assertEqual(domains.require_runnable(record["task"], "ac"), record)
        self.assertEqual(domains.listing()["engineering_pairs"], 156)
        with self.assertRaisesRegex(ValueError, "arm count"):
            domains.require_runnable(record["task"], "piper")
