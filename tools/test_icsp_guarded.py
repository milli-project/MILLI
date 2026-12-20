"""Physical and optical invariants of the micro-registration experiment."""
import json
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import mujoco as mj
import numpy as np

import milli_sim
from tools.icsp_study import compare, load, save, verify


class GuardedTests(unittest.TestCase):
    def test_published_views_match_the_scored_trace(self):
        from tools.icsp_study import digest
        folder = milli_sim.ROOT/'docs/media/icsp-guarded'
        info, trace = load(folder)
        with trace:
            self.assertTrue(info['success'])
            self.assertEqual(len(trace['pin_N']), info['audit']['ticks'])
            for name in ('frames.json', 'underside.json'):
                views = json.loads((folder/name).read_text())
                self.assertEqual(views['model'], info['model'])
                for shot, frame in views['frames'].items():
                    i = frame['index']
                    self.assertEqual(digest(folder/f'{shot}.png'), frame['png_sha256'])
                    self.assertEqual(sha256(trace['qpos'][i].tobytes()).hexdigest(), frame['qpos_sha256'])
                    self.assertEqual(trace['phase'][i], frame['phase'])
                    self.assertEqual(frame['robot_view'], frame['camera'] in ('head', 'left_wrist', 'right_wrist'))
                    self.assertLess(frame['projection_error_px'], .004)

    def test_registration_error_moves_only_the_board(self):
        with milli_sim.session():
            from throughhole.guarded import fixture
            from throughhole.review import mount
            ref, actual = fixture(-60., 35., 'tight', 25.)
            np.testing.assert_allclose(ref.world(ref.src), actual.world(actual.src), atol=1.e-10)
            np.testing.assert_allclose(ref.R.T@(actual.at-ref.at), [-.060, .035, 0.], atol=1.e-10)
            self.assertEqual(actual.diameter, .93)
            self.assertEqual(ref, fixture(45., 70., 'missing', 50.)[0])
            # Inspection mount is fixture-fixed, not a camera following the part.
            M = np.array(mount(actual))
            np.testing.assert_allclose(M[:3, :3].T@M[:3, :3], np.eye(3), atol=1.e-12)
            np.testing.assert_allclose(M[:3, 3]-np.array(mount(ref))[:3, 3], actual.at-ref.at)
            for value in (251., np.nan, np.inf):
                with self.assertRaises(ValueError):
                    fixture(value, 0., 'nominal', 25.)

    def test_board_contact_is_a_vector_not_a_sum_of_normals(self):
        with milli_sim.session():
            from throughhole.guarded import reaction
            # Two opposing contacts on the same fixture cancel. The fixture and
            # free sphere are modelled in metres in this isolated force test.
            m = mj.MjModel.from_xml_string("""
                <mujoco><option gravity="0 0 0"/><worldbody>
                <body name="jig">
                  <geom type="box" pos="-.0199 0 0" size=".01 .03 .03"/>
                  <geom type="box" pos=".0199 0 0" size=".01 .03 .03"/>
                </body>
                <body><freejoint/><geom type="sphere" size=".01" mass=".1"/></body>
                </worldbody></mujoco>""")
            d = mj.MjData(m)
            mj.mj_forward(m, d)
            s = SimpleNamespace(m=m, d=d)
            board = m.body('jig').id
            self.assertEqual(d.ncon, 2)
            np.testing.assert_array_equal(reaction(s, board, np.eye(3)), [0., 0., 0.])
            d.qpos[0] = .0002
            mj.mj_forward(m, d)
            self.assertEqual(d.ncon, 1)
            force = reaction(s, board, np.eye(3))
            self.assertLess(force[0], 0.)
            R = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
            np.testing.assert_array_equal(reaction(s, board, R), [0., -force[0], 0.])

    def test_substep_load_cannot_disappear_between_samples(self):
        with milli_sim.session():
            from throughhole.guarded import contact_summary
            raw = np.zeros((80, 32))
            raw[12, [10, 15]] = [.42, .48]
            summary = contact_summary(raw, .000025)
            self.assertAlmostEqual(summary['peak_N'], .90)
            self.assertAlmostEqual(summary['above_080_ms'], .025)
            self.assertAlmostEqual(summary['normal_impulse_mNs'], .0225)

    def test_optics_and_solver_use_same_six_bores(self):
        with milli_sim.session():
            from precisionheader.optical import board_assets, worker
            from throughhole.guarded import fixture
            from throughhole.model import Station
            for variant in ('limit', 'tight', 'nominal', 'roomy'):
                with self.subTest(variant=variant), TemporaryDirectory() as dest:
                    folder = Path(dest)
                    _, c = fixture(0., 0., variant, 25.)
                    meta = board_assets(folder, c.diameter)
                    self.assertEqual(meta['movable_vertices'], 384)
                    self.assertTrue(worker(folder).is_file())
                    doc = json.loads((folder/'board.json').read_text())
                    holes = [p for p in doc['drills'] if p['name'] == 'ICSP']
                    self.assertEqual(len(holes), 6)
                    with np.load(folder/'surface.npz') as z:
                        for i, hole in zip(np.flatnonzero(z['ids'] == 'ICSP'), holes, strict=True):
                            self.assertEqual(hole['hole'], c.diameter)
                            xy = z['verts'][z['ends'][i-1]:z['ends'][i]]
                            np.testing.assert_allclose(np.linalg.norm(xy-hole['xy'], axis=1),
                                                       c.diameter/2, rtol=0., atol=1.e-10)
                    s = Station(c)
                    for pin in range(1, 7):
                        geom = s.m.geom(f'barrel{pin}_000')
                        mesh = s.m.mesh(geom.dataid[0])
                        start = mesh.vertadr[0]
                        vertices = s.m.mesh_vert[start:start+mesh.vertnum[0]]
                        g = s.d.geom(geom.id)
                        local = (vertices@g.xmat.reshape(3, 3).T + g.xpos)*1000
                        centre = np.array(holes[pin-1]['xy'])-doc['center']
                        distances = np.linalg.norm(((local-c.at)@c.R)[:, :2]-centre, axis=1)
                        self.assertAlmostEqual(float(min(distances)), c.diameter/2, delta=1.e-6)

    def test_short_command_replay_and_tamper_detection(self):
        with milli_sim.session(), TemporaryDirectory() as dest:
            from throughhole.guarded import Trial, fixture
            settings = dict(dx_um=50., dy_um=-20., variant='nominal', step_us=25.)
            trial = Trial(*fixture(**settings))
            trial.move('hold', trial.u, 12)
            folder = Path(dest)/'test'
            save(folder, trial, 'guarded_stop', dict(**settings, retries=0, yaw_deg=0.))
            info, trace = load(folder)
            with trace:
                self.assertFalse(info['success'])
                verify(info, trace)
                forged = dict(trace)
                forged['qpos'][3, -1] += 1.e-8
                with self.assertRaisesRegex(ValueError, 'diverged'):
                    verify(info, forged)
            with (folder/'trace.npz').open('ab') as f:
                f.write(b'x')
            with self.assertRaisesRegex(ValueError, 'digest'):
                load(folder)

    def test_paired_comparison_checks_physics_before_intervention(self):
        from tools.icsp_study import VERSION, digest
        with TemporaryDirectory() as dest:
            def write(name, retries, duration, load):
                path = Path(dest)/name
                path.mkdir()
                trace = path/'trace.npz'
                np.savez(trace, ctrl=np.array([[0.], [0.], [float(retries)]]),
                         time_s=np.arange(3)*.001, qpos=np.zeros((3, 2)),
                         reaction_N=np.zeros((3, 3)), pin_N=np.full((80, 6), load))
                report = dict(version=VERSION, model_sha256='same', mujoco=mj.__version__,
                              trace_sha256=digest(trace), control_period_s=.001,
                              settings=dict(retries=retries, feed_scale=duration),
                              load=dict(peak_N=load, normal_impulse_mNs=0.),
                              audit=dict(dt=.000025, fails=[]), success=False)
                (path/'report.json').write_text(json.dumps(report))
                return path
            first = write('stop', 0, 1, 0.)
            second = write('retry', 2, 1, 0.)
            self.assertEqual(compare(first, second)['shared_physics_ticks'], 40)
            with self.assertRaises(ValueError):
                compare(first, write('two-changes', 2, 2, 0.))
            with self.assertRaises(AssertionError):
                compare(first, write('different-load', 2, 1, .1))


if __name__ == '__main__':
    unittest.main()
