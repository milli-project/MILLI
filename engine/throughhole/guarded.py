"""Opt-in contact search on the AC-One ICSP station. Distances in mm, forces in N.

The controller receives nominal fixture calibration, TCP proprioception and a
sampled resultant load on the PCB fixture. Only the auditor reads pin identities
and the free part pose. No changes to the official task or its observation API.
"""
from dataclasses import asdict, replace
import hashlib

import mujoco as mj
import numpy as np

from precisionbench.fixtures import ICSP, build, generate
from .model import H, REACH, vector
from .metrology import metrology
from .run import blend


def fixture(dx_um, dy_um, variant, step_us):
    """Move the board in its own plane. Keep the magazine and pickup fixed in world."""
    nominal = generate(ICSP, 'full', 'fixture', 'nominal', 0)
    if not np.isfinite([dx_um, dy_um]).all() or max(abs(dx_um), abs(dy_um)) > 250:
        raise ValueError('Use finite board offsets within ±250 µm per axis')
    part = (replace(nominal, diameter=.91) if variant == 'limit'
            else generate(ICSP, 'full', 'fixture', variant, 0))
    shift = np.array([dx_um, dy_um, 0.]) * .001
    x, y, _ = nominal.world(shift)
    return nominal, replace(part, X=float(x), Y=float(y), step=step_us,
                            feed_x=part.feed_x-shift[0], feed_y=part.feed_y-shift[1])


def reaction(station, board_id, axes):
    """World reaction on the moving side, expressed in nominal fixture axes.

    MuJoCo reports force on geom 2 in a row-major normal/tangent basis. Sum
    every fixture contact, including friction and unintended collisions.
    """
    m, d = station.m, station.d
    total = np.zeros(3)
    force = np.empty(6)
    for i, contact in enumerate(d.contact):
        first, second = m.geom_bodyid[contact.geom]
        if board_id not in (first, second) or contact.efc_address < 0:
            continue
        mj.mj_contactForce(m, d, i, force)
        total += (1 if first == board_id else -1) * (force[:3] @ contact.frame.reshape(3, 3))
    return np.round(axes.T @ total, 3)


def contact_summary(raw, dt):
    """Per-physics-step scalar normal loads, independent of the sampled reaction."""
    pins = raw[:, 10:16]
    total = pins.sum(axis=1)
    return dict(peak_N=float(total.max()), per_pin_peak_N=pins.max(axis=0).tolist(),
                normal_impulse_mNs=float(total.sum()*dt*1000),
                above_080_ms=float(np.count_nonzero(total >= .8)*dt*1000))


class Trial:
    """One continuous pickup, guarded approach, optional retries, release and withdrawal."""
    period = .001

    def __init__(self, nominal, actual):
        self.ref = nominal
        self.s, self.meter, self.grade = build(ICSP, actual)
        m = self.s.m
        self.board = m.body('board').id
        self.ticks = round(self.period / m.opt.timestep)
        if not np.isclose(self.ticks*m.opt.timestep, self.period):
            raise ValueError('Control period must be an integer number of physics steps')
        self.raw = np.zeros((self.ticks * 15_000, 32))
        self.cursor = 0
        self.u = np.r_[nominal.src + vector(18.), 10.3, 0.]
        self.trim = np.zeros(2)
        self.events = []
        self.frames = [('reset', self.s.d.qpos.copy(), self.s.d.ctrl.copy(), np.zeros(3))]

    def tcp(self):
        tip = self.s.d.site(self.s.tip).xpos
        return self.ref.R.T @ (tip*1000 - self.ref.at) - vector(REACH + H/2)

    def move(self, name, target, ms, *, track=False, guard=False):
        s = self.s
        start = self.u.copy()
        for step in range(1, ms+1):
            self.u = start + blend(step/ms)*(np.asarray(target)-start)
            xyz = self.u[:3].copy()
            if track:
                error = np.clip(xyz[:2]-self.tcp()[:2], -.1, .1)
                self.trim = np.clip(self.trim + .024*error, -.2, .2)
            xyz[:2] += self.trim
            cmd = self.ref.joints(xyz, *self.u[3:])
            limits = s.m.actuator_ctrlrange[s.active]
            if not np.all((cmd >= limits[:, 0]) & (cmd <= limits[:, 1])):
                raise RuntimeError('Joint command out of range')
            s.d.ctrl[s.active] = cmd
            end = self.cursor+self.ticks
            if end > len(self.raw):
                raise RuntimeError('Trial exceeded 15 seconds')
            self.meter.interval(self.raw[self.cursor:end])
            self.cursor = end
            force = reaction(s, self.board, self.ref.R)
            self.frames.append((name, s.d.qpos.copy(), s.d.ctrl.copy(), force))
            if guard and np.linalg.norm(force) >= .025:
                self.events.append(dict(phase=name, time_s=round(s.d.time, 6),
                                        reaction_N=force.tolist(), command_mm=self.u[:3].tolist()))
                return force
        return None

    def run(self, retries=0, *, yaw_deg=0., feed_scale=1):
        if feed_scale not in (1, 2):
            raise ValueError("Use 1x or 2x feed duration")
        if retries not in (0, 1, 2) or not abs(yaw_deg) <= 2:
            raise ValueError('Use 0–2 retries and up to 2 degrees of yaw')
        release_mm = 8.2
        ref, gap = self.ref, 6.45
        for name, xyz, width, angle, ms in (
                ('lower', ref.src, 10.3, 0., 300), ('take', ref.src, gap, 0., 185),
                ('hold', ref.src, gap, 0., 80), ('raise', ref.src+vector(18.), gap, 0., 320),
                ('swing', [0, 0, 18.], gap, yaw_deg, 620),
                ('hover', [0, 0, 3.], gap, yaw_deg, 380),
                ('settle', [0, 0, 3.], gap, yaw_deg, 190)):
            self.move(name, [*xyz, width, angle], ms)
        xy = np.zeros(2)
        def target(z):
            return [*xy, z, gap, yaw_deg]
        for attempt in range(retries+1):
            self.move('approach', target(2.62), 200, track=True)
            force = self.move('probe', target(2.05), 820, track=True, guard=True)
            if force is None:
                force = self.move('insert', target(.32), 530*feed_scale, track=True, guard=True)
            if force is None:
                force = self.move('seat', target(.024), 200*feed_scale, track=True, guard=True)
            if force is None:
                break
            self.move('backoff', target(2.75), 300, track=True)
            lateral = np.linalg.norm(force[:2])
            if attempt == retries or lateral < .005:
                return 'guarded_stop'
            # Bounded step along the measured reaction. No read of actual offset or pin ID.
            xy += .043 * force[:2]/lateral
            self.move('correct', target(2.75), 180, track=True)
        self.move('rest', target(.024), 100, track=True)
        self.move('release', [*xy, .024, release_mm, yaw_deg], 190)
        # Clear both the loose header and the neighbouring DIP before rapid motion.
        self.move('clear', [*xy, 10., release_mm, yaw_deg], 1100, track=True)
        self.move('withdraw', [*xy, 22., release_mm, yaw_deg], 340)
        self.move('depart', [-36., -51., 31., 10.3, yaw_deg], 420)
        self.move('verify', [-36., -51., 31., 10.3, yaw_deg], 320)
        return 'completed'

    def result(self, outcome):
        raw = self.raw[:self.cursor]
        audit = self.grade(self.s, raw)
        clear = next((i for i, row in enumerate(self.frames) if row[0] == 'clear'), None)
        lift = None
        if clear is not None:
            heights = raw[(clear-1)*self.ticks:, 3]
            lift = float(1.e6 * (heights.max()-heights[0]))
        checks = dict(native=audit['pass'], carry=audit['diagnostics']['carry'],
                      completed=outcome == 'completed', no_relift=lift is not None and lift < 12.)
        return dict(outcome=outcome, model=asdict(self.s.c), events=self.events,
                    checks=checks, success=all(checks.values()), withdrawal_lift_um=lift,
                    geometry=metrology(self.s, raw),
                    model_sha256=hashlib.sha256(self.s.xml.encode()).hexdigest(),
                    load=contact_summary(raw, self.s.m.opt.timestep), audit=audit)

    def arrays(self):
        phase, qpos, ctrl, force = map(np.asarray, zip(*self.frames))
        return dict(phase=phase, qpos=qpos, ctrl=ctrl, reaction_N=force,
                    time_s=np.arange(len(phase))*self.period,
                    pin_N=self.raw[:self.cursor, 10:16])
