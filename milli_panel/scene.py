"""Bench-mounted three-key station with a dry-friction linear slide."""
from dataclasses import asdict

import mujoco as mj
import numpy as np
from milli_living.parts import HANDS, add, body, box, cylinder, inertia, table, yaw

from .rules import Judge, KEYS, LEVELS, instructions

COLORS = dict(red=".91 .09 .08", blue=".07 .38 .96", green=".03 .76 .41")
DARK, METAL, GOLD = ".08 .12 .18", ".64 .70 .76", "1 .72 .035"
KEY_X, SLIDE_X = 27, -27
TOP = 36


def paint(g, color):
    # Render physical controls in group 1, leaving robot collision proxies hidden.
    g.attrib.update(group="1", rgba=color+" 1")


class Panel:
    category = "panel"
    control_sampled = True

    def __init__(self, task, difficulty, seed):
        self.task = task
        self.level = LEVELS[difficulty]
        rng = np.random.default_rng(seed)
        self.origin = np.array([370+rng.uniform(-12, 12), rng.uniform(-15, 15), 0.])
        self.angle = rng.uniform(-.12, .12)
        self.keys = dict(zip(map(str, rng.permutation(KEYS)), (-79, 0, 79)))
        self.target = int(rng.choice([-25, -18, 18, 25]))
        order = list(map(str, rng.permutation(KEYS)))
        self.order = dict(sequence=order, double=order[:1]*2, slide=[], confirm=["green"],
                          interlock=[k for k in self.keys if self.keys[k]]).get(task, order[:1])
        self.instruction = instructions(task, self.order, self.level)
        self.layout = dict(origin_mm=self.origin, yaw_rad=self.angle, keys_y_mm=self.keys,
                           order=self.order, target_mm=self.target, difficulty=difficulty,
                           parameters=asdict(self.level))

    def point(self, x, y, z):
        return (self.origin+yaw(self.angle) @ [x, y, z])*.001

    def assemble(self, root):
        world = root.find("worldbody")
        table(world)
        paint(world.find("geom[@name='desk/top']"), ".40 .46 .51")
        base = body(world, "panel", self.origin, self.angle)
        paint(box(base, "case", (0, 0, 10), (122, 220, 20), mask=HANDS), DARK)
        paint(box(base, "face", (0, 0, 21), (116, 214, 2), mask=HANDS), METAL)
        for x in (-51, 51):
            for y in (-100, 100):
                paint(cylinder(base, f"bolt/{x}/{y}", (x, y, 22.3), 3., .6, mask=HANDS), DARK)
        w = self.level.width
        for name, y in self.keys.items():
            # Hollow bezel leaves the full 6 mm stroke clear, including at bottom-out.
            for side in (-1, 1):
                offset = side*(w/2+2)
                paint(box(base, f"{name}/x{side}", (KEY_X+offset, y, 24),
                          (2, w+6, 4), mask=HANDS), DARK)
                paint(box(base, f"{name}/y{side}", (KEY_X, y+offset, 24),
                          (w+2, 2, 4), mask=HANDS), DARK)
            key = body(base, name, (KEY_X, y, TOP-4))
            inertia(key, .012, (0, 0, 0), np.sqrt([w*w+64, w*w+64, 2*w*w])/np.sqrt(12))
            add(key, "joint", name=name, type="slide", axis=(0, 0, -1), range=(0, .006),
                stiffness=self.level.spring_N_m, springref=-.0008, damping=3.4,
                solreflimit=(.0015, 1))
            paint(box(key, name+"/cap", (0, 0, 0), (w, w, 8), mask=HANDS), COLORS[name])
        paint(box(base, "rail", (SLIDE_X, 0, 23), (10, 93, 2), mask=HANDS), DARK)
        for y in range(-30, 31, 5):
            paint(box(base, f"tick/{y}", (-47, y, 22.2), (8 if y%10 else 13, 1, .4),
                      mask=HANDS), DARK)
        paint(box(base, "goal", (-46, self.target, 22.6), (16, 4, 1.2), mask=HANDS), GOLD)
        slider = body(base, "slider", (SLIDE_X, 0, 30))
        inertia(slider, .022, (0, 0, 0), (5.3, 8., 8.))
        add(slider, "joint", name="slider", type="slide", axis=(0, 1, 0),
            range=(-.033, .033), frictionloss=.42, damping=2., solreflimit=(.0015, 1))
        paint(box(slider, "carriage", (0, 0, 0), (24, 14, 12), mask=HANDS), DARK)
        paint(box(slider, "pointer", (0, 0, 6.4), (24, 2, .8), mask=HANDS), GOLD)

    def bind(self, m, d, arms):
        self.judge = Judge(self.task, self.level, self.order, self.target, m.opt.timestep)
        self.pad = {b: a.side for a in arms for b in a.pads}
        self.controls = {m.body(k).id: k for k in (*KEYS, "slider")}
        self.keys_q = {k: d.joint(k).qpos for k in KEYS}
        self.slide = d.joint("slider")
        self.force = np.empty(6)
        self.trace = []
        self.columns = ["time_s", *(k+"_mm" for k in KEYS), "slider_mm",
                        *(k+"_N" for k in (*KEYS, "slider"))]

    def depths(self):
        return {k: float(q[0]*1000) for k, q in self.keys_q.items()}

    def on_contact(self, m, d):
        hands, loads = {}, dict.fromkeys(self.controls.values(), 0.)
        for n, (g1, g2) in enumerate(d.contact.geom):
            a, b = m.geom_bodyid[g1], m.geom_bodyid[g2]
            if b in self.controls:
                a, b = b, a
            if a not in self.controls:
                continue
            mj.mj_contactForce(m, d, n, self.force)
            loads[self.controls[a]] += float(self.force[0])
            # Finger guards are welded children of the moving pad bodies.
            b = m.body_weldid[b]
            if b in self.pad and self.force[0] > 1.e-5:
                hands.setdefault(self.controls[a], set()).add(self.pad[b])
        depths, position = self.depths(), self.slide.qpos[0]*1000
        self.judge.sample(depths, position, self.slide.qvel[0]*1000, hands, sum(loads.values()))
        self.trace.append((self.judge.tick*self.judge.dt, *depths.values(), position, *loads.values()))

    def measure(self, m, d, dt):
        return dict(self.judge.report(), depth_mm=self.depths(), slider_mm=self.slide.qpos[0]*1000,
                    error_mm=abs(self.slide.qpos[0]*1000-self.target))
