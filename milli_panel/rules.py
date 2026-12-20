"""Panel task definitions and clocked evaluator. All distances here are in mm."""
from dataclasses import dataclass

KEYS = ("red", "blue", "green")
ZH = dict(red="红", blue="蓝", green="绿")
TASKS = ("select", "hold", "double", "sequence", "slide", "confirm", "interlock")


@dataclass(frozen=True)
class Level:
    width: int
    spring_N_m: int
    press_mm: float
    long_s: float
    tolerance_mm: float
    skew_s: float


LEVELS = dict(easy=Level(32, 240, 2., .4, 4., .25),
              nominal=Level(26, 340, 2.5, .7, 2., .15),
              hard=Level(20, 440, 3., 1., 1., .08))


def instructions(task, order, level):
    color = order[0] if order else ""
    if task == "interlock":
        return (f"双手分别按下两端按键，间隔不超过 {level.skew_s:g} 秒，共同保持 0.3 秒后松开。",
                f"Press the outer keys with separate hands within {level.skew_s:g} s of each other. "
                "Hold both for 0.3 s and release.")
    if task in ("slide", "confirm"):
        zh = "将滑块推到黄色刻度，松手并停稳 0.2 秒"
        en = "Move the slider to the yellow mark and release it for 0.2 s"
        if task == "confirm":
            zh += "，再按下绿键并松开"
            en += ", then press and release green"
        return zh+"。", en+"."
    if task == "hold":
        return (f"按住{ZH[color]}键至少 {level.long_s:g} 秒后松开。",
                f"Hold {color} for at least {level.long_s:g} s and release.")
    if task == "double":
        return (f"连续按两次{ZH[color]}键，中间完全松开，间隔不超过 0.8 秒。",
                f"Press {color} twice, releasing fully with at most 0.8 s between presses.")
    return ("依次按下并松开"+"、".join(ZH[c]+"键" for c in order)+"。",
            "Press and release in order: "+", ".join(order)+".")


class Judge:
    """Consume one sample per integration interval. Queries never advance timers."""
    def __init__(self, task, level, order, target, dt):
        self.task, self.level, self.order, self.target = task, level, order, target
        self.dt = dt
        self.hold_s = level.long_s if task == "hold" else .3 if task == "interlock" else .06
        self.tick = self.completed = self.held = self.released = self.still = 0
        self.first = self.last_release = self.skew_s = None
        self.slider_ready = self.touched = self.latched = False
        self.failure = ""
        self.peak = self.impulse = self.longest = 0.
        self.events = []

    def event(self, label):
        self.events.append(dict(time_s=self.tick*self.dt, event=label))

    def fail(self, reason):
        if not self.failure:
            self.failure = reason
            self.event(reason)

    def sample(self, depths, position, speed, hands, load):
        """hands maps each loaded control to the set of contacting finger sides."""
        self.tick += 1
        self.peak = max(self.peak, load)
        self.impulse += load*self.dt
        if self.failure:
            return
        down = {k for k, z in depths.items() if z >= self.level.press_mm}
        if self.task in ("slide", "confirm"):
            self.touched |= bool(hands.get("slider"))
            parked = (self.touched and abs(position-self.target) <= self.level.tolerance_mm
                      and abs(speed) <= 1. and not hands.get("slider"))
            self.still = self.still+1 if parked else 0
            if self.slider_ready and not parked:
                return self.fail("slider_disturbed")
            if not self.slider_ready:
                if down:
                    return self.fail("premature_press")
                if self.still*self.dt >= .2:
                    self.slider_ready = True
                    self.event("parked")
                return
        if self.completed == len(self.order):
            if down:
                self.fail("extra_press")
            return
        expected = self.order[self.completed]
        dual = self.task == "interlock"
        required = set(self.order) if dual else {expected}
        if down-required:
            return self.fail("wrong_key")
        pressing = down == required and all(hands.get(k) for k in required)
        if dual:
            pressing = pressing and len(set.union(*(hands[k] for k in required))) >= 2
        self.held = self.held+1 if pressing else 0
        self.longest = max(self.longest, self.held*self.dt)
        if self.latched:
            free = max(depths.values()) <= .5 and not any(hands.get(k) for k in KEYS)
            self.released = self.released+1 if free else 0
            if self.released*self.dt >= .05:
                self.event("released")
                self.completed += len(required)
                self.last_release = self.tick
                self.held = self.released = 0
                self.latched = False
            return
        if self.task == "double" and self.last_release is not None:
            if (self.tick-self.held-self.last_release)*self.dt > .8:
                return self.fail("double_timeout")
        if dual:
            if down and self.first is None:
                self.first = self.tick
            if self.first is not None:
                skew = (self.tick-self.first)*self.dt
                if self.skew_s is None and skew > self.level.skew_s:
                    return self.fail("interlock_timeout")
                if pressing and self.skew_s is None:
                    self.skew_s = skew
                # A solver contact can unload for one sample while both keys
                # remain depressed. Restart the dwell above, break only on travel.
                if down != required and self.skew_s is not None:
                    return self.fail("interlock_broken")
        if self.held*self.dt >= self.hold_s:
            self.latched = True
            self.event("held:"+"+".join(sorted(required)))

    def report(self):
        done = self.completed == len(self.order)
        if self.task in ("slide", "confirm"):
            done &= self.slider_ready
        return dict(success=done and not self.failure, failure=self.failure,
                    completed_keys=self.completed, longest_hold_s=self.longest, skew_s=self.skew_s,
                    slider_ready=self.slider_ready, peak_control_N=self.peak,
                    normal_impulse_Ns=self.impulse, events=list(self.events))
